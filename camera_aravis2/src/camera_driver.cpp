// Copyright (c) 2024 Fraunhofer IOSB and contributors
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Fraunhofer IOSB nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "camera_aravis2/camera_driver.h"

// Std
#include <algorithm>
#include <chrono>
#include <cstring>
#include <stdexcept>

// ROS
#include <rcl_interfaces/msg/floating_point_range.hpp>
#include <rcl_interfaces/msg/integer_range.hpp>
#include <rclcpp/time.hpp>

#ifdef WITH_NITROS
#include <cuda_runtime.h>
#include <nppi_color_conversion.h>
#endif

/// Conversions from integers to Arv types.
static const char* ARV_BUFFER_STATUS_FROM_INT[] =
  {"ARV_BUFFER_STATUS_SUCCESS", "ARV_BUFFER_STATUS_CLEARED",
   "ARV_BUFFER_STATUS_TIMEOUT", "ARV_BUFFER_STATUS_MISSING_PACKETS",
   "ARV_BUFFER_STATUS_WRONG_PACKET_ID", "ARV_BUFFER_STATUS_SIZE_MISMATCH",
   "ARV_BUFFER_STATUS_FILLING", "ARV_BUFFER_STATUS_ABORTED"};

/// Number of buckets the device clock offset window is split into.
static constexpr int DEVICE_CLOCK_N_BUCKETS = 10;

/// Period (ns) at which the device clock statistics of each stream are logged.
static constexpr int64_t DEVICE_CLOCK_REPORT_PERIOD_NS = 5000000000;

namespace camera_aravis2
{

//==================================================================================================
CameraDriver::CameraDriver(const std::string& name, const rclcpp::NodeOptions& options) :
  CameraAravisNodeBase(name, options),
  is_spawning_(false),
  p_white_balance_srv_(nullptr),
  p_parameter_callback_handle_(nullptr),
  is_diagnostics_published_(false),
  p_diagnostic_pub_(nullptr),
  current_num_subscribers_(0)
#ifdef WITH_NITROS
  ,
  is_nitros_enable_(false)
#endif
  ,
  is_device_clock_stamp_enable_(false),
  is_trigger_stamp_enable_(false)
{
}

//==================================================================================================
CameraDriver::~CameraDriver()
{
#ifdef WITH_NITROS
    //--- Release the per-stream CUDA resources. Safe here: the derived destructor has already run
    //--- and joined every buffer processing thread, so no frame is in flight.
    for (auto& stream : streams_)
        releaseNitrosCudaResources(stream);
#endif
}

//==================================================================================================
bool CameraDriver::isSpawning() const
{
    return (is_spawning_);
}

//==================================================================================================
void CameraDriver::setupParameters()
{
    //--- call method of parent class
    CameraAravisNodeBase::setupParameters();

    //--- stream parameters

    auto stream_names_desc = rcl_interfaces::msg::ParameterDescriptor{};
    stream_names_desc.description =
      "String list of names that are to be associated with each stream. "
      "If multiple streams are available, these names will be appended "
      "to the topic names in order to distinguish the different image "
      "streams. If omitted or less names are given than streams available, "
      "each stream will get given a name based on its ID, starting with 0.";
    stream_names_desc.read_only = true;
    declare_parameter<std::vector<std::string>>("stream_names", std::vector<std::string>({}),
                                                stream_names_desc);

    auto camera_info_urls_desc = rcl_interfaces::msg::ParameterDescriptor{};
    camera_info_urls_desc.description =
      "String list of urls to camera_info files associated with "
      "each stream. List should have the same length as the number "
      "of streams provided by the camera. If the number of URLs does "
      "not correspond to number of streams available, the minimum of "
      "both is used to set the number of streams that are to be established. "
      "If omitted, it is constructed from the camera GUID located within the "
      "current working directory, with the stream name separated by '_' appended "
      "to the file name, if more than one streams are instantiated.";
    camera_info_urls_desc.read_only = true;
    declare_parameter<std::vector<std::string>>("camera_info_urls", std::vector<std::string>({}),
                                                camera_info_urls_desc);

    auto frame_id_desc = rcl_interfaces::msg::ParameterDescriptor{};
    frame_id_desc.description =
      "Frame ID that is to be associated with the sensor and, in turn, "
      "with the image data. If multiple streams are supported by the "
      "camera, the given ID serves as a base string to which the "
      "stream name is appended, together with '_' as separator. If no "
      "frame ID is specified, the name of the node will be used.";
    frame_id_desc.read_only = true;
    declare_parameter<std::string>("frame_id", "", frame_id_desc);

    auto dyn_param_yaml_url_desc = rcl_interfaces::msg::ParameterDescriptor{};
    dyn_param_yaml_url_desc.description =
      "URL to yaml file specifying camera parameters that are to be made dynamically changeable. "
      "If left empty (as default) no dynamic parameters, apart from the camera_aravis-specific "
      "parameters will be available.";
    dyn_param_yaml_url_desc.read_only = true;
    declare_parameter<std::string>("dynamic_parameters_yaml_url", "",
                                   dyn_param_yaml_url_desc);

    auto diag_yaml_url_desc = rcl_interfaces::msg::ParameterDescriptor{};
    diag_yaml_url_desc.description =
      "URL to yaml file specifying the camera features which are to be monitored. If left "
      "empty (as default) no diagnostic features will be read and published.";
    diag_yaml_url_desc.read_only = true;
    declare_parameter<std::string>("diagnostic_yaml_url", "",
                                   diag_yaml_url_desc);

    auto diag_pub_rate_desc = rcl_interfaces::msg::ParameterDescriptor{};
    diag_pub_rate_desc.description =
      "Rate at which to read and publish the diagnostic data.";
    diag_pub_rate_desc.read_only = true;
    declare_parameter<double>("diagnostic_publishing_rate", 0.1, diag_pub_rate_desc);

    auto verbose_desc = rcl_interfaces::msg::ParameterDescriptor{};
    verbose_desc.description =
      "Activate verbose output.";
    declare_parameter<bool>("verbose", false, verbose_desc);

#ifdef WITH_NITROS
    auto nitros_enable_desc = rcl_interfaces::msg::ParameterDescriptor{};
    nitros_enable_desc.description =
      "Additionally publish each RGB8 stream as a GPU-resident NITROS image on the "
      "'<stream>/image_raw/nitros' topic for zero-copy transport to downstream Isaac ROS nodes.";
    nitros_enable_desc.read_only = true;
    declare_parameter<bool>("nitros_enable", false, nitros_enable_desc);
#endif

    //--- masking parameters
    auto mask_regions_desc = rcl_interfaces::msg::ParameterDescriptor{};
    mask_regions_desc.description =
      "List of rectangular mask regions for each stream. Format: stream_name:x,y,width,height;"
      "stream_name:x,y,width,height;... "
      "Example: 'stream0:0,800,1920,280;stream1:0,750,1920,330' "
      "Regions are filled with black pixels to prevent detection in masked areas.";
    mask_regions_desc.read_only = true;
    declare_parameter<std::string>("mask_regions", "", mask_regions_desc);

    //--- device clock timestamping parameters
    auto dev_clk_enable_desc = rcl_interfaces::msg::ParameterDescriptor{};
    dev_clk_enable_desc.description =
      "Stamp images with the camera's device timestamp mapped onto the host clock instead of the "
      "host arrival time. Intended for cameras without PTP. If false, stamps are unchanged.";
    dev_clk_enable_desc.read_only = true;
    declare_parameter<bool>("device_clock_stamp_enable", false, dev_clk_enable_desc);

    auto dev_clk_window_desc = rcl_interfaces::msg::ParameterDescriptor{};
    dev_clk_window_desc.description =
      "Length (s) of the sliding window over which the device-to-host clock offset is estimated. "
      "Images are stamped with the arrival time during the first window after start-up.";
    dev_clk_window_desc.read_only = true;
    declare_parameter<double>("device_clock_window_s", 10.0, dev_clk_window_desc);

    auto dev_clk_latency_desc = rcl_interfaces::msg::ParameterDescriptor{};
    dev_clk_latency_desc.description =
      "Constant minimum transfer latency (ms) subtracted from device clock stamps. "
      "Keep at 0 until calibrated against a reference sensor.";
    dev_clk_latency_desc.read_only = true;
    declare_parameter<double>("device_clock_latency_ms", 0.0, dev_clk_latency_desc);

    //--- trigger pulse timestamping parameters (declared in every build so launch files work)
    auto trig_enable_desc = rcl_interfaces::msg::ParameterDescriptor{};
    trig_enable_desc.description =
      "Stamp images with the time of the hardware trigger pulse that captured them, received on "
      "'trigger_topic'. Requires device_clock_stamp_enable. If false, stamps are unchanged.";
    trig_enable_desc.read_only = true;
    declare_parameter<bool>("trigger_stamp_enable", false, trig_enable_desc);

    auto trig_topic_desc        = rcl_interfaces::msg::ParameterDescriptor{};
    trig_topic_desc.description = "Topic of camera_trigger_msgs/CameraTrigger pulse messages.";
    trig_topic_desc.read_only   = true;
    declare_parameter<std::string>("trigger_topic", "/camera_trigger", trig_topic_desc);

    auto trig_period_desc        = rcl_interfaces::msg::ParameterDescriptor{};
    trig_period_desc.description = "Trigger period (s). Stamps are rounded onto this grid when no "
                                   "valid pulses are received.";
    trig_period_desc.read_only   = true;
    declare_parameter<double>("trigger_period_s", 0.05, trig_period_desc);

    auto trig_latency_desc = rcl_interfaces::msg::ParameterDescriptor{};
    trig_latency_desc.description =
      "Pairing only: expected delay (ms) from the trigger pulse to the device clock stamp "
      "(min exposure + readout + network, 0-18 ms). Subtracted before pairing a frame with a "
      "pulse. Once paired, frames are predicted from each camera's own clock offset.";
    trig_latency_desc.read_only = true;
    declare_parameter<double>("trigger_latency_ms", 9.0, trig_latency_desc);

    auto trig_pair_tol_desc = rcl_interfaces::msg::ParameterDescriptor{};
    trig_pair_tol_desc.description =
      "Pairing only: maximum distance (ms) between a frame and a pulse. Must be below half the "
      "trigger period.";
    trig_pair_tol_desc.read_only = true;
    declare_parameter<double>("trigger_pair_tolerance_ms", 15.0, trig_pair_tol_desc);

    auto trig_tol_desc = rcl_interfaces::msg::ParameterDescriptor{};
    trig_tol_desc.description =
      "Once paired: maximum distance (ms) between the predicted capture time and a pulse for a "
      "match. Must be below half the trigger period. Frames without a pulse in range keep their "
      "device clock stamp.";
    trig_tol_desc.read_only = true;
    declare_parameter<double>("trigger_tolerance_ms", 1.0, trig_tol_desc);

    auto trig_holdover_desc = rcl_interfaces::msg::ParameterDescriptor{};
    trig_holdover_desc.description =
      "Time (s) without a matched frame after which a camera's clock offset is dropped and "
      "frames are paired with pulses again.";
    trig_holdover_desc.read_only = true;
    declare_parameter<double>("trigger_holdover_s", 10.0, trig_holdover_desc);

    auto trig_stale_desc        = rcl_interfaces::msg::ParameterDescriptor{};
    trig_stale_desc.description = "Time (s) without a valid pulse after which stamps are rounded "
                                  "onto the trigger period grid.";
    trig_stale_desc.read_only   = true;
    declare_parameter<double>("trigger_stale_s", 0.5, trig_stale_desc);

    //--- register parameter change callback
    p_parameter_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&CameraDriver::handleDynamicParameterChange, this, std::placeholders::_1));
}

//==================================================================================================
bool CameraDriver::setupCameraStreamStructs()
{
    //--- get number of streams and associated names

    int num_streams = discoverNumberOfStreams();

    auto stream_names     = get_parameter("stream_names").as_string_array();
    auto camera_info_urls = get_parameter("camera_info_urls").as_string_array();
    auto base_frame_id    = get_parameter("frame_id").as_string();

#ifdef WITH_NITROS
    is_nitros_enable_ = get_parameter("nitros_enable").as_bool();
#endif

    is_device_clock_stamp_enable_ = get_parameter("device_clock_stamp_enable").as_bool();
    double dev_clk_window_s       = get_parameter("device_clock_window_s").as_double();
    const double DEV_CLK_LAT_MS   = get_parameter("device_clock_latency_ms").as_double();
    if (dev_clk_window_s <= 0.0)
    {
        config_warn_msgs_.push_back("'device_clock_window_s' must be > 0. Using 10 s.");
        dev_clk_window_s = 10.0;
    }

    //--- with a tick frequency of 0, aravis returns the system time as device time, so the
    //--- mapper would silently converge to an offset of ~0 and stamp with arrival time
    if (is_device_clock_stamp_enable_ && arv_camera_is_gv_device(p_camera_))
    {
        int64_t tick_frequency = 0;
        if (!getFeatureValue<int64_t>("GevTimestampTickFrequency", tick_frequency) ||
            tick_frequency <= 0)
        {
            config_warn_msgs_.push_back(
              "GevTimestampTickFrequency is 0 or unreadable: device timestamps would be system "
              "time. Device clock stamping disabled.");
            is_device_clock_stamp_enable_ = false;
        }
        else
        {
            RCLCPP_INFO(logger_, "GevTimestampTickFrequency: %ld Hz.", tick_frequency);
        }
    }

    if (is_device_clock_stamp_enable_)
    {
        RCLCPP_INFO(logger_, "Device clock stamping enabled (window %.1f s, latency %.2f ms). "
                             "Using arrival time until the clock offset has converged.",
                    dev_clk_window_s, DEV_CLK_LAT_MS);
    }

    //--- trigger pulse stamping
    is_trigger_stamp_enable_ = get_parameter("trigger_stamp_enable").as_bool();
    trigger_topic_           = get_parameter("trigger_topic").as_string();
    TriggerStampConfig trigger_config;
    trigger_config.period_ns =
      static_cast<int64_t>(get_parameter("trigger_period_s").as_double() * 1e9);
    trigger_config.latency_ns =
      static_cast<int64_t>(get_parameter("trigger_latency_ms").as_double() * 1e6);
    trigger_config.tolerance_ns =
      static_cast<int64_t>(get_parameter("trigger_tolerance_ms").as_double() * 1e6);
    trigger_config.pair_tolerance_ns =
      static_cast<int64_t>(get_parameter("trigger_pair_tolerance_ms").as_double() * 1e6);
    trigger_config.holdover_ns =
      static_cast<int64_t>(get_parameter("trigger_holdover_s").as_double() * 1e9);
    trigger_config.stale_ns =
      static_cast<int64_t>(get_parameter("trigger_stale_s").as_double() * 1e9);
    trigger_period_ns_ = trigger_config.period_ns;
    if (is_trigger_stamp_enable_ && !is_device_clock_stamp_enable_)
    {
        config_warn_msgs_.push_back(
          "trigger_stamp_enable requires device_clock_stamp_enable. Trigger stamping disabled.");
        is_trigger_stamp_enable_ = false;
    }
#ifndef WITH_TRIGGER_STAMP
    if (is_trigger_stamp_enable_)
    {
        config_warn_msgs_.push_back(
          "Built without camera_trigger_msgs. Trigger stamping disabled.");
        is_trigger_stamp_enable_ = false;
    }
#endif
    if (is_trigger_stamp_enable_)
    {
        try
        {
            TriggerStamper().configure(trigger_config);
        }
        catch (const std::invalid_argument& e)
        {
            config_warn_msgs_.push_back(std::string(e.what()) + " Trigger stamping disabled.");
            is_trigger_stamp_enable_ = false;
        }
    }
    trigger_config_ = trigger_config;
    // The trigger subscription is created in setupTriggerStamping(), after the camera features
    // (TriggerMode) have been applied.

    bool is_camera_info_url_param_empty = camera_info_urls.empty();

    //--- check if one camera_info_url is specified
    if (is_camera_info_url_param_empty)
    {
        RCLCPP_WARN(logger_, "No camera_info_url specified. Initializing from camera GUID.");

        // Here only empty strings are pushed into list as placeholders. The actual construction of
        // the url is done later, when the stream names are set.
        for (int i = 0; i < num_streams; i++)
            camera_info_urls.push_back("");
    }

    //--- check if number of camera_info_url corresponds to available number of streams
    if (static_cast<int>(camera_info_urls.size()) != num_streams)
    {
        if (static_cast<int>(camera_info_urls.size()) > num_streams)
        {
            camera_info_urls.resize(num_streams);
            RCLCPP_WARN(logger_,
                        "Insufficient number of streams supported by camera.");
            RCLCPP_WARN(logger_,
                        "Truncating 'camera_info_urls' to first %i elements.",
                        num_streams);
        }
        else
        {
            RCLCPP_WARN(logger_,
                        "Insufficient 'camera_info_urls' specified.");
            RCLCPP_WARN(logger_,
                        "only instantiating %i streams (corresponding to  number of "
                        "'camera_info_urls').",
                        static_cast<int>(camera_info_urls.size()));
            num_streams = static_cast<int>(camera_info_urls.size());
        }
    }

    //--- check if frame_id is empty
    if (base_frame_id.empty())
    {
        base_frame_id = this->get_fully_qualified_name();
        base_frame_id.replace(0, 1, "");  // remove first '/'
        std::replace(base_frame_id.begin(), base_frame_id.end(), '/', '_');
    }

    //--- set up structs
    const std::string GUID_STR = CameraAravisNodeBase::constructCameraGuidStr(p_camera_);
    streams_                   = std::vector<Stream>(num_streams);
    for (uint i = 0; i < streams_.size(); ++i)
    {
        Stream& stream = streams_[i];

        stream.clock_mapper.configure(static_cast<int64_t>(dev_clk_window_s * 1e9),
                                      DEVICE_CLOCK_N_BUCKETS,
                                      static_cast<int64_t>(DEV_CLK_LAT_MS * 1e6));
        if (is_trigger_stamp_enable_)
            stream.trigger_stamper.configure(trigger_config);  // validated above

        //--- if no or insufficient stream names are specified, use ID as name
        stream.name            = (i < stream_names.size())
                                   ? stream_names[i]
                                   : ("stream" + std::to_string(i));
        stream.sensor.frame_id = (!stream_names.empty() || num_streams > 1)
                                   ? base_frame_id + "_" + stream.name
                                   : base_frame_id;

        //--- get camera_info url
        if (is_camera_info_url_param_empty)
        {
            if (streams_.size() > 1)
                stream.camera_info_url = "file://" + GUID_STR + "_" + stream.name + ".yaml";
            else
                stream.camera_info_url = "file://" + GUID_STR + ".yaml";

            // replace whitespaces in url (coming from GUID) with '_'
            std::replace(stream.camera_info_url.begin(), stream.camera_info_url.end(), ' ', '_');
        }
        else
        {
            stream.camera_info_url = camera_info_urls[i];

            //--- add 'file://' to beginning of camera_info_url
            if (stream.camera_info_url.find("file://") != 0)
                stream.camera_info_url = "file://" + stream.camera_info_url;
        }

        //--- setup image topic and create publisher
        std::string topic_name = this->get_name();
        // p_transport            = new image_transport::ImageTransport(pnh);
        // if more than one stream available, add stream name
        if (!stream_names.empty() || num_streams > 1)
            topic_name += "/" + stream.name;
        topic_name += "/image_raw";

#ifndef WITH_MATCHED_EVENTS
        stream.camera_pub = image_transport::create_camera_publisher(this, topic_name);
#else
        rclcpp::PublisherOptions pub_options;
        pub_options.event_callbacks.matched_callback =
          std::bind(&CameraDriver::handleMessageSubscriptionChange, this,
                    std::placeholders::_1);
        stream.camera_pub =
          image_transport::create_camera_publisher(this, topic_name,
                                                   rmw_qos_profile_default, pub_options);
#endif

        //--- initialize camera_info manager
        // NOTE: Previously, separate node handles where used for CameraInfoManagers in case of a
        // Multi-source Camera. Uncertain if this is still relevant.
        stream.p_camera_info_manager.reset(
          new camera_info_manager::CameraInfoManager(this, stream.sensor.frame_id));
        bool is_successful = stream.p_camera_info_manager->loadCameraInfo(stream.camera_info_url);
        if (!is_successful)
            return false;

#ifdef WITH_NITROS
        //--- create managed NITROS publisher for GPU-accelerated image transport
        if (is_nitros_enable_)
        {
            stream.p_nitros_pub = std::make_shared<
              nvidia::isaac_ros::nitros::ManagedNitrosPublisher<
                nvidia::isaac_ros::nitros::NitrosImage>>(
              this, topic_name + "/nitros",
              nvidia::isaac_ros::nitros::nitros_image_rgb8_t::supported_type_name);

            //--- the CPU image_raw image is not published under NITROS, but camera_info still must
            //--- be. Publish it on the conventional sibling topic of image_raw (the same topic the
            //--- image_transport::CameraPublisher would use), with default reliable QoS.
            const std::string cam_info_topic =
              topic_name.substr(0, topic_name.rfind('/')) + "/camera_info";
            stream.p_cam_info_pub =
              this->create_publisher<sensor_msgs::msg::CameraInfo>(cam_info_topic, rclcpp::QoS(10));

            //--- create the dedicated CUDA stream the per-frame NITROS path dispatches onto
            if (!setUpNitrosCudaStream(stream))
                return false;
        }
#endif
    }

    //--- check if at least one stream was initialized
    if (streams_.empty())
    {
        RCLCPP_FATAL(logger_, "Something went wrong in the initialization of the camera streams.");
        return false;
    }

    //--- set up masking regions
    if (!setupMaskingRegions())
        return false;

    return true;
}

//==================================================================================================
void CameraDriver::filterParameterListNames(
  std::vector<std::pair<std::string, rclcpp::ParameterValue>>& parameter_list)
{
    int number;
    char new_name[100];
    for (auto& param : parameter_list)
    {
        if (sscanf(param.first.c_str(), "#%d_%s", &number, new_name) < 2)
            continue;

        param.first = std::string(new_name);
    }
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::getDeviceControlParameterList(
  const std::string& param_name,
  std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const
{
    return getNestedParameterList("DeviceControl", param_name, param_values);
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::setDeviceControlSettings()
{
    GuardedGError err;

    rclcpp::ParameterValue tmp_param_value;
    std::vector<std::pair<std::string, rclcpp::ParameterValue>> tmp_param_values;

    bool is_parameter_set;

    //--- get and set given custom features at beginning of image format control
    RCLCPP_DEBUG(logger_, "Evaluating 'DeviceControl.*'.");
    is_parameter_set = getDeviceControlParameterList("", tmp_param_values);
    if (is_parameter_set)
        setFeatureValuesFromParameterList(tmp_param_values);

    return true;
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::getTransportLayerControlParameter(
  const std::string& param_name,
  rclcpp::ParameterValue& param_value) const
{
    return getNestedParameter("TransportLayerControl", param_name, param_value);
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::getTransportLayerControlParameterList(
  const std::string& param_name,
  std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const
{
    return getNestedParameterList("TransportLayerControl", param_name, param_values);
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::setTransportLayerControlSettings()
{
    bool isSuccessful = true;

    GuardedGError err;

    std::string tmp_feature_name;
    rclcpp::ParameterValue tmp_param_value;
    std::vector<std::pair<std::string, rclcpp::ParameterValue>> tmp_param_values;

    bool is_parameter_set;

    //--- get and set given custom features at beginning of transport layer control
    tmp_feature_name = "BEGIN";
    RCLCPP_DEBUG(logger_, "Evaluating 'TransportLayerControl.%s'.", tmp_feature_name.c_str());
    is_parameter_set = getTransportLayerControlParameterList(tmp_feature_name,
                                                             tmp_param_values);
    if (is_parameter_set)
    {
        filterParameterListNames(tmp_param_values);
        setFeatureValuesFromParameterList(tmp_param_values);
    }

    //--- set technology specific transport layer controls
    isSuccessful &= setTechSpecificTlControlSettings();

    //--- get and set given custom features at end of transport layer control
    tmp_feature_name = "END";
    RCLCPP_DEBUG(logger_, "Evaluating 'TransportLayerControl.%s'.",
                 tmp_feature_name.c_str());
    is_parameter_set = getTransportLayerControlParameterList(tmp_feature_name,
                                                             tmp_param_values);
    if (is_parameter_set)
    {
        filterParameterListNames(tmp_param_values);
        setFeatureValuesFromParameterList(tmp_param_values);
    }

    return isSuccessful;
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::getImageFormatControlParameter(
  const std::string& param_name,
  rclcpp::ParameterValue& param_value) const
{
    return getNestedParameter("ImageFormatControl", param_name, param_value);
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::getImageFormatControlParameterList(
  const std::string& param_name,
  std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const
{
    return getNestedParameterList("ImageFormatControl", param_name, param_values);
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::setImageFormatControlSettings()
{
    GuardedGError err;

    for (uint i = 0; i < streams_.size(); ++i)
    {
        // NOTE: Not all parameters are essential, which is why only the success of some parameters
        // are checked.
        bool is_successful = true;

        Stream& stream      = streams_[i];
        Sensor& sensor      = stream.sensor;
        ImageRoi& image_roi = stream.image_roi;

        std::string tmp_feature_name;
        rclcpp::ParameterValue tmp_param_value;
        std::vector<std::pair<std::string, rclcpp::ParameterValue>> tmp_param_values;
        gint64 tmp_min_int, tmp_max_int;

        bool is_parameter_set;

        //--- set source, if applicable
        if (streams_.size() > 1)
        {
            // TODO(boitumeloruf): make more source selector more generic
            std::string src_selector_val = "Source" + std::to_string(i);
            setFeatureValue<std::string>("SourceSelector", src_selector_val);
        }

        //--- get and set given custom features at beginning of image format control
        tmp_feature_name = "BEGIN";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameterList(tmp_feature_name,
                                                              tmp_param_values);
        if (is_parameter_set)
        {
            filterParameterListNames(tmp_param_values);
            setFeatureValuesFromParameterList(tmp_param_values, i);
        }

        //--- for specific parameters, proceed as follows:
        //---   1. Check and read parameter from launch parameters
        //---   2. If provided in launch parameter, set value on device
        //---   3. Get the set value from the device and store it in corresponding struct
        //---   4. If specific parameter was given in the launch parameters, check against the
        //---       actual value which has been read from the camera and issue a warning message
        //---       if applicable
        //---
        //---   For bounded feature values (e.g. image size), get the bounds prior to setting
        //---   the value and use appropriate method that will truncate value to bounds

        //--- PixelFormat
        tmp_feature_name = "PixelFormat";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<std::string>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<std::string>(tmp_feature_name, sensor.pixel_format);
        if (is_parameter_set &&
            !isParameterValueEqualTo<std::string>(tmp_param_value, sensor.pixel_format, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- get conversion function and number of bits per pixel corresponding to pixel format
        const auto itr = CONVERSIONS_DICTIONARY.find(sensor.pixel_format);
        if (itr != CONVERSIONS_DICTIONARY.end())
            stream.cvt_pixel_format = itr->second;
        else
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "There is no known conversion from '" +
                                        sensor.pixel_format +
                                        "' to a usual ROS image encoding. " +
                                        "Likely you need to implement one.");

        //--- get bits per pixel
        sensor.n_bits_pixel =
          ARV_PIXEL_FORMAT_BIT_PER_PIXEL(arv_camera_get_pixel_format(p_camera_, err.ref()));
        CHECK_SUCCESS_GERROR_MSG(err, logger_, "In getting 'Bits per Pixel'.", is_successful);

        //--- get sensor size
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.SensorWidth' and "
                              "'ImageFormatControl.SensorHeight' for stream %i.",
                     i);
        getFeatureValue<int>("SensorWidth", sensor.width);
        getFeatureValue<int>("SensorHeight", sensor.height);

        //--- horizontal and vertical flip
        tmp_feature_name = "ReverseX";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<bool>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<bool>(tmp_feature_name, sensor.reverse_x);
        if (is_parameter_set &&
            !isParameterValueEqualTo<bool>(tmp_param_value, sensor.reverse_x, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        tmp_feature_name = "ReverseY";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<bool>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<bool>(tmp_feature_name, sensor.reverse_y);
        if (is_parameter_set &&
            !isParameterValueEqualTo<bool>(tmp_param_value, sensor.reverse_y, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- horizontal and vertical binning
        tmp_feature_name = "BinningHorizontal";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<int64_t>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<int>(tmp_feature_name, sensor.binning_x);
        if (is_parameter_set &&
            !isParameterValueEqualTo<int64_t>(tmp_param_value, sensor.binning_x, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        tmp_feature_name = "BinningHorizontalMode";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<std::string>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<std::string>(tmp_feature_name, sensor.binning_mode_x);
        if (is_parameter_set &&
            !isParameterValueEqualTo<std::string>(tmp_param_value, sensor.binning_mode_x, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        tmp_feature_name = "BinningVertical";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<int64_t>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<int>(tmp_feature_name, sensor.binning_y);
        if (is_parameter_set &&
            !isParameterValueEqualTo<int64_t>(tmp_param_value, sensor.binning_y, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        tmp_feature_name = "BinningVerticalMode";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<std::string>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<std::string>(tmp_feature_name, sensor.binning_mode_y);
        if (is_parameter_set &&
            !isParameterValueEqualTo<std::string>(tmp_param_value, sensor.binning_mode_y, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- image roi width
        //--- separately get the feature bounds in order to have them even if the width is not
        //--- to be set
        tmp_feature_name = "Width";
        tmp_min_int      = 0;
        tmp_max_int      = sensor.width;
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        arv_device_get_integer_feature_bounds(p_device_, tmp_feature_name.c_str(),
                                              &tmp_min_int, &tmp_max_int, err.ref());
        image_roi.width_min = tmp_min_int,
        image_roi.width_max = tmp_max_int;
        CHECK_GERROR_MSG(err, logger_, "In getting bounds for feature '" + tmp_feature_name + "'.");

        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<int64_t>(
              tmp_feature_name, tmp_param_value, tmp_min_int, tmp_max_int, i);
        getFeatureValue<int>(tmp_feature_name, image_roi.width);
        if (is_parameter_set &&
            !isParameterValueEqualTo<int64_t>(tmp_param_value, image_roi.width, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- image roi height
        //--- separately get the feature bounds in order to have them even if the height is not
        //--- to be set
        tmp_feature_name = "Height";
        tmp_min_int      = 0;
        tmp_max_int      = sensor.height;
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        arv_device_get_integer_feature_bounds(p_device_, tmp_feature_name.c_str(),
                                              &tmp_min_int, &tmp_max_int, err.ref());
        image_roi.height_min = tmp_min_int,
        image_roi.height_max = tmp_max_int;
        CHECK_GERROR_MSG(err, logger_, "In getting bounds for feature '" + tmp_feature_name + "'.");

        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<int64_t>(
              tmp_feature_name, tmp_param_value, tmp_min_int, tmp_max_int, i);
        getFeatureValue<int>(tmp_feature_name, image_roi.height);
        if (is_parameter_set &&
            !isParameterValueEqualTo<int64_t>(tmp_param_value, image_roi.height, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- image roi offset x
        tmp_feature_name = "OffsetX";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<int64_t>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<int>(tmp_feature_name, image_roi.x);
        if (is_parameter_set &&
            !isParameterValueEqualTo<int64_t>(tmp_param_value, image_roi.x, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- image roi height
        tmp_feature_name = "OffsetY";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<int64_t>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<int>(tmp_feature_name, image_roi.y);
        if (is_parameter_set &&
            !isParameterValueEqualTo<int64_t>(tmp_param_value, image_roi.y, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- get and set given custom features at end of image format control
        tmp_feature_name = "END";
        RCLCPP_DEBUG(logger_, "Evaluating 'ImageFormatControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getImageFormatControlParameterList(tmp_feature_name,
                                                              tmp_param_values);
        if (is_parameter_set)
        {
            filterParameterListNames(tmp_param_values);
            setFeatureValuesFromParameterList(tmp_param_values, i);
        }

        // NOTE: Not all parameters are essential, which is why only the success of some parameters
        // are checked.
        if (!is_successful)
            return false;
    }

    return true;
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::getAcquisitionControlParameter(
  const std::string& param_name,
  rclcpp::ParameterValue& param_value) const
{
    return getNestedParameter("AcquisitionControl", param_name, param_value);
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::getAcquisitionControlParameterList(
  const std::string& param_name,
  std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const
{
    return getNestedParameterList("AcquisitionControl", param_name, param_values);
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::setAcquisitionControlSettings()
{
    GuardedGError err;

    for (uint i = 0; i < streams_.size(); ++i)
    {
        Stream& stream               = streams_[i];
        AcquisitionControl& acq_ctrl = stream.acquisition_control;

        std::string tmp_feature_name;
        rclcpp::ParameterValue tmp_param_value;
        std::vector<std::pair<std::string, rclcpp::ParameterValue>> tmp_param_values;

        gdouble tmp_min_dbl,
          tmp_max_dbl;

        bool is_parameter_set;

        //--- set source, if applicable
        if (streams_.size() > 1)
        {
            // TODO(boitumeloruf): make more source selector more generic
            std::string src_selector_val = "Source" + std::to_string(i);
            setFeatureValue<std::string>("SourceSelector", src_selector_val);
        }

        //--- get and set given custom features at beginning of acquisition control
        tmp_feature_name = "BEGIN";
        RCLCPP_DEBUG(logger_, "Evaluating 'AcquisitionControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAcquisitionControlParameterList(tmp_feature_name,
                                                              tmp_param_values);
        if (is_parameter_set)
        {
            filterParameterListNames(tmp_param_values);
            setFeatureValuesFromParameterList(tmp_param_values, i);
        }

        //--- for specific parameters, proceed as follows:
        //---   1. Check and read parameter from launch parameters
        //---   2. If provided in launch parameter, set value on device
        //---   3. Get the set value from the device and store it in corresponding struct
        //---   4. If specific parameter was given in the launch parameters, check against the
        //---       actual value which has been read from the camera and issue a warning message
        //---       if applicable
        //---
        //---   For bounded feature values (e.g. frame rate), use function that will also get
        //---   the bounds and truncate the value accordingly

        //--- Acquisition Mode
        tmp_feature_name = "AcquisitionMode";
        RCLCPP_DEBUG(logger_, "Evaluating 'AcquisitionControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAcquisitionControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<std::string>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<std::string>(tmp_feature_name, acq_ctrl.acquisition_mode);
        if (is_parameter_set &&
            !isParameterValueEqualTo<std::string>(tmp_param_value, acq_ctrl.acquisition_mode, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- Acquisition Frame Count
        //--- get and set only if acquisition mode is set to multi frame
        if (arv_acquisition_mode_from_string(acq_ctrl.acquisition_mode.c_str()) ==
            ARV_ACQUISITION_MODE_MULTI_FRAME)
        {
            tmp_feature_name = "AcquisitionFrameCount";
            RCLCPP_DEBUG(logger_, "Evaluating 'AcquisitionControl.%s' for stream %i.",
                         tmp_feature_name.c_str(), i);
            is_parameter_set = getAcquisitionControlParameter(tmp_feature_name, tmp_param_value);
            if (is_parameter_set)
                setFeatureValueFromParameter<int64_t>(tmp_feature_name, tmp_param_value, i);
        }
        getFeatureValue<int>(tmp_feature_name, acq_ctrl.frame_count);
        if (is_parameter_set &&
            !isParameterValueEqualTo<int64_t>(tmp_param_value, acq_ctrl.frame_count, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- Exposure Mode
        tmp_feature_name = "ExposureMode";
        RCLCPP_DEBUG(logger_, "Evaluating 'AcquisitionControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAcquisitionControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<std::string>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<std::string>(tmp_feature_name, acq_ctrl.exposure_mode);
        if (is_parameter_set &&
            !isParameterValueEqualTo<std::string>(tmp_param_value, acq_ctrl.exposure_mode, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- Exposure Auto
        tmp_feature_name = "ExposureAuto";
        RCLCPP_DEBUG(logger_, "Evaluating 'AcquisitionControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAcquisitionControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<std::string>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<std::string>(tmp_feature_name, acq_ctrl.exposure_auto);
        if (is_parameter_set &&
            !isParameterValueEqualTo<std::string>(tmp_param_value, acq_ctrl.exposure_auto, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- Exposure Time
        //--- set only if auto exposure is off and exposure mode is set to timed
        tmp_feature_name = "ExposureTime";
        RCLCPP_DEBUG(logger_, "Evaluating 'AcquisitionControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAcquisitionControlParameter(tmp_feature_name, tmp_param_value);
        if (arv_auto_from_string(acq_ctrl.exposure_auto.c_str()) ==
              ARV_AUTO_OFF &&
            arv_exposure_mode_from_string(acq_ctrl.exposure_mode.c_str()) ==
              ARV_EXPOSURE_MODE_TIMED &&
            is_parameter_set)
            setFeatureValueFromParameter<double>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<double>(tmp_feature_name, acq_ctrl.exposure_time);
        if (is_parameter_set &&
            !isParameterValueEqualTo<double>(tmp_param_value, acq_ctrl.exposure_time, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- Acquisition Frame Rate
        //--- only set if it is enabled
        tmp_feature_name = "AcquisitionFrameRateEnable";
        RCLCPP_DEBUG(logger_, "Evaluating 'AcquisitionControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAcquisitionControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<bool>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<bool>(tmp_feature_name, acq_ctrl.is_frame_rate_enable);
        if (is_parameter_set &&
            !isParameterValueEqualTo<bool>(tmp_param_value, acq_ctrl.is_frame_rate_enable, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        tmp_feature_name = "AcquisitionFrameRate";
        RCLCPP_DEBUG(logger_, "Evaluating 'AcquisitionControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAcquisitionControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
        {
            if (acq_ctrl.is_frame_rate_enable)
            {
                tmp_min_dbl = 0;
                tmp_max_dbl = DBL_MAX;
                setBoundedFeatureValueFromParameter<double>(tmp_feature_name, tmp_param_value,
                                                            &tmp_min_dbl, &tmp_max_dbl, i);
                acq_ctrl.frame_rate_min = tmp_min_dbl;
                acq_ctrl.frame_rate_max = tmp_max_dbl;
            }
            else
            {
                config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                            "Could not set frame rate. " +
                                            "AcquisitionFrameRateEnable:" +
                                            ((acq_ctrl.is_frame_rate_enable)
                                               ? "true"
                                               : "false"));
            }
        }
        getFeatureValue<double>(tmp_feature_name, acq_ctrl.frame_rate);
        if (is_parameter_set &&
            acq_ctrl.is_frame_rate_enable &&
            !isParameterValueEqualTo<double>(tmp_param_value, acq_ctrl.frame_rate, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        //--- get and set given custom features at end of acquisition control
        tmp_feature_name = "END";
        RCLCPP_DEBUG(logger_, "Evaluating 'AcquisitionControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAcquisitionControlParameterList(tmp_feature_name,
                                                              tmp_param_values);
        if (is_parameter_set)
        {
            filterParameterListNames(tmp_param_values);
            setFeatureValuesFromParameterList(tmp_param_values, i);
        }
    }

    return true;
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::getAnalogControlParameter(
  const std::string& param_name,
  rclcpp::ParameterValue& param_value) const
{
    return getNestedParameter("AnalogControl", param_name, param_value);
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::getAnalogControlParameterList(
  const std::string& param_name,
  std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const
{
    return getNestedParameterList("AnalogControl", param_name, param_values);
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::setAnalogControlSettings()
{
    GuardedGError err;

    for (uint i = 0; i < streams_.size(); ++i)
    {
        Stream& stream             = streams_[i];
        AnalogControl& analog_ctrl = stream.analog_control;

        std::string tmp_feature_name;
        rclcpp::ParameterValue tmp_param_value;
        std::vector<std::pair<std::string, rclcpp::ParameterValue>> tmp_param_values;

        gdouble tmp_min_dbl, tmp_max_dbl, tmp_value_dbl;

        bool is_parameter_set;

        //--- set source, if applicable
        if (streams_.size() > 1)
        {
            // TODO(boitumeloruf): make more source selector more generic
            std::string src_selector_val = "Source" + std::to_string(i);
            setFeatureValue<std::string>("SourceSelector", src_selector_val);
        }

        //--- get and set given custom features at beginning of analog control
        tmp_feature_name = "BEGIN";
        RCLCPP_DEBUG(logger_, "Evaluating 'AnalogControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAnalogControlParameterList(tmp_feature_name,
                                                         tmp_param_values);
        if (is_parameter_set)
        {
            filterParameterListNames(tmp_param_values);
            setFeatureValuesFromParameterList(tmp_param_values, i);
        }

        //--- for specific auto parameters, proceed as follows:
        //---   1. Check and read parameter from launch parameters
        //---   2. If provided in launch parameter, set value on device
        //---   3. Get the set value from the device and store it in corresponding struct
        //---   4. If specific parameter was given in the launch parameters, check against the
        //---       actual value which has been read from the camera and issue a warning message
        //---       if applicable
        //---
        //--- if corresponding auto modes are deactivated, proceed as follows to set specific
        //--- values:
        //---   1. get nested parameter list for corresponding feature
        //---   2. parameter list will hold key-value pairs consisting of selector value and
        //---       actual value
        //---   3. thus, loop through nested parameter list
        //---       a) use key to set value of selector
        //---       b) set value to actual parameter by considering bounds
        //---       c) get accepted value, store into struct, compare against given parameter,
        //---           and issue warning message, if applicable

        //--- Gain
        tmp_feature_name = "GainAuto";
        RCLCPP_DEBUG(logger_, "Evaluating 'AnalogControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAnalogControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<std::string>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<std::string>(tmp_feature_name, analog_ctrl.gain_auto);
        if (is_parameter_set &&
            !isParameterValueEqualTo<std::string>(tmp_param_value, analog_ctrl.gain_auto, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        if (arv_auto_from_string(analog_ctrl.gain_auto.c_str()) == ARV_AUTO_OFF)
        {
            tmp_feature_name = "Gain";
            RCLCPP_DEBUG(logger_, "Evaluating 'AnalogControl.%s' for stream %i.",
                         tmp_feature_name.c_str(), i);
            is_parameter_set = getAnalogControlParameterList(tmp_feature_name,
                                                             tmp_param_values);
            if (is_parameter_set)
            {
                for (auto itr = tmp_param_values.begin(); itr != tmp_param_values.end(); ++itr)
                {
                    //--- set selector
                    setFeatureValue<std::string>("GainSelector", itr->first);

                    //--- set bounded feature
                    setBoundedFeatureValueFromParameter<double>(tmp_feature_name.c_str(),
                                                                itr->second,
                                                                &tmp_min_dbl, &tmp_max_dbl, i);
                    //--- get set value
                    getFeatureValue<double>(tmp_feature_name, tmp_value_dbl);
                    if (!isParameterValueEqualTo<double>(itr->second, tmp_value_dbl, i))
                        config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                                    "'" + tmp_feature_name + "." + itr->first +
                                                    "' is not as specified.");

                    //--- store into struct
                    analog_ctrl.gain.push_back(std::make_tuple(itr->first, tmp_value_dbl,
                                                               tmp_min_dbl, tmp_max_dbl));
                }
            }
        }

        //--- Black Level
        tmp_feature_name = "BlackLevelAuto";
        RCLCPP_DEBUG(logger_, "Evaluating 'AnalogControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAnalogControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<std::string>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<std::string>(tmp_feature_name, analog_ctrl.black_level_auto);
        if (is_parameter_set &&
            !isParameterValueEqualTo<std::string>(tmp_param_value, analog_ctrl.black_level_auto, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        if (arv_auto_from_string(analog_ctrl.black_level_auto.c_str()) == ARV_AUTO_OFF)
        {
            tmp_feature_name = "BlackLevel";
            RCLCPP_DEBUG(logger_, "Evaluating 'AnalogControl.%s' for stream %i.",
                         tmp_feature_name.c_str(), i);
            is_parameter_set = getAnalogControlParameterList(tmp_feature_name,
                                                             tmp_param_values);
            if (is_parameter_set)
            {
                for (auto itr = tmp_param_values.begin(); itr != tmp_param_values.end(); ++itr)
                {
                    //--- set selector
                    setFeatureValue<std::string>("BlackLevelSelector", itr->first);

                    //--- set bounded feature
                    setBoundedFeatureValueFromParameter<double>(tmp_feature_name.c_str(),
                                                                itr->second,
                                                                &tmp_min_dbl, &tmp_max_dbl, i);

                    //--- get set value
                    getFeatureValue<double>(tmp_feature_name, tmp_value_dbl);
                    if (!isParameterValueEqualTo<double>(itr->second, tmp_value_dbl, i))
                        config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                                    "'" + tmp_feature_name + "." + itr->first +
                                                    "' is not as specified.");

                    //--- store into struct
                    analog_ctrl.black_level.push_back(std::make_tuple(itr->first, tmp_value_dbl,
                                                                      tmp_min_dbl, tmp_max_dbl));
                }
            }
        }

        //--- White Balance
        tmp_feature_name = "BalanceWhiteAuto";
        RCLCPP_DEBUG(logger_, "Evaluating 'AnalogControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAnalogControlParameter(tmp_feature_name, tmp_param_value);
        if (is_parameter_set)
            setFeatureValueFromParameter<std::string>(tmp_feature_name, tmp_param_value, i);
        getFeatureValue<std::string>(tmp_feature_name, analog_ctrl.balance_white_auto);
        if (is_parameter_set &&
            !isParameterValueEqualTo<std::string>(tmp_param_value,
                                                  analog_ctrl.balance_white_auto, i))
            config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                        "'" + tmp_feature_name + "' is not as specified.");

        if (arv_auto_from_string(analog_ctrl.balance_white_auto.c_str()) == ARV_AUTO_OFF)
        {
            tmp_feature_name = "BalanceRatio";
            RCLCPP_DEBUG(logger_, "Evaluating 'AnalogControl.%s' for stream %i.",
                         tmp_feature_name.c_str(), i);
            is_parameter_set = getAnalogControlParameterList(tmp_feature_name,
                                                             tmp_param_values);
            if (is_parameter_set)
            {
                for (auto itr = tmp_param_values.begin(); itr != tmp_param_values.end(); ++itr)
                {
                    //--- set selector
                    setFeatureValue<std::string>("BalanceRatioSelector", itr->first);

                    //--- set bounded feature
                    setBoundedFeatureValueFromParameter<double>(tmp_feature_name.c_str(),
                                                                itr->second,
                                                                &tmp_min_dbl, &tmp_max_dbl, i);

                    //--- get set value
                    getFeatureValue<double>(tmp_feature_name, tmp_value_dbl);
                    if (!isParameterValueEqualTo<double>(itr->second, tmp_value_dbl, i))
                        config_warn_msgs_.push_back("Stream " + std::to_string(i) + ": " +
                                                    "'" + tmp_feature_name + "." + itr->first +
                                                    "' is not as specified.");

                    //--- store into struct
                    analog_ctrl.balance_ratio.push_back(std::make_tuple(itr->first, tmp_value_dbl,
                                                                        tmp_min_dbl, tmp_max_dbl));
                }
            }
        }

        //--- get and set given custom features at end of analog control
        tmp_feature_name = "END";
        RCLCPP_DEBUG(logger_, "Evaluating 'AnalogControl.%s' for stream %i.",
                     tmp_feature_name.c_str(), i);
        is_parameter_set = getAnalogControlParameterList(tmp_feature_name,
                                                         tmp_param_values);
        if (is_parameter_set)
        {
            filterParameterListNames(tmp_param_values);
            setFeatureValuesFromParameterList(tmp_param_values, i);
        }
    }

    return true;
}

//==================================================================================================
bool CameraDriver::initializeServices()
{
    //--- initialize service to calculate white balance
    p_white_balance_srv_ =
      this->create_service<camera_aravis2_msgs::srv::CalculateWhiteBalance>(
        "~/calculate_white_balance_once",
        std::bind(&CameraDriver::onCalculateWhiteBalanceOnceTriggered, this,
                  std::placeholders::_1, std::placeholders::_2));
    return true;
}

#ifdef WITH_MATCHED_EVENTS
//==================================================================================================
void CameraDriver::handleMessageSubscriptionChange(rclcpp::MatchedInfo& iEventInfo)
{
    GuardedGError err;

#ifdef WITH_NITROS
    //--- Under NITROS the camera streams continuously (see initialization), independently of
    //--- image_raw subscribers. Ignore image_raw subscription changes so they cannot stop it.
    if (is_nitros_enable_)
        return;
#endif

    //--- evaluate whether to start or stop acquisition only if device is available and if the
    //--- node is initialized.
    if (p_device_ && this->is_initialized_)
    {
        //--- if the new subscriber count of the matched event is greater than 0 and if there were
        //--- no subscriber so far, start acquisition
        if (iEventInfo.current_count > 0 && current_num_subscribers_ == 0)
        {
            RCLCPP_INFO(logger_, "|-> Acquisition start.");

            arv_device_execute_command(p_device_, "AcquisitionStart", err.ref());
            CHECK_GERROR_MSG(err, logger_, "In executing 'AcquisitionStart'.");
        }
        //--- if the new subscriber count of the matched event is equal to 0 and if there were
        //--- subscribers until now, stop acquisition
        else if (iEventInfo.current_count == 0 && current_num_subscribers_ > 0)
        {
            RCLCPP_INFO(logger_, "->| Acquisition stop.");

            arv_device_execute_command(p_device_, "AcquisitionStop", err.ref());
            CHECK_GERROR_MSG(err, logger_, "In executing 'AcquisitionStop'.");
        }
    }
    else
    {
        RCLCPP_WARN(logger_, "Subscription change detected but no action taken. "
                             "Reason: p_device_ is NULL or node is not initialized.");
        return;
    }

    //--- get the maximum number of subscribers over all streams and assign to the member variable
    current_num_subscribers_ = 0;
    for (uint i = 0; i < streams_.size(); ++i)
    {
        current_num_subscribers_ =
          std::max(static_cast<int>(streams_[i].camera_pub.getNumSubscribers()),
                   current_num_subscribers_);
    }
}
#endif

//==================================================================================================
void CameraDriver::setupDynamicParameters()
{
    GuardedGError err;

    //--- get file url
    auto dyn_param_yaml_url_ = get_parameter("dynamic_parameters_yaml_url").as_string();

    //--- read diagnostic features from yaml file and initialize publishing thread
    if (!dyn_param_yaml_url_.empty())
    {
        YAML::Node dyn_params;

        try
        {
            dyn_params = YAML::LoadFile(dyn_param_yaml_url_);
        }
        catch (const YAML::BadFile& e)
        {
            config_warn_msgs_.push_back("YAML file cannot be loaded: " + std::string(e.what()));
            config_warn_msgs_.push_back("Dynamic parameters will not be available.");
            return;
        }
        catch (const YAML::ParserException& e)
        {
            config_warn_msgs_.push_back("YAML file is malformed: " + std::string(e.what()));
            config_warn_msgs_.push_back("Dynamic parameters will not be available.");
            return;
        }

        //--- if parameters are available in list, declare parameter accordingly.
        if (dyn_params.size() > 0)
        {
            int feature_idx = 1;

            //--- loop through feature list and get specified information
            for (auto feature_dict : dyn_params)
            {
                std::string feature_name = feature_dict["FeatureName"].IsDefined()
                                             ? feature_dict["FeatureName"].as<std::string>()
                                             : "";
                std::string feature_type = feature_dict["Type"].IsDefined()
                                             ? feature_dict["Type"].as<std::string>()
                                             : "";

                if (feature_name.empty() || feature_type.empty())
                {
                    config_warn_msgs_.push_back(
                      "Dynamic parameter at index " +
                      std::to_string(feature_idx) +
                      " does not have a field 'FeatureName' or 'Type'. "
                      "Parameter will be skipped.");
                }
                else
                {
                    if (!arv_device_is_feature_available(p_device_, feature_name.c_str(),
                                                         err.ref()))
                    {
                        config_warn_msgs_.push_back(
                          "Dynamic parameter with 'FeatureName' '" + feature_name +
                          " cannot be declared as feature is not available on "
                          "device.");
                    }
                    else
                    {
                        //--- if feature is available on device, declare it a parameter that can
                        //--- dynamically be changed

                        //--- convert type string to lower case
                        std::transform(feature_type.begin(), feature_type.end(),
                                       feature_type.begin(), [](unsigned char c)
                                       { return std::tolower(c); });

                        //--- floating point type
                        if (feature_type == "float" || feature_type == "double")
                        {
                            //--- set description
                            auto param_desc        = rcl_interfaces::msg::ParameterDescriptor{};
                            param_desc.description = feature_dict["Description"].as<std::string>();

                            //--- get bounds from device and from yaml file,
                            //--- and choose the intersection of both
                            rcl_interfaces::msg::FloatingPointRange fpRange;
                            fpRange.from_value = DBL_MIN;
                            fpRange.to_value   = DBL_MAX;
                            arv_device_get_float_feature_bounds(p_device_, feature_name.c_str(),
                                                                &fpRange.from_value,
                                                                &fpRange.to_value,
                                                                err.ref());

                            if (feature_dict["Min"].IsDefined())
                                fpRange.from_value = std::max(fpRange.from_value,
                                                              feature_dict["Min"].as<double>());
                            if (feature_dict["Max"].IsDefined())
                                fpRange.to_value = std::min(fpRange.to_value,
                                                            feature_dict["Max"].as<double>());

                            fpRange.step = 0;

                            if (fpRange.from_value != DBL_MIN && fpRange.to_value != DBL_MAX)
                                param_desc.floating_point_range = {fpRange};

                            //--- get current value as default and restrict it to 3 chars after
                            //--- decimal point
                            float defVal = 0;
                            getFeatureValue<float>(feature_name, defVal);
                            int defVal_int = static_cast<int>(defVal * 1000.f);
                            defVal         = static_cast<float>(defVal_int) / 1000;

                            //--- declare parameter
                            declare_parameter<float>(feature_name, defVal, param_desc);
                        }
                        //--- integer type
                        else if (feature_type == "int")
                        {
                            //--- set description
                            auto param_desc        = rcl_interfaces::msg::ParameterDescriptor{};
                            param_desc.description = feature_dict["Description"].as<std::string>();

                            //--- get bounds from device and from yaml file,
                            //--- and choose the intersection of both
                            rcl_interfaces::msg::IntegerRange intRange;
                            intRange.from_value = INT_MIN;
                            intRange.to_value   = INT_MAX;
                            arv_device_get_integer_feature_bounds(p_device_, feature_name.c_str(),
                                                                  &intRange.from_value,
                                                                  &intRange.to_value,
                                                                  err.ref());

                            if (feature_dict["Min"].IsDefined())
                                intRange.from_value = std::max(
                                  static_cast<int>(intRange.from_value),
                                  feature_dict["Min"].as<int>());
                            if (feature_dict["Max"].IsDefined())
                                intRange.to_value = std::min(
                                  static_cast<int>(intRange.to_value),
                                  feature_dict["Max"].as<int>());

                            intRange.step = 0;

                            if (intRange.from_value != INT_MIN && intRange.to_value != INT_MAX)
                                param_desc.integer_range = {intRange};

                            //--- get current value as default
                            int defVal = 0;
                            getFeatureValue<int>(feature_name, defVal);

                            //--- declare parameter
                            declare_parameter<int>(feature_name, defVal, param_desc);
                        }
                        //--- bool type
                        else if (feature_type == "bool")
                        {
                            //--- set description
                            auto param_desc        = rcl_interfaces::msg::ParameterDescriptor{};
                            param_desc.description = feature_dict["Description"].as<std::string>();

                            //--- get current value as default
                            bool defVal = false;
                            getFeatureValue<bool>(feature_name, defVal);

                            //--- declare parameter
                            declare_parameter<bool>(feature_name, defVal, param_desc);
                        }
                        //--- string or other type
                        else
                        {
                            //--- set description
                            auto param_desc        = rcl_interfaces::msg::ParameterDescriptor{};
                            param_desc.description = feature_dict["Description"].as<std::string>();

                            //--- get current value as default
                            std::string defVal = "";
                            getFeatureValue<std::string>(feature_name, defVal);

                            //--- declare parameter
                            declare_parameter<std::string>(feature_name, defVal, param_desc);
                        }

                        dynamic_parameters_names_.push_back(feature_name);
                    }

                    CHECK_GERROR_MSG(err, logger_,
                                     "In setting dynamic parameter '" + feature_name + "'.");
                }

                feature_idx++;
            }
        }
        else
        {
            config_warn_msgs_.push_back(
              "YAML file for dynamic parameters with no features specified.");
            config_warn_msgs_.push_back("Dynamic parameters will not be available.");
            return;
        }
    }
}

//==================================================================================================
rcl_interfaces::msg::SetParametersResult CameraDriver::handleDynamicParameterChange(
  const std::vector<rclcpp::Parameter>& iParameters)
{
    RCLCPP_DEBUG(logger_, "%s", __PRETTY_FUNCTION__);

    // Return value that holds information on success.
    rcl_interfaces::msg::SetParametersResult retVal;
    retVal.successful = true;

    //-- loop through all parameters and set information accordingly
    for (rclcpp::Parameter param : iParameters)
    {
        // parameter name (i.e. feature name)
        std::string param_name = param.get_name();

        //--- verbose
        if (param_name == "verbose")
        {
            is_verbose_enable_ = param.as_bool();
        }
        //--- dynamic camera parameters, check if parameter name is in list of specified dynamic
        //--- parameters
        else if (std::find(dynamic_parameters_names_.begin(), dynamic_parameters_names_.end(),
                           param_name) != dynamic_parameters_names_.end())
        {
            switch (param.get_type())
            {
            case rclcpp::PARAMETER_STRING:
                retVal.successful &=
                  setFeatureValue<std::string>(param_name, param.get_value<std::string>());
                break;

            case rclcpp::PARAMETER_BOOL:
                retVal.successful &=
                  setFeatureValue<bool>(param_name, param.get_value<bool>());
                break;

            case rclcpp::PARAMETER_INTEGER:
                retVal.successful &=
                  setFeatureValue<int>(param_name, param.get_value<int>());
                break;

            case rclcpp::PARAMETER_DOUBLE:
                retVal.successful &=
                  setFeatureValue<double>(param_name, param.get_value<double>());
                break;

            default:
                RCLCPP_WARN(logger_, "Dynamic parameter is of invalid type '%s'",
                            param_name.c_str());
                retVal.successful &= false;
                break;
            }
        }
    }

    return retVal;
}

//==================================================================================================
void CameraDriver::setupTriggerStamping()
{
    if (!is_trigger_stamp_enable_)
        return;

    //--- a free-running camera would get wrong, exact-looking stamps (TriggerMode of the
    //--- currently selected TriggerSelector, as left by the camera configuration)
    std::string trigger_mode;
    if (!getFeatureValue<std::string>("TriggerMode", trigger_mode) || trigger_mode != "On")
    {
        config_warn_msgs_.push_back(
          "trigger_stamp_enable requires TriggerMode 'On' (camera reports '" +
          (trigger_mode.empty() ? std::string("unreadable") : trigger_mode) +
          "'): a free-running camera is not on the pulse grid. Trigger stamping disabled.");
        is_trigger_stamp_enable_ = false;
        return;
    }

#ifdef WITH_TRIGGER_STAMP
    p_trigger_sub_ = this->create_subscription<camera_trigger_msgs::msg::CameraTrigger>(
      trigger_topic_, rclcpp::QoS(rclcpp::KeepLast(100)).reliable(),
      [this](const camera_trigger_msgs::msg::CameraTrigger& msg)
      { onTriggerPulse(msg); });
    RCLCPP_INFO(logger_, "Trigger stamping enabled on '%s' (period %.1f ms, pairing latency "
                         "%.2f ms +- %.1f ms, locked tolerance %.1f ms, holdover %.1f s, stale "
                         "after %.2f s).",
                trigger_topic_.c_str(), static_cast<double>(trigger_config_.period_ns) * 1e-6,
                static_cast<double>(trigger_config_.latency_ns) * 1e-6,
                static_cast<double>(trigger_config_.pair_tolerance_ns) * 1e-6,
                static_cast<double>(trigger_config_.tolerance_ns) * 1e-6,
                static_cast<double>(trigger_config_.holdover_ns) * 1e-9,
                static_cast<double>(trigger_config_.stale_ns) * 1e-9);
#endif
}

//==================================================================================================
void CameraDriver::setupStampDiagnostics()
{
    if (!is_device_clock_stamp_enable_)
        return;

    stamp_diag_start_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::system_clock::now().time_since_epoch())
                             .count();
    p_stamp_diag_pub_ =
      this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    p_stamp_diag_timer_ = this->create_wall_timer(std::chrono::seconds(1),
                                                  [this]()
                                                  { publishStampDiagnostics(); });
}

//==================================================================================================
void CameraDriver::publishStampDiagnostics()
{
    // System clock, the same clock as the aravis arrival timestamps.
    const int64_t NOW_NS = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::system_clock::now().time_since_epoch())
                             .count();

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = this->now();

    for (Stream& stream : streams_)
    {
        StampDiagnosticsInput input;
        input.trigger_stamp_enable = is_trigger_stamp_enable_;
        input.trigger_period_ns    = trigger_period_ns_;
        input.invalid_pulses_total = trigger_pulses_.invalidCount();
        input.since_start_ns       = NOW_NS - stamp_diag_start_ns_;
        {
            std::lock_guard<std::mutex> lock(stamp_diag_mutex_);
            input.clock   = stream.diag_clock_stats;
            input.trigger = stream.diag_trigger_stats;
            input.since_last_frame_ns =
              stream.diag_last_frame_ns == 0 ? -1 : NOW_NS - stream.diag_last_frame_ns;
            stream.diag_clock_stats.clear();
            stream.diag_trigger_stats.clear();
        }

        const StampDiagnosis DIAG = diagnoseStamps(input);

        diagnostic_msgs::msg::DiagnosticStatus status;
        status.level       = static_cast<uint8_t>(DIAG.level);
        status.name        = stream.sensor.frame_id + ": timestamps";
        status.hardware_id = guid_;
        status.message     = DIAG.message;
        for (const auto& PAIR : DIAG.values)
        {
            diagnostic_msgs::msg::KeyValue kv;
            kv.key   = PAIR.first;
            kv.value = PAIR.second;
            status.values.push_back(kv);
        }
        array.status.push_back(status);
    }

    p_stamp_diag_pub_->publish(array);
}

//==================================================================================================
void CameraDriver::setupCameraDiagnosticPublisher()
{
    //--- get diagnostic settings
    auto diagnostic_yaml_url_     = get_parameter("diagnostic_yaml_url").as_string();
    auto diagnostic_publish_rate_ = get_parameter("diagnostic_publishing_rate").as_double();

    //--- read diagnostic features from yaml file and initialize publishing thread
    if (!diagnostic_yaml_url_.empty() && diagnostic_publish_rate_ > 0.0)
    {
        try
        {
            diagnostic_features_ = YAML::LoadFile(diagnostic_yaml_url_);
        }
        catch (const YAML::BadFile& e)
        {
            config_warn_msgs_.push_back("YAML file cannot be loaded: " + std::string(e.what()));
            config_warn_msgs_.push_back("Camera diagnostics will not be published.");
            return;
        }
        catch (const YAML::ParserException& e)
        {
            config_warn_msgs_.push_back("YAML file is malformed: " + std::string(e.what()));
            config_warn_msgs_.push_back("Camera diagnostics will not be published.");
            return;
        }

        //--- if diagnostic features are available, create publisher and initialize thread
        if (diagnostic_features_.size() > 0)
        {
            p_diagnostic_pub_ =
              this->create_publisher<camera_aravis2_msgs::msg::CameraDiagnostics>(
                "~/diagnostics", 1);

            is_diagnostics_published_ = true;
            diagnostic_thread_ =
              std::thread(&CameraDriver::publishCameraDiagnosticsLoop, this,
                          diagnostic_publish_rate_);
        }
        else
        {
            config_warn_msgs_.push_back("No diagnostic features specified.");
            config_warn_msgs_.push_back("Camera diagnostics will not be published.");
            return;
        }
    }
    else if (!diagnostic_yaml_url_.empty() && diagnostic_publish_rate_ <= 0.0)
    {
        config_warn_msgs_.push_back("Diagnostic_publish_rate is <= 0.0");
        config_warn_msgs_.push_back("Camera diagnostics will not be published.");
        return;
    }
}

//==================================================================================================
void CameraDriver::publishCameraDiagnosticsLoop(double rate) const
{
    camera_aravis2_msgs::msg::CameraDiagnostics cam_diagnostic_msg;
    cam_diagnostic_msg.header.frame_id = this->get_name();

    // function to get feature value at given name and of given type as string
    auto getFeatureValueAsStrFn = [&](const std::string& name, const std::string& type)
      -> std::string
    {
        std::string value_str = "";

        if (type == "float")
        {
            float float_val;
            getFeatureValue<float>(name, float_val);
            value_str = std::to_string(float_val);
        }
        else if (type == "int")
        {
            int int_val;
            getFeatureValue<int>(name, int_val);
            value_str = std::to_string(int_val);
        }
        else if (type == "bool")
        {
            bool bool_val;
            getFeatureValue<bool>(name, bool_val);
            value_str = (bool_val) ? "true" : "false";
        }
        else
        {
            getFeatureValue<std::string>(name, value_str);
        }

        return value_str;
    };

    // function to set feature value at given name and of given type from string
    auto setFeatureValueFromStrFn = [&](const std::string& name, const std::string& type,
                                        const std::string& value_str)
    {
        if (type == "float")
            setFeatureValue<float>(name, std::stod(value_str));
        else if (type == "int")
            setFeatureValue<int>(name, std::stoi(value_str));
        else if (type == "bool")
            setFeatureValue<bool>(name,
                                  (value_str == "true" ||
                                   value_str == "True" ||
                                   value_str == "TRUE"));
        else
            setFeatureValue<std::string>(name, value_str);
    };

    // function to check if feature is available
    auto isFeatureAvailableFn = [&](const std::string& name) -> bool
    {
        bool is_successful = true;
        GuardedGError err;
        bool is_feature_available =
          arv_device_is_feature_available(p_device_, name.c_str(), err.ref());
        CHECK_SUCCESS_GERROR(err, logger_, is_successful)

        return (is_feature_available && is_successful);
    };

    while (rclcpp::ok() && is_diagnostics_published_)
    {
        cam_diagnostic_msg.header.stamp = this->now();

        cam_diagnostic_msg.data.clear();

        int feature_idx = 1;
        for (auto feature_dict : diagnostic_features_)
        {
            std::string feature_name = feature_dict["FeatureName"].IsDefined()
                                         ? feature_dict["FeatureName"].as<std::string>()
                                         : "";
            std::string feature_type = feature_dict["Type"].IsDefined()
                                         ? feature_dict["Type"].as<std::string>()
                                         : "";

            if (feature_name.empty() || feature_type.empty())
            {
                RCLCPP_WARN_ONCE(logger_,
                                 "Diagnostic feature at index %i does not have a field "
                                 "'FeatureName' or 'Type'.",
                                 feature_idx);
                RCLCPP_WARN_ONCE(logger_, "Diagnostic feature will be skipped.");
            }
            else
            {
                // convert type string to lower case
                std::transform(feature_type.begin(), feature_type.end(), feature_type.begin(),
                               [](unsigned char c)
                               { return std::tolower(c); });

                // if feature name is found in implemented_feature list and if enabled
                if (isFeatureAvailableFn(feature_name))
                {
                    diagnostic_msgs::msg::KeyValue kv_pair;

                    // if 'selectors' which correspond to the feature_name are defined
                    if (feature_dict["Selectors"].IsDefined() &&
                        feature_dict["Selectors"].size() > 0)
                    {
                        int selectorIdx = 1;
                        for (auto selector_dict : feature_dict["Selectors"])
                        {
                            std::string selector_feature_name =
                              selector_dict["FeatureName"].IsDefined()
                                ? selector_dict["FeatureName"].as<std::string>()
                                : "";
                            std::string selector_type =
                              selector_dict["Type"].IsDefined()
                                ? selector_dict["Type"].as<std::string>()
                                : "";
                            std::string selector_value =
                              selector_dict["Value"].IsDefined()
                                ? selector_dict["Value"].as<std::string>()
                                : "";

                            if (selector_feature_name.empty() ||
                                selector_type.empty() ||
                                selector_value.empty())
                            {
                                RCLCPP_WARN_ONCE(logger_,
                                                 "Diagnostic feature selector at index %i of "
                                                 "feature at index %i does not have a "
                                                 "field 'FeatureName', 'Type' or 'Value'.",
                                                 selectorIdx, feature_idx);
                                RCLCPP_WARN_ONCE(logger_, "Diagnostic feature will be skipped.");
                            }
                            else
                            {
                                if (isFeatureAvailableFn(selector_feature_name))
                                {
                                    setFeatureValueFromStrFn(selector_feature_name, selector_type,
                                                             selector_value);

                                    kv_pair.key   = feature_name + "-" + selector_value;
                                    kv_pair.value = getFeatureValueAsStrFn(feature_name,
                                                                           feature_type);

                                    cam_diagnostic_msg.data.push_back(
                                      diagnostic_msgs::msg::KeyValue(kv_pair));
                                }
                                else
                                {
                                    RCLCPP_WARN_ONCE(logger_,
                                                     "Diagnostic feature selector with "
                                                     "name '%s' is not implemented.",
                                                     selector_feature_name.c_str());
                                }

                                selectorIdx++;
                            }
                        }
                    }
                    else
                    {
                        kv_pair.key   = feature_name;
                        kv_pair.value = getFeatureValueAsStrFn(feature_name, feature_type);

                        cam_diagnostic_msg.data.push_back(diagnostic_msgs::msg::KeyValue(kv_pair));
                    }
                }
                else
                {
                    RCLCPP_WARN_ONCE(logger_,
                                     "Diagnostic feature with name '%s' is not implemented.",
                                     feature_name.c_str());
                }
            }

            feature_idx++;
        }

        p_diagnostic_pub_->publish(cam_diagnostic_msg);

        rclcpp::sleep_for(std::chrono::nanoseconds(static_cast<int64_t>(std::pow(10, 9) / rate)));
    }
}

//==================================================================================================
void CameraDriver::spawnCameraStreams()
{
    GuardedGError err;

    // Number of opened streams
    int num_opened_streams = 0;

    for (uint i = 0; i < streams_.size(); i++)
    {
        Stream& stream = streams_[i];

        RCLCPP_INFO(logger_, "Spawning camera stream with ID %i (%s)", i,
                    stream.name.c_str());

        const int MAX_RETRIES = 60;
        int tryCount          = 1;
        while (is_spawning_ && tryCount <= MAX_RETRIES)
        {
            //--- select stream channel only if camera is a GigEVision device
            if (arv_camera_is_gv_device(p_camera_))
                arv_camera_gv_select_stream_channel(p_camera_, i, err.ref());

            stream.p_arv_stream = arv_camera_create_stream(p_camera_, nullptr, nullptr, err.ref());
            CHECK_GERROR_MSG(err, logger_, "In creating camera stream.");

            if (stream.p_arv_stream)
            {
                //--- Initialize buffers

                // stream payload size in bytes
                const auto STREAM_PAYLOAD_SIZE = arv_camera_get_payload(p_camera_, err.ref());
                CHECK_GERROR_MSG(err, logger_, "In getting payload size of stream.");

                // TODO: launch parameters for the number of preallocated and maximum buffers
                const size_t N_PREALLOCATED_BUFFERS = 10;

                //--- Upper bound on the pool size. handleNewBufferSignal grows the pool by one
                //--- buffer whenever the stream's input queue has run dry, and the pool never
                //--- shrinks, so an unbounded pool leaks one payload per frame for as long as the
                //--- processing thread lags. The bound trades those frames for a fixed memory
                //--- ceiling (here ~32 payloads per stream).
                const size_t N_MAX_BUFFERS = 32;

                stream.p_buffer_pool.reset(
                  new ImageBufferPool(logger_, stream.p_arv_stream,
                                      static_cast<guint>(STREAM_PAYLOAD_SIZE),
                                      N_PREALLOCATED_BUFFERS, N_MAX_BUFFERS));

                stream.is_buffer_processed = true;
                stream.buffer_processing_thread =
                  std::thread(&CameraDriver::processStreamBuffer, this, i);

                tuneArvStream(reinterpret_cast<ArvStream*>(stream.p_arv_stream));

                num_opened_streams++;
                break;
            }
            else
            {
                RCLCPP_WARN(logger_, "%s: Could not create image stream with ID %i (%s). "
                                     "Retrying (%i/%i) ...",
                            guid_.c_str(), i, stream.name.c_str(),
                            tryCount, MAX_RETRIES);
                rclcpp::sleep_for(std::chrono::seconds(1));
                tryCount++;
            }
        }

        //--- check if stream could be established
        if (!stream.p_arv_stream)
            RCLCPP_ERROR(logger_, "%s: Could not create image stream with ID %i (%s).",
                         guid_.c_str(), i, stream.name.c_str());
    }
    is_spawning_ = false;

    //--- if no streams are opened, shut down
    if (num_opened_streams == 0)
    {
        RCLCPP_FATAL(logger_, "Failed to open streams for camera %s.",
                     guid_.c_str());
        return;
    }

    //--- Connect signals with callbacks and activate emission of signals
    for (uint i = 0; i < streams_.size(); ++i)
    {
        const Stream& STREAM = streams_[i];

        if (!STREAM.p_arv_stream)
            continue;

        new_buffer_cb_data_ptrs.push_back(
          std::make_shared<std::pair<CameraDriver*, uint>>(
            std::make_pair(this, i)));

        g_signal_connect(STREAM.p_arv_stream, "new-buffer",
                         (GCallback)CameraDriver::handleNewBufferSignal,
                         new_buffer_cb_data_ptrs.back().get());

        arv_stream_set_emit_signals(STREAM.p_arv_stream, TRUE);
    }

    //--- print final output message
    std::string camera_guid_str = CameraAravisNodeBase::constructCameraGuidStr(p_camera_);
    RCLCPP_INFO(logger_, "Done initializing.");
    RCLCPP_INFO(logger_, "  Camera:        %s", camera_guid_str.c_str());
    if (arv_camera_is_gv_device(p_camera_) && CameraAravisNodeBase::isIpAddress(guid_))
        RCLCPP_INFO(logger_, "  IP:            %s", guid_.c_str());
    RCLCPP_INFO(logger_, "  Num. Streams:  (%i / %i)",
                num_opened_streams, static_cast<int>(streams_.size()));

#ifndef WITH_MATCHED_EVENTS
    //--- If matched events are not available, the number of subscribers are not dynamically
    //--- changed. Thus, set number of subscribers to 1 in order for the acquisition to be started
    //--- below.
    current_num_subscribers_ = 1;
#endif

#ifdef WITH_NITROS
    //--- Under NITROS the image_raw image is not published, so acquisition cannot be gated on its
    //--- subscribers. Force the camera to stream so NITROS consumers always receive frames.
    if (is_nitros_enable_)
        current_num_subscribers_ = 1;
#endif

    //--- When there are already subscribers to the image topic, start acquisition.
    if (current_num_subscribers_ > 0)
    {
        RCLCPP_INFO(logger_, "|-> Acquisition start at initialization.");

        arv_device_execute_command(p_device_, "AcquisitionStart", err.ref());
        CHECK_GERROR_MSG(err, logger_, "In executing 'AcquisitionStart'.");
    }

    this->is_initialized_ = true;
}

//==================================================================================================
void CameraDriver::markProcessingStep(Stream& stream, const char* step)
{
    stream.processing_step.store(step, std::memory_order_relaxed);
    stream.processing_step_since_ns.store(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch())
        .count(),
      std::memory_order_relaxed);
}

//==================================================================================================
std::pair<const char*, int64_t> CameraDriver::getProcessingStepAge(const Stream& stream)
{
    const char* step     = stream.processing_step.load(std::memory_order_relaxed);
    const int64_t since  = stream.processing_step_since_ns.load(std::memory_order_relaxed);
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::steady_clock::now().time_since_epoch())
                             .count();

    return {(step == nullptr) ? "unknown" : step,
            (since == 0) ? 0 : (now_ns - since) / 1000000};
}

//==================================================================================================
void CameraDriver::processStreamBuffer(const uint stream_id)
{
    using namespace std::chrono_literals;

    Stream& stream = streams_[stream_id];

    RCLCPP_INFO(logger_, "Started processing thread for stream %i (%s)", stream_id,
                stream.name.c_str());

    while (stream.is_buffer_processed)
    {
        //--- pop buffer pointer from queue, blocking if no item is available
        markProcessingStep(stream, "waiting for frame");
        std::pair<ArvBuffer*, sensor_msgs::msg::Image::SharedPtr> buffer_img_pair;
        stream.buffer_queue.pop(buffer_img_pair);
        markProcessingStep(stream, "image metadata");

        //--- take ownership of pointers
        ArvBuffer* p_arv_buffer                      = std::get<0>(buffer_img_pair);
        sensor_msgs::msg::Image::SharedPtr p_img_msg = std::get<1>(buffer_img_pair);
        if (!p_arv_buffer || !p_img_msg)
            continue;

        //--- check that image roi corresponds to actual image in buffer
        if (adjustImageRoi(stream.image_roi, p_arv_buffer))
        {
            RCLCPP_WARN(logger_,
                        "Image region specified for stream %i (%s) doesn't match received. "
                        "Setting region to: x=%i y=%i width= %i height=%i.",
                        stream_id, stream.name.c_str(),
                        stream.image_roi.x, stream.image_roi.x,
                        stream.image_roi.width, stream.image_roi.height);
        }

        //--- set meta data of image message
        fillImageMsgMetadata(p_img_msg, p_arv_buffer, stream);

        //--- convert to ros format
        if (stream.cvt_pixel_format)
        {
            markProcessingStep(stream, "pixel format conversion");
            sensor_msgs::msg::Image::SharedPtr p_cvt_img_msg =
              stream.p_buffer_pool->getRecyclableImg();
            stream.cvt_pixel_format(p_img_msg, p_cvt_img_msg);
            p_img_msg = p_cvt_img_msg;
        }

        //--- apply image masks (blocks out regions before YOLO detection)
        markProcessingStep(stream, "image masking");
        applyImageMasks(p_img_msg, stream);

        //--- fill camera_info message
        markProcessingStep(stream, "camera_info assembly");
        fillCameraInfoMsg(stream, p_img_msg);

        //--- publish
#ifdef WITH_NITROS
        if (stream.p_nitros_pub)
        {
            //--- NITROS enabled: skip the CPU image_raw publication entirely (the GPU NITROS image
            //--- replaces it) and emit only camera_info on the conventional topic so downstream
            //--- Isaac ROS nodes can synchronize against it.
            if (stream.p_cam_info_pub)
            {
                markProcessingStep(stream, "camera_info publish");
                stream.p_cam_info_pub->publish(*stream.p_cam_info_msg);
            }
            publishNitrosImage(stream, p_img_msg);
        }
        else
#endif
        {
            markProcessingStep(stream, "image_raw publish");
            stream.camera_pub.publish(p_img_msg, stream.p_cam_info_msg);
        }

        //--- do post frame processing
        markProcessingStep(stream, "post frame processing");
        postFrameProcessingCallback(stream_id);

        //--- release the frame (returns the aravis buffer to the stream's input queue)
        markProcessingStep(stream, "frame release");
    }

    RCLCPP_INFO(logger_, "Finished processing thread for stream %i (%s)", stream_id,
                stream.name.c_str());
}

//==================================================================================================
bool CameraDriver::adjustImageRoi(ImageRoi& img_roi, ArvBuffer* p_buffer) const
{
    gint x, y, width, height;

    arv_buffer_get_image_region(p_buffer, &x, &y, &width, &height);

    if (x == img_roi.x && y == img_roi.y && width == img_roi.width && height == img_roi.height)
        return false;

    img_roi.x      = x;
    img_roi.y      = y;
    img_roi.width  = width;
    img_roi.height = height;

    return true;
}

//==================================================================================================
void CameraDriver::fillImageMsgMetadata(sensor_msgs::msg::Image::SharedPtr& p_img_msg,
                                        ArvBuffer* p_buffer,
                                        Stream& stream)
{
    const Sensor& sensor    = stream.sensor;
    const ImageRoi& img_roi = stream.image_roi;

    std::shared_ptr<GvTransportLayerControl> p_gv_tl_control =
      std::dynamic_pointer_cast<GvTransportLayerControl>(p_tl_control_);

    //--- fill header data

    //--- set ptp timestamp if available
    bool isBufferTimestampSet = false;
    if (arv_camera_is_gv_device(p_camera_))
    {
        if (p_gv_tl_control)
        {
            if (p_gv_tl_control->is_ptp_enable)
            {
                p_img_msg->header.stamp = rclcpp::Time(arv_buffer_get_timestamp(p_buffer));
                isBufferTimestampSet    = true;
            }
        }
        else
        {
            RCLCPP_WARN(logger_, "%s: Something went wrong when trying to cast pointer of type "
                                 "GenTransportLayerControl to GevTransportLayerControl. "
                                 "Using system timestamp.",
                        __PRETTY_FUNCTION__);
        }
    }

    if (!isBufferTimestampSet)
    {
        if (is_device_clock_stamp_enable_)
            p_img_msg->header.stamp = rclcpp::Time(computeDeviceClockStamp(p_buffer, stream));
        else
            p_img_msg->header.stamp = rclcpp::Time(arv_buffer_get_system_timestamp(p_buffer));
    }
    p_img_msg->header.frame_id = sensor.frame_id;

    //--- fill image meta data
    p_img_msg->width    = img_roi.width;
    p_img_msg->height   = img_roi.height;
    p_img_msg->encoding = sensor.pixel_format;
    p_img_msg->step     = (img_roi.width * sensor.n_bits_pixel) / 8;
}

//==================================================================================================
int64_t CameraDriver::computeDeviceClockStamp(ArvBuffer* p_buffer, Stream& stream)
{
    const int64_t ARRIVAL_NS = static_cast<int64_t>(arv_buffer_get_system_timestamp(p_buffer));
    const int64_t DEVICE_NS  = static_cast<int64_t>(arv_buffer_get_timestamp(p_buffer));
    const char* NAME         = stream.sensor.frame_id.c_str();

    RCLCPP_DEBUG(logger_, "(%s) device_ns=%ld arrival_ns=%ld", NAME, DEVICE_NS, ARRIVAL_NS);

    //--- without a device timestamp there is nothing to map
    if (DEVICE_NS <= 0)
    {
        RCLCPP_WARN_ONCE(logger_, "(%s) Frame carries no device timestamp. Using arrival time.",
                         NAME);
        std::lock_guard<std::mutex> lock(stamp_diag_mutex_);
        stream.diag_last_frame_ns = ARRIVAL_NS;
        return ARRIVAL_NS;
    }

    const DeviceClockMapper::Result RESULT = stream.clock_mapper.map(DEVICE_NS, ARRIVAL_NS);
    stream.clock_stats.add(RESULT, ARRIVAL_NS);

    if (RESULT.was_reset)
    {
        RCLCPP_WARN(logger_, "(%s) Device clock jumped against host clock (camera restart or host "
                             "clock step). Re-estimating offset.",
                    NAME);
    }
    if (RESULT.clamped)
    {
        RCLCPP_WARN_THROTTLE(logger_, *get_clock(), 1000,
                             "(%s) Device clock stamp was later than arrival time. Clamped.",
                             NAME);
    }
    if (RESULT.converged != stream.is_clock_converged)
    {
        stream.is_clock_converged = RESULT.converged;
        RCLCPP_INFO(logger_, "(%s) Device clock offset %s (offset %.6f s).", NAME,
                    RESULT.converged ? "converged, stamping from device clock"
                                     : "not converged, stamping with arrival time",
                    static_cast<double>(RESULT.offset_ns) * 1e-9);
    }

    //--- trigger pulse stamping
    int64_t stamp_ns = RESULT.stamp_ns;
    TriggerStampResult trig_result;
    if (is_trigger_stamp_enable_)
    {
        const TriggerStampResult TRIG =
          stream.trigger_stamper.stamp(RESULT, DEVICE_NS, ARRIVAL_NS, trigger_pulses_);
        stream.trigger_stats.add(TRIG);
        stamp_ns    = TRIG.stamp_ns;
        trig_result = TRIG;

        const TriggerStampConfig& TRIG_CFG = stream.trigger_stamper.config();
        if (TRIG.lost_lock)
        {
            RCLCPP_WARN(logger_, "(%s) Lost trigger lock (camera reset, no match for %.1f s or "
                                 "%d misses in a row). Pairing with pulses again.",
                        NAME, static_cast<double>(TRIG_CFG.holdover_ns) * 1e-9,
                        TRIG_CFG.relock_misses);
        }
        if (TRIG.locked != stream.is_trigger_locked)
        {
            stream.is_trigger_locked = TRIG.locked;
            if (TRIG.locked)
                RCLCPP_INFO(logger_, "(%s) Locked onto trigger pulses (pairing residual %.2f ms).",
                            NAME, static_cast<double>(TRIG.residual_ns) * 1e-6);
        }
        if (TRIG.kind == TriggerStampKind::kRoundedNoTrigger)
        {
            RCLCPP_WARN_THROTTLE(logger_, *get_clock(), 1000,
                                 "(%s) No valid trigger pulses on %s for %.2f s (invalid: %lu). "
                                 "Rounding stamps to the %.1f ms grid.",
                                 NAME, trigger_topic_.c_str(),
                                 static_cast<double>(TRIG_CFG.stale_ns) * 1e-9,
                                 static_cast<uint64_t>(trigger_pulses_.invalidCount()),
                                 static_cast<double>(TRIG_CFG.period_ns) * 1e-6);
        }
        if (TRIG.large_round_error)
        {
            RCLCPP_WARN_THROTTLE(logger_, *get_clock(), 1000,
                                 "(%s) Rounding error %.2f ms > %.1f ms.", NAME,
                                 static_cast<double>(TRIG.residual_ns) * 1e-6,
                                 static_cast<double>(TRIG_CFG.round_warn_ns) * 1e-6);
        }
        if (TRIG.kind == TriggerStampKind::kUnmatched)
        {
            RCLCPP_WARN_THROTTLE(logger_, *get_clock(), 1000,
                                 "(%s) Frame has no reported trigger pulse within %.1f ms. "
                                 "Keeping device clock stamp.",
                                 NAME,
                                 static_cast<double>(TRIG.locked ? TRIG_CFG.tolerance_ns
                                                                 : TRIG_CFG.pair_tolerance_ns) *
                                   1e-6);
        }
        if (TRIG.frames_dropped > 0)
        {
            RCLCPP_WARN_THROTTLE(logger_, *get_clock(), 1000,
                                 "(%s) %ld frame(s) dropped (device clock gap).", NAME,
                                 TRIG.frames_dropped);
        }
    }

    //--- statistics for the /diagnostics status (read and cleared by publishStampDiagnostics)
    {
        std::lock_guard<std::mutex> lock(stamp_diag_mutex_);
        stream.diag_clock_stats.add(RESULT, ARRIVAL_NS);
        if (is_trigger_stamp_enable_)
            stream.diag_trigger_stats.add(trig_result);
        stream.diag_last_frame_ns = ARRIVAL_NS;
    }

    //--- periodic per-stream report (the first frame only starts the reporting period)
    if (stream.clock_last_report_ns == 0)
    {
        stream.clock_last_report_ns        = ARRIVAL_NS;
        stream.clock_last_report_offset_ns = RESULT.offset_ns;
    }
    if (ARRIVAL_NS - stream.clock_last_report_ns >= DEVICE_CLOCK_REPORT_PERIOD_NS)
    {
        const DeviceClockStats& STATS  = stream.clock_stats;
        const int64_t OFFSET_CHANGE_NS = STATS.offset_ns - stream.clock_last_report_offset_ns;
        RCLCPP_INFO(logger_,
                    "(%s) device clock: converged=%d offset=%.6f s (change %+.3f ms) "
                    "arrival-stamp min/mean/max=%.2f/%.2f/%.2f ms clamped=%ld resets=%ld "
                    "frames=%ld",
                    NAME, STATS.converged ? 1 : 0, static_cast<double>(STATS.offset_ns) * 1e-9,
                    static_cast<double>(OFFSET_CHANGE_NS) * 1e-6,
                    static_cast<double>(STATS.min_arrival_minus_stamp_ns) * 1e-6,
                    static_cast<double>(STATS.sum_arrival_minus_stamp_ns) * 1e-6 /
                      static_cast<double>(STATS.n_frames),
                    static_cast<double>(STATS.max_arrival_minus_stamp_ns) * 1e-6,
                    STATS.n_clamped, STATS.n_resets, STATS.n_frames);
        if (is_trigger_stamp_enable_)
        {
            const TriggerStampStats& TSTATS = stream.trigger_stats;
            RCLCPP_INFO(logger_,
                        "(%s) trigger: locked=%d matched=%ld pairing=%ld rounded=%ld "
                        "unmatched=%ld not_yet=%ld no_clock=%ld lost_lock=%ld large_round=%ld "
                        "dropped=%ld residual min/max=%.2f/%.2f ms",
                        NAME, TSTATS.locked ? 1 : 0, TSTATS.n_matched, TSTATS.n_pairing,
                        TSTATS.n_rounded, TSTATS.n_unmatched, TSTATS.n_not_yet,
                        TSTATS.n_no_clock, TSTATS.n_lost_lock, TSTATS.n_large_round,
                        TSTATS.n_dropped, static_cast<double>(TSTATS.min_residual_ns) * 1e-6,
                        static_cast<double>(TSTATS.max_residual_ns) * 1e-6);
            stream.trigger_stats.clear();
        }
        stream.clock_last_report_offset_ns = STATS.offset_ns;
        stream.clock_last_report_ns        = ARRIVAL_NS;
        stream.clock_stats.clear();
    }

    return stamp_ns;
}

#ifdef WITH_TRIGGER_STAMP
//==================================================================================================
void CameraDriver::onTriggerPulse(const camera_trigger_msgs::msg::CameraTrigger& msg)
{
    // System clock, the same clock as the aravis arrival timestamps used for staleness.
    const int64_t NOW_NS = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::system_clock::now().time_since_epoch())
                             .count();
    trigger_pulses_.add(rclcpp::Time(msg.header.stamp).nanoseconds(), msg.seq, msg.time_valid,
                        NOW_NS);
}
#endif

//==================================================================================================
void CameraDriver::fillCameraInfoMsg(Stream& stream,
                                     const sensor_msgs::msg::Image::SharedPtr& p_img_msg) const
{
    //--- reset pointer to camera_info message, if not already set
    if (!stream.p_cam_info_msg)
    {
        stream.p_cam_info_msg.reset(new sensor_msgs::msg::CameraInfo());

        //--- fill camera data only once
        (*stream.p_cam_info_msg) = stream.p_camera_info_manager->getCameraInfo();
    }

    //--- fill header data each time an image gets published
    stream.p_cam_info_msg->header = p_img_msg->header;

    //--- check if image size given in camera info corresponds to actual image size.
    if (stream.p_camera_info_manager->isCalibrated() &&
        (stream.p_cam_info_msg->width != p_img_msg->width ||
         stream.p_cam_info_msg->height != p_img_msg->height))
    {
        RCLCPP_WARN_ONCE(
          logger_,
          "The fields image_width and image_height (%ix%i) in the YAML specified by "
          "'camera_info_url' parameter seams to be inconsistent with the actual "
          "image size (%ix%i). Please set them there, because actual image size and specified "
          "image size can be different due to the region of interest (ROI) feature. In the YAML "
          "the image size should be the one on which the camera was calibrated. "
          "See CameraInfo.msg specification!",
          stream.p_cam_info_msg->width, stream.p_cam_info_msg->height,
          p_img_msg->width, p_img_msg->height);
        stream.p_cam_info_msg->width  = p_img_msg->width;
        stream.p_cam_info_msg->height = p_img_msg->height;
    }
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::setupMaskingRegions()
{
    // TODO(debug): mask_regions from the YAML parameter is not taking effect, so it is
    // hardcoded here for testing/debugging. This runs the full parse + match + apply path
    // with a known value, isolating whether the issue is YAML/parameter loading vs. the
    // masking logic. Revert to reading the parameter once the config path is fixed.
    // std::string mask_regions_str = "stream0:0,760,1280,264";
    std::string mask_regions_str = get_parameter("mask_regions").as_string();
    if (mask_regions_str.empty())
        return true;

    RCLCPP_INFO(logger_, "Setting up mask regions: %s", mask_regions_str.c_str());

    //--- Parse mask regions string: "stream_name:x,y,width,height;stream_name:x,y,width,height;..."
    size_t pos = 0;
    while (pos < mask_regions_str.length())
    {
        size_t semicolon_pos = mask_regions_str.find(';', pos);
        if (semicolon_pos == std::string::npos)
            semicolon_pos = mask_regions_str.length();

        std::string region_str = mask_regions_str.substr(pos, semicolon_pos - pos);
        pos                     = semicolon_pos + 1;

        if (region_str.empty())
            continue;

        //--- Parse "stream_name:x,y,width,height"
        size_t colon_pos = region_str.find(':');
        if (colon_pos == std::string::npos)
        {
            RCLCPP_WARN(logger_,
                        "Invalid mask region format: %s (expected 'stream_name:x,y,width,height')",
                        region_str.c_str());
            continue;
        }

        std::string stream_name = region_str.substr(0, colon_pos);
        std::string coords_str  = region_str.substr(colon_pos + 1);

        //--- Parse coordinates "x,y,width,height"
        int x, y, width, height;
        const int parsed = sscanf(coords_str.c_str(), "%d,%d,%d,%d", &x, &y, &width, &height);
        if (parsed != 4)
        {
            RCLCPP_WARN(logger_,
                        "Invalid mask coordinates format: %s (expected 'x,y,width,height')",
                        coords_str.c_str());
            continue;
        }

        if (width <= 0 || height <= 0)
        {
            RCLCPP_WARN(logger_, "Invalid mask region dimensions (width/height must be > 0): %s",
                        coords_str.c_str());
            continue;
        }

        //--- Find matching stream and add mask region
        bool stream_found = false;
        for (uint i = 0; i < streams_.size(); ++i)
        {
            if (streams_[i].name == stream_name)
            {
                MaskRegion mask;
                mask.x      = x;
                mask.y      = y;
                mask.width  = width;
                mask.height = height;
                streams_[i].mask_regions.push_back(mask);
                RCLCPP_INFO(logger_,
                            "Added mask region to stream %i (%s): x=%d, y=%d, width=%d, height=%d",
                            i, stream_name.c_str(), x, y, width, height);
                stream_found = true;
                break;
            }
        }

        if (!stream_found)
            RCLCPP_WARN(logger_, "Mask region specifies unknown stream '%s'; skipping region '%s'.",
                        stream_name.c_str(), region_str.c_str());
    }

    return true;
}

//==================================================================================================
[[nodiscard]] bool CameraDriver::applyImageMasks(sensor_msgs::msg::Image::SharedPtr& p_img_msg,
                                                  const Stream& stream) const
{
    //--- If no masks are defined, nothing to do
    if (stream.mask_regions.empty())
        return true;

    //--- Only support RGB8, BGR8, Mono8, and basic pixel formats
    const std::string& encoding = p_img_msg->encoding;
    int channels                 = 0;

    if (encoding == sensor_msgs::image_encodings::RGB8 ||
        encoding == sensor_msgs::image_encodings::BGR8)
    {
        channels = 3;
    }
    else if (encoding == sensor_msgs::image_encodings::MONO8 ||
             encoding == sensor_msgs::image_encodings::BAYER_RGGB8 ||
             encoding == sensor_msgs::image_encodings::BAYER_BGGR8 ||
             encoding == sensor_msgs::image_encodings::BAYER_GBRG8 ||
             encoding == sensor_msgs::image_encodings::BAYER_GRBG8)
    {
        //--- Mono and Bayer mosaics are 1 byte per pixel. Zeroing the mosaic bytes yields a black
        //--- region after the (GPU) debayer, since all-zero CFA samples debayer to black.
        channels = 1;
    }
    else if (encoding == sensor_msgs::image_encodings::RGBA8 ||
             encoding == sensor_msgs::image_encodings::BGRA8)
    {
        channels = 4;
    }
    else if (encoding == sensor_msgs::image_encodings::RGB16 ||
             encoding == sensor_msgs::image_encodings::BGR16)
    {
        channels = 3;
    }
    else if (encoding == sensor_msgs::image_encodings::MONO16 ||
             encoding == sensor_msgs::image_encodings::BAYER_RGGB16 ||
             encoding == sensor_msgs::image_encodings::BAYER_BGGR16 ||
             encoding == sensor_msgs::image_encodings::BAYER_GBRG16 ||
             encoding == sensor_msgs::image_encodings::BAYER_GRBG16)
    {
        //--- Mono and Bayer mosaics at 16-bit are 2 bytes per pixel, 1 channel.
        channels = 1;
    }
    else
    {
        //--- Unsupported encoding for masking
        RCLCPP_WARN_ONCE(logger_,
                         "Masking is not supported for encoding '%s' in stream '%s'. "
                         "Only RGB8, BGR8, Mono8, RGBA8, BGRA8, Bayer, and 16-bit variants are "
                         "supported.",
                         encoding.c_str(), stream.name.c_str());
        return false;
    }

    //--- Apply each mask region
    uint8_t* data_ptr = p_img_msg->data.data();
    uint32_t width    = p_img_msg->width;
    uint32_t height   = p_img_msg->height;
    uint32_t step     = p_img_msg->step;

    for (const auto& mask : stream.mask_regions)
    {
        //--- Validate mask bounds
        int x_start = std::max(0, mask.x);
        int y_start = std::max(0, mask.y);
        int x_end   = std::min(static_cast<int>(width), mask.x + mask.width);
        int y_end   = std::min(static_cast<int>(height), mask.y + mask.height);

        if (x_start >= x_end || y_start >= y_end)
            continue;

        if (encoding == sensor_msgs::image_encodings::MONO16 ||
            encoding == sensor_msgs::image_encodings::RGB16 ||
            encoding == sensor_msgs::image_encodings::BGR16 ||
            encoding == sensor_msgs::image_encodings::BAYER_RGGB16 ||
            encoding == sensor_msgs::image_encodings::BAYER_BGGR16 ||
            encoding == sensor_msgs::image_encodings::BAYER_GBRG16 ||
            encoding == sensor_msgs::image_encodings::BAYER_GRBG16)
        {
            //--- 16-bit images: fill with 0x00 (2 bytes per channel)
            for (int y = y_start; y < y_end; ++y)
            {
                uint8_t* row_ptr = data_ptr + y * step + x_start * channels * 2;
                memset(row_ptr, 0, (x_end - x_start) * channels * 2);
            }
        }
        else
        {
            //--- 8-bit images: fill with 0x00 (1 byte per channel)
            for (int y = y_start; y < y_end; ++y)
            {
                uint8_t* row_ptr = data_ptr + y * step + x_start * channels;
                memset(row_ptr, 0, (x_end - x_start) * channels);
            }
        }
    }

    return true;
}

#ifdef WITH_NITROS
namespace
{
//--------------------------------------------------------------------------------------------------
/**
 * @brief Map a ROS 8-bit Bayer encoding to the matching NPP CFA grid-registration position.
 *
 * The grid name corresponds to the top-left 2x2 sensor pattern, which is exactly what the ROS
 * `bayer_*8` encoding string describes, so the mapping is one-to-one. If red and blue come out
 * swapped on real hardware, swap RGGB<->BGGR and GBRG<->GRBG here.
 *
 * @return true and sets @p grid if @p encoding is an 8-bit Bayer encoding; false otherwise.
 */
bool mapRosBayerToNppGrid(const std::string& encoding, NppiBayerGridPosition& grid)
{
    namespace enc = sensor_msgs::image_encodings;
    if (encoding == enc::BAYER_RGGB8)
        grid = NPPI_BAYER_RGGB;
    else if (encoding == enc::BAYER_BGGR8)
        grid = NPPI_BAYER_BGGR;
    else if (encoding == enc::BAYER_GBRG8)
        grid = NPPI_BAYER_GBRG;
    else if (encoding == enc::BAYER_GRBG8)
        grid = NPPI_BAYER_GRBG;
    else
        return false;
    return true;
}


/**
 * @brief Fill an NPP stream context that dispatches onto @p cuda_stream.
 *
 * @note Never pass the legacy default stream (0) here: NPP work issued on it implicitly
 * synchronizes with every other blocking stream in the process, which serializes the camera
 * pipeline against unrelated CUDA tenants.
 */
cudaError_t buildNppStreamContext(NppStreamContext& ctx, cudaStream_t cuda_stream)
{
    ctx         = NppStreamContext{};
    ctx.hStream = cuda_stream;

    cudaError_t err = cudaGetDevice(&ctx.nCudaDeviceId);
    if (err != cudaSuccess)
        return err;

    const int dev            = ctx.nCudaDeviceId;
    int shared_mem_per_block = 0;
    if ((err = cudaDeviceGetAttribute(&ctx.nMultiProcessorCount,
                                      cudaDevAttrMultiProcessorCount, dev)) != cudaSuccess ||
        (err = cudaDeviceGetAttribute(&ctx.nMaxThreadsPerMultiProcessor,
                                      cudaDevAttrMaxThreadsPerMultiProcessor, dev))
            != cudaSuccess ||
        (err = cudaDeviceGetAttribute(&ctx.nMaxThreadsPerBlock,
                                      cudaDevAttrMaxThreadsPerBlock, dev)) != cudaSuccess ||
        (err = cudaDeviceGetAttribute(&shared_mem_per_block,
                                      cudaDevAttrMaxSharedMemoryPerBlock, dev)) != cudaSuccess ||
        (err = cudaDeviceGetAttribute(&ctx.nCudaDevAttrComputeCapabilityMajor,
                                      cudaDevAttrComputeCapabilityMajor, dev)) != cudaSuccess ||
        (err = cudaDeviceGetAttribute(&ctx.nCudaDevAttrComputeCapabilityMinor,
                                      cudaDevAttrComputeCapabilityMinor, dev)) != cudaSuccess)
    {
        return err;
    }
    ctx.nSharedMemPerBlock = static_cast<size_t>(shared_mem_per_block);

    return cudaStreamGetFlags(ctx.hStream, &ctx.nStreamFlags);
}
}  // namespace

//==================================================================================================
[[nodiscard]] bool CameraDriver::setUpNitrosCudaStream(Stream& stream)
{
    if (stream.cuda_stream)
        return true;

    //--- cudaStreamNonBlocking is essential, not an optimization: a stream created without it
    //--- implicitly synchronizes with the legacy default stream, and thus transitively with any
    //--- other blocking stream in the process. That would make each frame wait on unrelated GPU
    //--- work (e.g. TensorRT inference in a node composed into the same container), stall this
    //--- stream's buffer processing thread, and starve the aravis input queue - which the buffer
    //--- pool then papers over by allocating an additional buffer for every single frame.
    const cudaError_t cuda_err =
      cudaStreamCreateWithFlags(&stream.cuda_stream, cudaStreamNonBlocking);
    if (cuda_err != cudaSuccess)
    {
        RCLCPP_FATAL(logger_, "(%s) Failed to create CUDA stream for NITROS publication: %s.",
                     stream.name.c_str(), cudaGetErrorString(cuda_err));
        stream.cuda_stream = nullptr;
        return false;
    }

    return true;
}

//==================================================================================================
void CameraDriver::releaseNitrosCudaResources(Stream& stream)
{
    if (stream.cuda_stream)
    {
        cudaStreamSynchronize(stream.cuda_stream);
        cudaStreamDestroy(stream.cuda_stream);
        stream.cuda_stream = nullptr;
    }

    if (stream.p_gpu_bayer)
    {
        cudaFree(stream.p_gpu_bayer);
        stream.p_gpu_bayer = nullptr;
    }
    stream.gpu_bayer_size = 0;
}

//==================================================================================================
void CameraDriver::publishNitrosImage(Stream& stream,
                                      const sensor_msgs::msg::Image::SharedPtr& p_img_msg) const
{
    const int width  = static_cast<int>(p_img_msg->width);
    const int height = static_cast<int>(p_img_msg->height);

    //--- The published NITROS image is always RGB8 (NITROS has no Bayer image type). These cameras
    //--- deliver single-channel Bayer, which is demosaiced directly on the device with NVIDIA
    //--- Performance Primitives (NPP). An image that already is RGB8 is uploaded as-is; any other
    //--- encoding is skipped.
    NppiBayerGridPosition bayer_grid;
    const bool is_bayer8 = mapRosBayerToNppGrid(p_img_msg->encoding, bayer_grid);
    const bool is_rgb8   = (p_img_msg->encoding == sensor_msgs::image_encodings::RGB8);

    if (!is_bayer8 && !is_rgb8)
    {
        RCLCPP_WARN_ONCE(logger_,
                         "NITROS publishing is enabled but stream '%s' has encoding '%s'. Only "
                         "RGB8 and 8-bit Bayer encodings are supported; skipping NITROS "
                         "publication for this stream.",
                         stream.name.c_str(), p_img_msg->encoding.c_str());
        return;
    }

    if (!stream.cuda_stream)
    {
        RCLCPP_ERROR_ONCE(logger_,
                          "(%s) No CUDA stream available for NITROS publication.",
                          stream.name.c_str());
        return;
    }

    //--- the device buffer handed to NITROS always holds packed RGB8. The NitrosImageBuilder takes
    //--- ownership of it and releases it (cudaFree) once the NitrosImage is consumed downstream, so
    //--- this one allocation cannot be hoisted out of the per-frame path.
    const size_t RGB_SIZE = static_cast<size_t>(width) * height * 3;
    void* p_gpu_rgb       = nullptr;

    markProcessingStep(stream, "NITROS device allocation (cudaMalloc)");
    cudaError_t cuda_err = cudaMalloc(&p_gpu_rgb, RGB_SIZE);
    if (cuda_err != cudaSuccess)
    {
        RCLCPP_ERROR(logger_,
                     "(%s) Failed to allocate %zu B of device memory for NITROS image: %s.",
                     stream.name.c_str(), RGB_SIZE, cudaGetErrorString(cuda_err));
        return;
    }

    if (is_bayer8)
    {
        //--- upload the raw Bayer frame and demosaic it into the RGB8 device buffer with NPP
        const size_t BAYER_SIZE = static_cast<size_t>(p_img_msg->step) * height;

        //--- (re)allocate the persistent Bayer staging buffer only when its size does not fit. In
        //--- steady state this branch is not taken, keeping the per-frame path free of the
        //--- device-wide synchronization that cudaMalloc/cudaFree impose.
        if (stream.gpu_bayer_size < BAYER_SIZE)
        {
            if (stream.p_gpu_bayer)
            {
                cudaFree(stream.p_gpu_bayer);
                stream.p_gpu_bayer    = nullptr;
                stream.gpu_bayer_size = 0;
            }

            cuda_err = cudaMalloc(&stream.p_gpu_bayer, BAYER_SIZE);
            if (cuda_err != cudaSuccess)
            {
                RCLCPP_ERROR(logger_,
                             "(%s) Failed to allocate %zu B of device memory for Bayer input: %s.",
                             stream.name.c_str(), BAYER_SIZE, cudaGetErrorString(cuda_err));
                stream.p_gpu_bayer = nullptr;
                cudaFree(p_gpu_rgb);
                return;
            }
            stream.gpu_bayer_size = BAYER_SIZE;
        }

        markProcessingStep(stream, "NITROS Bayer upload");
        cuda_err = cudaMemcpyAsync(stream.p_gpu_bayer, p_img_msg->data.data(), BAYER_SIZE,
                                   cudaMemcpyHostToDevice, stream.cuda_stream);
        if (cuda_err != cudaSuccess)
        {
            RCLCPP_ERROR(logger_, "(%s) Failed to copy Bayer image to device for NITROS image: %s.",
                         stream.name.c_str(), cudaGetErrorString(cuda_err));
            cudaFree(p_gpu_rgb);
            return;
        }

        const NppiSize src_size = {width, height};
        const NppiRect src_roi  = {0, 0, width, height};


        NppStreamContext npp_ctx;
        cuda_err = buildNppStreamContext(npp_ctx, stream.cuda_stream);
        if (cuda_err != cudaSuccess)
        {
            RCLCPP_ERROR(logger_,
                         "(%s) Failed to build NPP stream context: %s; "
                         "skipping NITROS publication.",
                         stream.name.c_str(), cudaGetErrorString(cuda_err));
            cudaFree(p_gpu_rgb);
            return;
        }


        const NppStatus npp_status = nppiCFAToRGB_8u_C1C3R_Ctx(
          static_cast<const Npp8u*>(stream.p_gpu_bayer), static_cast<int>(p_img_msg->step),
          src_size, src_roi, static_cast<Npp8u*>(p_gpu_rgb), width * 3, bayer_grid,
          NPPI_INTER_UNDEFINED, npp_ctx);

        //--- the upload and debayer run asynchronously on this stream's own CUDA stream; wait for
        //--- them to finish before the RGB buffer is published downstream (and before the Bayer
        //--- staging buffer is reused by the next frame). Synchronizing only this stream leaves
        //--- unrelated GPU work in the process untouched.
        markProcessingStep(stream, "NITROS debayer sync (cudaStreamSynchronize)");
        const cudaError_t sync_err = cudaStreamSynchronize(stream.cuda_stream);

        if (npp_status != NPP_SUCCESS || sync_err != cudaSuccess)
        {
            RCLCPP_ERROR(logger_,
                         "(%s) Failed to demosaic Bayer image with NPP (status %d, sync: %s); "
                         "skipping NITROS publication.",
                         stream.name.c_str(), static_cast<int>(npp_status),
                         cudaGetErrorString(sync_err));
            cudaFree(p_gpu_rgb);
            return;
        }
    }
    else  // is_rgb8: no demosaicing needed, copy the host buffer straight onto the device
    {
        markProcessingStep(stream, "NITROS RGB8 upload");
        cuda_err = cudaMemcpyAsync(p_gpu_rgb, p_img_msg->data.data(), RGB_SIZE,
                                   cudaMemcpyHostToDevice, stream.cuda_stream);
        if (cuda_err == cudaSuccess)
            cuda_err = cudaStreamSynchronize(stream.cuda_stream);

        if (cuda_err != cudaSuccess)
        {
            RCLCPP_ERROR(logger_, "(%s) Failed to copy image to device for NITROS image: %s.",
                         stream.name.c_str(), cudaGetErrorString(cuda_err));
            cudaFree(p_gpu_rgb);
            return;
        }
    }

    //--- build the NITROS image wrapping the device buffer and publish it
    markProcessingStep(stream, "NITROS image build and publish");
    nvidia::isaac_ros::nitros::NitrosImage nitros_image =
      nvidia::isaac_ros::nitros::NitrosImageBuilder()
        .WithHeader(p_img_msg->header)
        .WithEncoding(sensor_msgs::image_encodings::RGB8)
        .WithDimensions(height, width)
        .WithGpuData(p_gpu_rgb)
        .Build();

    stream.p_nitros_pub->publish(nitros_image);
}
#endif

//==================================================================================================
void CameraDriver::printCameraConfiguration() const
{
    rclcpp::ParameterValue tmp_param_value;
    std::vector<std::pair<std::string, rclcpp::ParameterValue>> tmp_param_values;

    std::string camera_guid_str = CameraAravisNodeBase::constructCameraGuidStr(p_camera_);

    RCLCPP_INFO(logger_, "======================================");
    RCLCPP_INFO(logger_, "Camera Configuration:");
    RCLCPP_INFO(logger_, "--------------------------------------");
    RCLCPP_INFO(logger_, "  GUID:                  %s", camera_guid_str.c_str());
    if (is_verbose_enable_)
    {
        RCLCPP_INFO(logger_, "  Type:                  %s",
                    arv_camera_is_gv_device(p_camera_)
                      ? "GigEVision"
                      : (arv_camera_is_uv_device(p_camera_)
                           ? "USB3Vision"
                           : "Other"));
        RCLCPP_INFO(logger_, "  Num. Streams:          %i",
                    static_cast<int>(streams_.size()));
    }

    std::shared_ptr<GvTransportLayerControl> p_gv_tl_control =
      std::dynamic_pointer_cast<GvTransportLayerControl>(p_tl_control_);
    if (arv_camera_is_gv_device(p_camera_) && p_gv_tl_control)
    {
        if (getTransportLayerControlParameter("GevSCPSPacketSize", tmp_param_value) ||
            is_verbose_enable_)
            RCLCPP_INFO(logger_, "  GEV Packet Size (B):   %li",
                        p_gv_tl_control->packet_size);

        if (getTransportLayerControlParameter("GevSCPD", tmp_param_value) ||
            is_verbose_enable_)
            RCLCPP_INFO(logger_, "  GEV Packet Delay:      %li",
                        p_gv_tl_control->inter_packet_delay);

        if (getTransportLayerControlParameter("PtpEnable", tmp_param_value) ||
            is_verbose_enable_)
        {
            RCLCPP_INFO(logger_, "  PTP Enabled:           %s",
                        (p_gv_tl_control->is_ptp_enable) ? "True" : "False");
            RCLCPP_INFO(logger_, "  PTP Status:            %s",
                        p_gv_tl_control->ptp_status.c_str());
        }
    }

    for (uint i = 0; i < streams_.size(); i++)
    {
        const Stream& STREAM               = streams_[i];
        const Sensor& SENSOR               = STREAM.sensor;
        const ImageRoi& ROI                = STREAM.image_roi;
        const AcquisitionControl& ACQ_CTRL = STREAM.acquisition_control;
        const AnalogControl& ANALOG_CTRL   = STREAM.analog_control;

        RCLCPP_INFO(logger_, "  - - - - - - - - - - - - - - - - - - ");
        RCLCPP_INFO(logger_, "  Stream %i:              %s", i, STREAM.name.c_str());

        if (is_verbose_enable_)
        {
            RCLCPP_INFO(logger_, "    Camera Info:         %s", STREAM.camera_info_url.c_str());
            RCLCPP_INFO(logger_, "    Topic:               %s",
                        STREAM.camera_pub.getTopic().c_str());
            RCLCPP_INFO(logger_, "    Frame ID:            %s", SENSOR.frame_id.c_str());
        }

        RCLCPP_INFO(logger_, "    Sensor Size:         %ix%i", SENSOR.width, SENSOR.height);

        RCLCPP_INFO(logger_, "    Pixel Format:        %s", SENSOR.pixel_format.c_str());

        if (is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Bits/Pixel:          %i",
                        static_cast<int>(SENSOR.n_bits_pixel));

        if (getImageFormatControlParameter("ReverseX", tmp_param_value) ||
            getImageFormatControlParameter("ReverseY", tmp_param_value) ||
            is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Reverse X,Y:         %s,%s",
                        (SENSOR.reverse_x) ? "True" : "False",
                        (SENSOR.reverse_y) ? "True" : "False");

        if (getImageFormatControlParameter("BinningHorizontal", tmp_param_value) ||
            getImageFormatControlParameter("BinningHorizontalMode", tmp_param_value) ||
            getImageFormatControlParameter("BinningVertical", tmp_param_value) ||
            getImageFormatControlParameter("BinningVerticalMode", tmp_param_value) ||
            is_verbose_enable_)
        {
            RCLCPP_INFO(logger_, "    Binning X,Y:         %i,%i",
                        SENSOR.binning_x, SENSOR.binning_y);
            RCLCPP_INFO(logger_, "    Binning Mode X,Y:    %s,%s",
                        SENSOR.binning_mode_x.c_str(), SENSOR.binning_mode_y.c_str());
        }

        if (getImageFormatControlParameter("OffsetX", tmp_param_value) ||
            getImageFormatControlParameter("OffsetY", tmp_param_value) ||
            is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Image Offset X,Y:    %i,%i", ROI.x, ROI.y);

        RCLCPP_INFO(logger_, "    Image Size:          %ix%i", ROI.width, ROI.height);
        if (is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Image Width Bound:   [%i,%i]",
                        ROI.width_min, ROI.width_max);
        if (is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Image Height Bound:  [%i,%i]",
                        ROI.height_min, ROI.height_max);

        RCLCPP_INFO(logger_, "    Acquisition Mode:    %s", ACQ_CTRL.acquisition_mode.c_str());

        if (getAcquisitionControlParameter("AcquisitionFrameCount", tmp_param_value) ||
            arv_acquisition_mode_from_string(ACQ_CTRL.acquisition_mode.c_str()) ==
              ARV_ACQUISITION_MODE_MULTI_FRAME ||
            is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Frame Count:         %i", ACQ_CTRL.frame_count);

        RCLCPP_INFO(logger_, "    Exposure Mode:       %s", ACQ_CTRL.exposure_mode.c_str());

        RCLCPP_INFO(logger_, "    Exposure Auto:       %s", ACQ_CTRL.exposure_auto.c_str());

        if ((arv_auto_from_string(ACQ_CTRL.exposure_auto.c_str()) ==
               ARV_AUTO_OFF &&
             arv_exposure_mode_from_string(ACQ_CTRL.exposure_mode.c_str()) ==
               ARV_EXPOSURE_MODE_TIMED) ||
            is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Exposure Time (us):  %f", ACQ_CTRL.exposure_time);

        RCLCPP_INFO(logger_, "    Frame Rate Enable:   %s",
                    (ACQ_CTRL.is_frame_rate_enable) ? "True" : "False");

        RCLCPP_INFO(logger_, "    Frame Rate (Hz):     %f", ACQ_CTRL.frame_rate);

        if (is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Frame Rate Bound:    [%f,%f]",
                        ACQ_CTRL.frame_rate_min, ACQ_CTRL.frame_rate_max);

        if (getAnalogControlParameter("GainAuto", tmp_param_value) ||
            is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Gain Auto:           %s", ANALOG_CTRL.gain_auto.c_str());

        if (arv_auto_from_string(ANALOG_CTRL.gain_auto.c_str()) == ARV_AUTO_OFF &&
            (getAnalogControlParameterList("Gain", tmp_param_values) ||
             is_verbose_enable_))
        {
            for (auto itr = ANALOG_CTRL.gain.begin(); itr != ANALOG_CTRL.gain.end(); ++itr)
            {
                if (itr == ANALOG_CTRL.gain.begin())
                    RCLCPP_INFO(logger_, "    Gain:                %f (%s)", std::get<1>(*itr),
                                std::get<0>(*itr).c_str());
                else
                    RCLCPP_INFO(logger_, "                         %f (%s)", std::get<1>(*itr),
                                std::get<0>(*itr).c_str());
                if (is_verbose_enable_)
                    RCLCPP_INFO(logger_, "                         [%f,%f]", std::get<2>(*itr),
                                std::get<3>(*itr));
            }
        }

        if (getAnalogControlParameter("BlackLevelAuto", tmp_param_value) ||
            is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Black Level Auto:    %s",
                        ANALOG_CTRL.black_level_auto.c_str());

        if (arv_auto_from_string(ANALOG_CTRL.black_level_auto.c_str()) == ARV_AUTO_OFF &&
            (getAnalogControlParameterList("BlackLevel", tmp_param_values) ||
             is_verbose_enable_))
        {
            for (auto itr = ANALOG_CTRL.black_level.begin(); itr != ANALOG_CTRL.black_level.end();
                 ++itr)
            {
                if (itr == ANALOG_CTRL.black_level.begin())
                    RCLCPP_INFO(logger_, "    Black Level:         %f (%s)", std::get<1>(*itr),
                                std::get<0>(*itr).c_str());
                else
                    RCLCPP_INFO(logger_, "                         %f (%s)", std::get<1>(*itr),
                                std::get<0>(*itr).c_str());
                if (is_verbose_enable_)
                    RCLCPP_INFO(logger_, "                         [%f,%f]", std::get<2>(*itr),
                                std::get<3>(*itr));
            }
        }

        if (getAnalogControlParameter("BalanceWhiteAuto", tmp_param_value) ||
            is_verbose_enable_)
            RCLCPP_INFO(logger_, "    Balance White Auto:  %s",
                        ANALOG_CTRL.balance_white_auto.c_str());

        if (arv_auto_from_string(ANALOG_CTRL.balance_white_auto.c_str()) == ARV_AUTO_OFF &&
            (getAnalogControlParameterList("BalanceRatio", tmp_param_values) ||
             is_verbose_enable_))
        {
            for (auto itr = ANALOG_CTRL.balance_ratio.begin();
                 itr != ANALOG_CTRL.balance_ratio.end(); ++itr)
            {
                if (itr == ANALOG_CTRL.balance_ratio.begin())
                    RCLCPP_INFO(logger_, "    Balance Ratio:       %f (%s)", std::get<1>(*itr),
                                std::get<0>(*itr).c_str());
                else
                    RCLCPP_INFO(logger_, "                         %f (%s)", std::get<1>(*itr),
                                std::get<0>(*itr).c_str());
                if (is_verbose_enable_)
                    RCLCPP_INFO(logger_, "                         [%f,%f]", std::get<2>(*itr),
                                std::get<3>(*itr));
            }
        }
    }

    RCLCPP_INFO(logger_, "======================================");

    for (std::string warn_msg : config_warn_msgs_)
    {
        RCLCPP_WARN(logger_, "%s", warn_msg.c_str());
    }
}

//==================================================================================================
void CameraDriver::printStreamStatistics() const
{
    for (uint i = 0; i < streams_.size(); i++)
    {
        const Stream& STREAM = streams_[i];

        if (!STREAM.p_arv_stream)
            continue;

        guint64 n_completed_buffers = 0;
        guint64 n_failures          = 0;
        guint64 n_underruns         = 0;
        arv_stream_get_statistics(STREAM.p_arv_stream,
                                  &n_completed_buffers, &n_failures, &n_underruns);

        RCLCPP_INFO(logger_, "Statistics for stream %i (%s):", i, STREAM.name.c_str());
        RCLCPP_INFO(logger_, "  Completed buffers = %li", (uint64_t)n_completed_buffers);
        RCLCPP_INFO(logger_, "  Failures          = %li", (uint64_t)n_failures);
        RCLCPP_INFO(logger_, "  Underruns         = %li", (uint64_t)n_underruns);

        if (arv_camera_is_gv_device(p_camera_))
        {
            guint64 n_resent;
            guint64 n_missing;

            arv_gv_stream_get_statistics(reinterpret_cast<ArvGvStream*>(STREAM.p_arv_stream),
                                         &n_resent, &n_missing);
            RCLCPP_INFO(logger_, "  Resent buffers    = %li", (uint64_t)n_resent);
            RCLCPP_INFO(logger_, "  Missing           = %li", (uint64_t)n_missing);
        }
    }
}

//==================================================================================================
void CameraDriver::onCalculateWhiteBalanceOnceTriggered(
  const std::shared_ptr<camera_aravis2_msgs::srv::CalculateWhiteBalance::Request> req,
  std::shared_ptr<camera_aravis2_msgs::srv::CalculateWhiteBalance::Response> res) const
{
    RCL_UNUSED(req);
    //--- set return values to default
    res->is_successful = false;
    //--- check for correct state of node
    if (!p_device_ || !this->is_initialized_)
        return;
    //--- set white balance mode to 'once' and get calculated values if successful
    if (setFeatureValue<std::string>("BalanceWhiteAuto", "Once"))
    {
        res->is_successful = true;
        RCLCPP_INFO(logger_, "Calculating white balance successful!");
        GuardedGError err;
        uint nRatioSelectorVals        = 0;
        const char** ratioSelectorVals = arv_camera_dup_available_enumerations_as_strings(
          this->p_camera_, "BalanceRatioSelector", &nRatioSelectorVals, err.ref());
        CHECK_GERROR_MSG(err, logger_,
                         "In getting values for feature 'BalanceRatioSelector'.");
        for (uint i = 0; i < nRatioSelectorVals; ++i)
        {
            diagnostic_msgs::msg::KeyValue kv_pair;
            kv_pair.key = std::string(ratioSelectorVals[i]);
            setFeatureValue<std::string>("BalanceRatioSelector", kv_pair.key);
            float ratioVal = 1.0;
            getFeatureValue<float>("BalanceRatio", ratioVal);
            kv_pair.value = std::to_string(ratioVal);
            res->balance_ratios.push_back(kv_pair);
            RCLCPP_INFO(logger_, "  BalanceRatio '%s':\t%s",
                        kv_pair.key.c_str(), kv_pair.value.c_str());
        }
        return;
    }
    else
    {
        RCLCPP_ERROR(logger_, "Trying to calculate white balance and setting auto mode to "
                              "'Once' failed!");
        return;
    }
}

//==================================================================================================
void CameraDriver::handleNewBufferSignal(ArvStream* p_stream, gpointer p_user_data)
{
    ///--- get data tuples from user data
    std::pair<CameraDriver*, uint>* p_data_tuple =
      (std::pair<CameraDriver*, uint>*)p_user_data;
    CameraDriver* p_ca_instance = p_data_tuple->first;
    uint stream_id              = p_data_tuple->second;

    Stream& stream = p_ca_instance->streams_[stream_id];

    ///--- get aravis buffer
    ArvBuffer* p_arv_buffer = arv_stream_try_pop_buffer(p_stream);

    //--- check if enough buffers are left, if not allocate one more for the next image
    gint n_available_buffers;
    arv_stream_get_n_buffers(p_stream, &n_available_buffers, NULL);
    if (n_available_buffers == 0)
    {
        //--- An empty input queue means the processing thread has not returned any of the buffers
        //--- handed to it. Report which step it is sitting in: growing the pool only hides the
        //--- cause, and a thread blocked forever looks exactly like one that merely lags.
        const auto step_age = getProcessingStepAge(stream);
        RCLCPP_WARN_THROTTLE(
          p_ca_instance->logger_, *p_ca_instance->get_clock(), 2000,
          "(%s) Stream input queue starved: no buffer has been returned by the processing thread, "
          "which has been in step '%s' for %ld ms. Growing the buffer pool to compensate.",
          stream.sensor.frame_id.c_str(), step_age.first, step_age.second);

        stream.p_buffer_pool->allocateBuffers(1);
    }

    if (p_arv_buffer == nullptr)
        return;

    bool buffer_success = arv_buffer_get_status(p_arv_buffer) == ARV_BUFFER_STATUS_SUCCESS;
    bool buffer_pool    = static_cast<bool>(stream.p_buffer_pool);
    if (!buffer_success || !buffer_pool)
    {
        if (!buffer_success)
        {
            RCLCPP_WARN(p_ca_instance->logger_,
                        "(%s) Frame error: %s",
                        stream.sensor.frame_id.c_str(),
                        ARV_BUFFER_STATUS_FROM_INT[arv_buffer_get_status(p_arv_buffer)]);
        }

        arv_stream_push_buffer(p_stream, p_arv_buffer);
        return;
    }

    //--- push buffer pointers into concurrent queue to be processed by processing thread
    auto p_img_msg = (*stream.p_buffer_pool)[p_arv_buffer];
    stream.buffer_queue.push(std::make_pair(p_arv_buffer, p_img_msg));
}

}  // end namespace camera_aravis2
