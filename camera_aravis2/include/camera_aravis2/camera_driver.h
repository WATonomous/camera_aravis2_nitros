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

#ifndef CAMERA_ARAVIS2__CAMERA_DRIVER_H_
#define CAMERA_ARAVIS2__CAMERA_DRIVER_H_

// Yaml-cpp
#include <yaml-cpp/yaml.h>

// Std
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

// Aravis
extern "C"
{
#include "aravis-0.8/arv.h"
}

// ROS
#include <camera_info_manager/camera_info_manager.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <image_transport/image_transport.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/service.hpp>

// camera_aravis2
#include "camera_aravis2/camera_aravis_node_base.h"
#include "camera_aravis2/concurrent_queue.hpp"
#include "camera_aravis2/config_structs.h"
#include "camera_aravis2/conversion_utils.h"
#include "camera_aravis2/device_clock_mapper.h"
#include "camera_aravis2/image_buffer_pool.h"
#include "camera_aravis2/stamp_diagnostics.h"
#include "camera_aravis2/trigger_pulse_buffer.h"
#include "camera_aravis2/trigger_stamper.h"
#include <camera_aravis2_msgs/msg/camera_diagnostics.hpp>
#include <camera_aravis2_msgs/srv/calculate_white_balance.hpp>

#ifdef WITH_TRIGGER_STAMP
#include <camera_trigger_msgs/msg/camera_trigger.hpp>
#endif

#ifdef WITH_NITROS
#include <cuda_runtime.h>

#include <isaac_ros_managed_nitros/managed_nitros_publisher.hpp>
#include <isaac_ros_nitros_image_type/nitros_image.hpp>
#include <isaac_ros_nitros_image_type/nitros_image_builder.hpp>
#endif

namespace camera_aravis2
{

/**
 * @brief
 *
 */
class CameraDriver : public CameraAravisNodeBase
{
    //--- STRUCT DECLARATION ---//

  protected:
    /**
     * @brief Struct implementing camera stream.
     */
    struct Stream
    {
        /**
         * @brief Default constructor
         */
        Stream() :
          p_arv_stream(nullptr),
          p_buffer_pool(ImageBufferPool::SharedPtr()),
          name(""),
          sensor(Sensor()),
          image_roi(ImageRoi()),
          camera_info_url(""),
          p_camera_info_manager(nullptr),
          p_cam_info_msg(nullptr),
          is_buffer_processed(false)
        {
        }

        /// Pointer to aravis stream.
        ArvStream* p_arv_stream;

        /// Shared pointer to buffer pool.
        ImageBufferPool::SharedPtr p_buffer_pool;

        /// Name of stream.
        std::string name;

        /// Sensor associated with the stream.
        Sensor sensor;

        /// Image region associated with the stream.
        ImageRoi image_roi;

        /// Control settings for image acquisition.
        AcquisitionControl acquisition_control;

        /// Control settings for analog control.
        AnalogControl analog_control;

        /// URL to camera info yaml file.
        std::string camera_info_url;

        /// Conversion function to convert pixel format from sensor into image message.
        ConversionFunction cvt_pixel_format;

        /// Camera publisher.
        image_transport::CameraPublisher camera_pub;

#ifdef WITH_NITROS
        /// Managed NITROS publisher for GPU-accelerated, zero-copy image transport.
        std::shared_ptr<nvidia::isaac_ros::nitros::ManagedNitrosPublisher<
          nvidia::isaac_ros::nitros::NitrosImage>>
          p_nitros_pub;

        /// Camera-info publisher used while NITROS is enabled. The CPU image_raw publication is
        /// suppressed in that mode, but camera_info must still be emitted on the conventional
        /// topic so downstream Isaac ROS nodes (e.g. RectifyNode) can synchronize against it.
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr p_cam_info_pub;

        /// Dedicated CUDA stream carrying the NITROS upload and debayer work of this stream.
        ///
        /// Created with cudaStreamNonBlocking so it does not implicitly synchronize with the
        /// legacy default stream. Using the default stream here would serialize this camera
        /// against every other CUDA tenant in the process (e.g. a TensorRT node composed into the
        /// same container), stalling the buffer processing thread and starving the aravis input
        /// queue.
        cudaStream_t cuda_stream = nullptr;

        /// Persistent device buffer holding the uploaded Bayer frame.
        ///
        /// Reused across frames because both cudaMalloc and cudaFree synchronize the entire
        /// device, which would reintroduce the very cross-tenant stall cuda_stream avoids. Only
        /// ever touched by this stream's buffer processing thread, and the debayer is awaited
        /// before publishNitrosImage returns, so no additional guarding is needed.
        void* p_gpu_bayer = nullptr;

        /// Allocated size of p_gpu_bayer in bytes. Zero while unallocated.
        size_t gpu_bayer_size = 0;
#endif

        /// Unique pointer to camera info manager.
        std::unique_ptr<camera_info_manager::CameraInfoManager> p_camera_info_manager;

        /// Pointer to camera_info message.
        sensor_msgs::msg::CameraInfo::SharedPtr p_cam_info_msg;

        /// Flag controlling processing of buffer data.
        bool is_buffer_processed;

        /// Thread to process ready stream buffer.
        std::thread buffer_processing_thread;

        /// Concurrent queue holding the buffer data to be processed in a separate thread.
        ConcurrentQueue<std::pair<ArvBuffer*, sensor_msgs::msg::Image::SharedPtr>>
          buffer_queue;

        /// Name of the step buffer_processing_thread is currently executing, as a static string,
        /// together with the steady-clock timestamp (in ns) at which that step was entered.
        ///
        /// Written only by the processing thread and read by handleNewBufferSignal, which uses it
        /// to attribute a starved stream input queue to a concrete step. Without this, a processing
        /// thread that blocks indefinitely is indistinguishable from one that merely lags: both
        /// show up only as the buffer pool growing by one buffer per frame.
        std::atomic<const char*> processing_step{"not started"};
        std::atomic<int64_t> processing_step_since_ns{0};

        /// List of rectangular mask regions to be applied to this stream.
        std::vector<MaskRegion> mask_regions;

        /// Maps the device timestamp onto the host clock (only if device_clock_stamp_enable).
        /// Only touched by buffer_processing_thread, so no additional guarding is needed.
        DeviceClockMapper clock_mapper;

        /// Device clock statistics accumulated since the last report.
        DeviceClockStats clock_stats;

        /// Host time (ns) of the last device clock report. Zero before the first report.
        int64_t clock_last_report_ns = 0;

        /// Offset (ns) printed in the last device clock report, to show its change.
        int64_t clock_last_report_offset_ns = 0;

        /// Whether the last mapped frame was stamped from the device clock.
        bool is_clock_converged = false;

        /// Matches frames to trigger pulses (only if trigger_stamp_enable).
        /// Only touched by buffer_processing_thread, so no additional guarding is needed.
        TriggerStamper trigger_stamper;

        /// Whether the last stamped frame was locked onto the camera's trigger clock offset.
        bool is_trigger_locked = false;

        /// Trigger stamp statistics accumulated since the last report.
        TriggerStampStats trigger_stats;

        /// Device clock statistics since the last /diagnostics status. Guarded by
        /// stamp_diag_mutex_ (written by buffer_processing_thread, read by the status timer).
        DeviceClockStats diag_clock_stats;

        /// Trigger stamp statistics since the last /diagnostics status. Guarded by
        /// stamp_diag_mutex_.
        TriggerStampStats diag_trigger_stats;

        /// Host arrival time (ns) of the last frame, zero before the first. Guarded by
        /// stamp_diag_mutex_.
        int64_t diag_last_frame_ns = 0;
    };

    //--- METHOD DECLARATION ---//

  public:
    /**
     * @brief Initialization constructor
     *
     * @param[in] name Node name.
     * @param[in] options Node options.
     */
    explicit CameraDriver(const std::string& name,
                          const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

    /**
     * @brief Default destructor.
     *
     */
    virtual ~CameraDriver();

    /**
     * @brief Returns true, if node is spawning. False, otherwise.
     */
    bool isSpawning() const;

  protected:
    /**
     * @brief Set up the launch parameters.
     */
    void setupParameters() override;

    /**
     * @brief Set up camera stream structs. Here, the number of streams available are discovered,
     * and user settings are read from launch parameters and are used to set up structs. This also
     * involves the logic of how to handle faults of inconsistent number of stream_names,
     * pixel_formats, and camera_info settings.
     *
     * @return True if successful. False, otherwise.
     */
    [[nodiscard]] bool setupCameraStreamStructs();

    /** @brief Filter the names of the params to remove the prefix "#NN_" used to
     * assign a specific order of the parameters overrides.
     *  @param[in] parameter_list List of parameters to filter
     *
     * Example:
     *   #1_ImportantParameter --> ImportantParameter
     *   AnotherImportantParameters --> AnotherImportantParameters
     *   #_ParamName --> #_ParamName
     */
    void filterParameterListNames(
      std::vector<std::pair<std::string, rclcpp::ParameterValue>>& parameter_list);

    /**
     * @brief Get list of parameters underneath 'param_name' within the list of device
     * control parameters.
     *
     * @param[in] param_name Name of the nested parameter within device control.
     * The method will prepend 'DeviceControl.' to the parameter prior to the search.
     * @param[out] param_values List of parameter values associated with feature names.
     * @return True if parameter is found in 'parameter_overrides_' and, thus, given by the user.
     * False otherwise.
     */
    [[nodiscard]] bool getDeviceControlParameterList(
      const std::string& param_name,
      std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const;

    /**
     * @brief Set device control settings of the camera.
     *
     * For example: DeviceLinkThroughputLimit ...
     *
     * @return True if successful. False, otherwise.
     */
    [[nodiscard]] bool setDeviceControlSettings();

    /**
     * @brief Get parameter with 'param_name' within the list of transport layer control
     * parameters.
     *
     * @param[in] param_name Name of the nested parameter within transport layer control.
     * The method will prepend 'TransportLayerControl.' to the parameter prior to the search.
     * @param[out] param_value Parameter value.
     * @return True if parameter is found in 'parameter_overrides_' and, thus, given by the user.
     * False otherwise.
     */
    [[nodiscard]] bool getTransportLayerControlParameter(
      const std::string& param_name,
      rclcpp::ParameterValue& param_value) const;

    /**
     * @brief Get list of parameters underneath 'param_name' within the list of transport layer
     * control parameters.
     *
     * @param[in] param_name Name of the nested parameter within transport layer control.
     * The method will prepend 'TransportLayerControl.' to the parameter prior to the search.
     * @param[out] param_values List of parameter values associated with feature names.
     * @return True if parameter is found in 'parameter_overrides_' and, thus, given by the user.
     * False otherwise.
     */
    [[nodiscard]] bool getTransportLayerControlParameterList(
      const std::string& param_name,
      std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const;

    /**
     * @brief Set transport layer control settings of the camera.
     *
     * For example: PtpEnable, GevSCPSPacketSize ...
     *
     * @return True if successful. False, otherwise.
     */
    [[nodiscard]] bool setTransportLayerControlSettings();

    /**
     * @brief Virtual method definition to set technology specific transport layer control settings
     * of the camera.
     *
     * For example PtpEnable or GevSCPSPacketSize, in case of GigEVision Cameras.
     *
     * This is called within setTransportLayerControlSettings and needs implementation in
     * subclasses.
     *
     * @return True if successful. False, otherwise.
     */
    [[nodiscard]] virtual bool setTechSpecificTlControlSettings() = 0;

    /**
     * @brief Get parameter with 'param_name' within the list of image format control
     * parameters.
     *
     * @param[in] param_name Name of the nested parameter within image format control.
     * The method will prepend 'ImageFormatControl.' to the parameter prior to the search.
     * @param[out] param_value Parameter value.
     * @return True if parameter is found in 'parameter_overrides_' and, thus, given by the user.
     * False otherwise.
     */
    [[nodiscard]] bool getImageFormatControlParameter(
      const std::string& param_name,
      rclcpp::ParameterValue& param_value) const;

    /**
     * @brief Get list of parameters underneath 'param_name' within the list of image format
     * control parameters.
     *
     * @param[in] param_name Name of the nested parameter within image format control.
     * The method will prepend 'ImageFormatControl.' to the parameter prior to the search.
     * @param[out] param_values List of parameter values associated with feature names.
     * @return True if parameter is found in 'parameter_overrides_' and, thus, given by the user.
     * False otherwise.
     */
    [[nodiscard]] bool getImageFormatControlParameterList(
      const std::string& param_name,
      std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const;

    /**
     * @brief Set image format control settings of the camera.
     *
     * For example: Pixel Format, Image Size, Image Offset ...
     *
     * @return True if successful. False, otherwise.
     */
    [[nodiscard]] bool setImageFormatControlSettings();

    /**
     * @brief Get parameter with 'parameter_name' within the list of acquisition control
     * parameters.
     *
     * @param[in] param_name Name of the nested parameter within acquisition control.
     * The method will prepend 'AcquisitionControl.' to the parameter prior to the search.
     * @param[out] param_value Parameter value.
     * @return True if parameter is found in 'parameter_overrides_' and, thus, given by the user.
     * False otherwise.
     */
    [[nodiscard]] bool getAcquisitionControlParameter(
      const std::string& param_name,
      rclcpp::ParameterValue& param_value) const;

    /**
     * @brief Get list of parameters underneath 'param_name' within the list of acquisition control
     * parameters.
     *
     * @param[in] param_name Name of the nested parameter within acquisition control.
     * The method will prepend 'AcquisitionControl.' to the parameter prior to the search.
     * @param[out] param_values List of parameter values associated with feature names.
     * @return True if parameter is found in 'parameter_overrides_' and, thus, given by the user.
     * False otherwise.
     */
    [[nodiscard]] bool getAcquisitionControlParameterList(
      const std::string& param_name,
      std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const;

    /**
     * @brief Set acquisition control settings of the camera.
     *
     * @return True if successful. False, otherwise.
     */
    [[nodiscard]] bool setAcquisitionControlSettings();

    /**
     * @brief Get parameter with 'parameter_name' within the list of analog control
     * parameters.
     *
     * @param[in] param_name Name of the nested parameter within analog control.
     * The method will prepend 'AnalogControl.' to the parameter prior to the search.
     * @param[out] param_value Parameter value.
     * @return True if parameter is found in 'parameter_overrides_' and, thus, given by the user.
     * False otherwise.
     */
    [[nodiscard]] bool getAnalogControlParameter(
      const std::string& param_name,
      rclcpp::ParameterValue& param_value) const;

    /**
     * @brief Get list of parameters underneath 'param_name' within the list of analog control
     * parameters.
     *
     * @param[in] param_name Name of the nested parameter within analog control.
     * The method will prepend 'AnalogControl.' to the parameter prior to the search.
     * @param[out] param_values List of parameter values associated with feature names.
     * @return True if parameter is found in 'parameter_overrides_' and, thus, given by the user.
     * False otherwise.
     */
    [[nodiscard]] bool getAnalogControlParameterList(
      const std::string& param_name,
      std::vector<std::pair<std::string, rclcpp::ParameterValue>>& param_values) const;

    /**
     * @brief Set analog control settings of the camera.
     *
     * @return True if successful. False, otherwise.
     */
    [[nodiscard]] bool setAnalogControlSettings();

    /**
     * @brief Method to initialize service servers.
     *
     * @return True if successful. False, otherwise.
     */
    [[nodiscard]] bool initializeServices();

    /**
     * @brief Discover number of available camera streams.
     */
    virtual int discoverNumberOfStreams() = 0;

    /**
     * @brief Tune specific parameters for Aravis streams.
     *
     * @param[in] p_stream Pointer to Aravis stream.
     */
    virtual void tuneArvStream(ArvStream* p_stream) const = 0;

#ifdef WITH_MATCHED_EVENTS
    /**
     * @brief Handle change in message subscription.
     *
     * In this, the image acquisition will be started or stopped, depending on the number of
     * subscribers.
     *
     * This is called each time there is a subscriber change to the image topic, even before the
     * node is fully initialized. The stored number of subscribers is also evaluated during
     * initialization in order to start acquisition, if applicable.
     *
     * @param[in] iEventInfo Info on matched event.
     */
    void handleMessageSubscriptionChange(rclcpp::MatchedInfo& iEventInfo);
#endif

    /**
     * @brief Load and set up dynamic parameters.
     *
     * This will read the yaml file (if specified) which holds the parameters that are to be made
     * dynamically changeable and declare them.
     */
    void setupDynamicParameters();

    /**
     * @brief Handle dynamic change of parameters. For example, through rqt_reconfigure.
     *
     * This loops through the list of parameters in iParameters and sets their value accordingly.
     *
     * @param[in] iParameters Parameters that have changed.
     */
    rcl_interfaces::msg::SetParametersResult handleDynamicParameterChange(
      const std::vector<rclcpp::Parameter>& iParameters);

    /**
     * Set up publisher for camera diagnostics.
     *
     * In this, the YAML file configuring the diagnostics which are to be published is read and
     * parsed.
     */
    void setupCameraDiagnosticPublisher();

    /**
     * @brief Publish one timestamp status per stream on /diagnostics, once per second.
     *
     * Only if device_clock_stamp_enable. Says whether stamps come from trigger pulses, are
     * rounded to the trigger grid or kept from the device clock, so that downstream tools can see
     * stamps that are not from a pulse.
     */
    void setupStampDiagnostics();

    /**
     * @brief Check the camera is in trigger mode and subscribe to the trigger pulses.
     *
     * Only if trigger_stamp_enable. Must run after the camera features are applied. With
     * TriggerMode Off the camera free-runs, so frames would land near a pulse at random and get
     * a stamp that looks exact but is wrong: trigger stamping is then disabled with a warning.
     */
    void setupTriggerStamping();

    /**
     * @brief Timer callback: build and publish the timestamp status of every stream.
     */
    void publishStampDiagnostics();

    /**
     * Read and publish camera diagnostics.
     *
     * This runs in a separate thread and loops at the given rate to read the stats from the camera
     * and published them on hte appropriate topic.
     */
    void publishCameraDiagnosticsLoop(double rate) const;

    /**
     * @brief Spawn camera streams.
     */
    void spawnCameraStreams();

    /**
     * @brief Process available stream buffer.
     *
     * @param[in] stream_id ID of stream for which the buffer is to be processed.
     */
    void processStreamBuffer(const uint stream_id);

    /**
     * @brief Adjust image roi to actual image size stored in the buffer.
     *
     * @param[in, out] img_roi Image ROI.
     * @param[in] p_buffer Pointer to image buffer.
     * @returns True, if roi needed adjustment. False, otherwise.
     */
    bool adjustImageRoi(ImageRoi& img_roi, ArvBuffer* p_buffer) const;

    /**
     * @brief Set metadata to image message.
     *
     * @param[in,out] p_img_msg Pointer to image message.
     * @param[in] p_buffer Pointer to aravis buffer holding the pixel data.
     * @param[in,out] stream Stream the image belongs to. Provides the sensor (frame_id,
     * image_encoding, ...), the image ROI, and the device clock mapper.
     */
    void fillImageMsgMetadata(sensor_msgs::msg::Image::SharedPtr& p_img_msg,
                              ArvBuffer* p_buffer, Stream& stream);

    /**
     * @brief Compute the stamp of a frame from its device timestamp mapped onto the host clock,
     * and periodically log the device clock statistics of the stream.
     *
     * Falls back to the host arrival time while the offset estimate has not converged, or if the
     * buffer carries no device timestamp.
     *
     * @param[in] p_buffer Pointer to aravis buffer of the frame.
     * @param[in,out] stream Stream the frame belongs to.
     * @return Stamp in ns on the host system clock.
     */
    int64_t computeDeviceClockStamp(ArvBuffer* p_buffer, Stream& stream);

    /**
     * @brief Fill camera_info message.
     *
     * @param[in,out] stream Stream object which holds camera_info message and other data.
     * @param[in] p_img_msg Pointer to corresponding image message.
     */
    void fillCameraInfoMsg(CameraDriver::Stream& stream,
                           const sensor_msgs::msg::Image::SharedPtr& p_img_msg) const;

    /**
     * @brief Set up masking regions from launch parameters.
     *
     * @return True if successful. False, otherwise.
     */
    [[nodiscard]] bool setupMaskingRegions();

    /**
     * @brief Apply masking regions to the image by filling them with black pixels.
     *
     * @param[in,out] p_img_msg Pointer to image message to apply masking to.
     * @param[in] stream Stream object containing mask regions.
     * @return True if the function completed successfully (including when no masks are configured). False for unsupported image encodings.
     */
    [[nodiscard]] bool applyImageMasks(sensor_msgs::msg::Image::SharedPtr& p_img_msg,
                                       const Stream& stream) const;

    /**
     * @brief Record which step the given stream's buffer processing thread has just entered.
     *
     * @param[in,out] stream Stream object to record the step for.
     * @param[in] step Static string naming the step. Must have static storage duration.
     */
    static void markProcessingStep(CameraDriver::Stream& stream, const char* step);

    /**
     * @brief Number of milliseconds the given stream's processing thread has been in its current
     * step.
     *
     * @param[in] stream Stream object to query.
     * @return Elapsed milliseconds, and the name of the step, as recorded by markProcessingStep.
     */
    static std::pair<const char*, int64_t> getProcessingStepAge(
      const CameraDriver::Stream& stream);

#ifdef WITH_NITROS
    /**
     * @brief Create the dedicated non-blocking CUDA stream used by the NITROS publish path.
     *
     * @param[in,out] stream Stream object to create the CUDA stream for.
     * @return True if successful. False otherwise.
     */
    [[nodiscard]] bool setUpNitrosCudaStream(CameraDriver::Stream& stream);

    /**
     * @brief Release the CUDA resources held by the NITROS publish path of the given stream.
     *
     * @note Must only be called once the stream's buffer processing thread has been joined.
     *
     * @param[in,out] stream Stream object to release the CUDA resources of.
     */
    void releaseNitrosCudaResources(CameraDriver::Stream& stream);

    /**
     * @brief Publish an image as a GPU-resident NITROS image.
     *
     * The host image is uploaded to the device and wrapped into a NitrosImage using a managed
     * NITROS image builder. Bayer input is demosaiced into RGB8 on the GPU with NVIDIA Performance
     * Primitives (nppiCFAToRGB); already-RGB8 input is uploaded as-is. The builder takes ownership
     * of the RGB8 device allocation and releases it once the NitrosImage has been consumed
     * downstream.
     *
     * All device work is issued on the stream's own non-blocking CUDA stream and awaited with
     * cudaStreamSynchronize, so an unrelated CUDA tenant in the same process cannot stall the
     * caller (the stream's buffer processing thread).
     *
     * @note NITROS has no Bayer image type, so the published image is always RGB8. Only RGB8 and
     * 8-bit Bayer encodings are supported; any other encoding is skipped.
     *
     * @param[in,out] stream Stream object which holds the NITROS publisher and CUDA resources.
     * @param[in] p_img_msg Pointer to the (already converted) image message to publish.
     */
    void publishNitrosImage(CameraDriver::Stream& stream,
                            const sensor_msgs::msg::Image::SharedPtr& p_img_msg) const;
#endif

    /**
     * @brief Pure virtual callback method to inject short processing routines after the
     * publication of each frame.
     *
     * This is called within the processing loop of processStreamBuffer.
     *
     * @note This should not hold heavy processing as it will the delay the processing of the next
     * frame within the stream buffer.
     *
     * @param[in] stream_id ID of stream for which the buffer is to be processed.
     */
    virtual void postFrameProcessingCallback(const uint stream_id) = 0;

    /**
     * @brief Print currently applied camera configuration.
     */
    void printCameraConfiguration() const;

    /**
     * @brief Print stream statistics, such as completed and failed buffers.
     */
    void printStreamStatistics() const;

    /**
     * @brief Service callback method to calculate white balance once.
     *
     * @param[in] req Service request
     * @param[out] res Service response
     */
    void onCalculateWhiteBalanceOnceTriggered(
      const std::shared_ptr<camera_aravis2_msgs::srv::CalculateWhiteBalance::Request> req,
      std::shared_ptr<camera_aravis2_msgs::srv::CalculateWhiteBalance::Response> res) const;

    //--- FUNCTION DECLARATION ---//

  protected:
    /**
     * @brief Handle 'new-buffer' signal emitted by aravis, notifying that a new buffer is ready.
     *
     * @param[in] p_device Pointer to aravis device.
     * @param[in] p_user_data Pointer to associated user data.
     */
    static void handleNewBufferSignal(ArvStream* p_stream, gpointer p_user_data);

    //--- MEMBER DECLARATION ---//

  protected:
    /// Pointer to transport layer control settings.
    std::shared_ptr<GenTransportLayerControl> p_tl_control_;

    /// List of pointers to data pair for the new-buffer callback.
    std::vector<std::shared_ptr<std::pair<CameraDriver*, uint>>> new_buffer_cb_data_ptrs;

    /// List of camera streams
    std::vector<CameraDriver::Stream> streams_;

    /// Atomic flag, indicating if streams are being spawned.
    std::atomic<bool> is_spawning_;

    /// Thread in which the streams are spawned.
    std::thread spawn_stream_thread_;

    /// Service to calculate white balance
    rclcpp::Service<camera_aravis2_msgs::srv::CalculateWhiteBalance>::SharedPtr
      p_white_balance_srv_;

    /// Callback handle to adjust parameters
    OnSetParametersCallbackHandle::SharedPtr p_parameter_callback_handle_;

    /// List of the specified dynamic parameter names.
    std::vector<std::string> dynamic_parameters_names_;

    /// Atomic flag, indicating if diagnostics are published.
    std::atomic<bool> is_diagnostics_published_;

    /// Thread in which the publishing of the camera diagnostics runs.
    std::thread diagnostic_thread_;

    /// Pointer to publisher for camera diagnostics.
    rclcpp::Publisher<camera_aravis2_msgs::msg::CameraDiagnostics>::SharedPtr p_diagnostic_pub_;

    /// Number of subscribers currently connected to the message topic.
    int current_num_subscribers_;

#ifdef WITH_NITROS
    /// Flag indicating if images are additionally published as NITROS images.
    bool is_nitros_enable_;
#endif

    /// Flag indicating if images are stamped from the device clock instead of arrival time.
    bool is_device_clock_stamp_enable_;

    /// Flag indicating if images are stamped from hardware trigger pulses (needs device clock).
    bool is_trigger_stamp_enable_;

    /// Topic on which trigger pulses are received.
    std::string trigger_topic_;

    /// Valid trigger pulses received on trigger_topic_. Shared by all streams.
    TriggerPulseBuffer trigger_pulses_;

    /// Trigger period (ns), for the timestamp status messages.
    int64_t trigger_period_ns_ = 50000000;

    /// Trigger stamping configuration shared by all streams (validated).
    TriggerStampConfig trigger_config_;

    /// Guards the diag_* members of every stream.
    std::mutex stamp_diag_mutex_;

    /// Publisher of the per-stream timestamp status on /diagnostics.
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr p_stamp_diag_pub_;

    /// Timer publishing the timestamp status.
    rclcpp::TimerBase::SharedPtr p_stamp_diag_timer_;

    /// System time (ns) at which the timestamp status started, for the first-frame grace period.
    int64_t stamp_diag_start_ns_ = 0;

#ifdef WITH_TRIGGER_STAMP
    /// Subscription to the trigger pulses published by camera_trigger_node.
    rclcpp::Subscription<camera_trigger_msgs::msg::CameraTrigger>::SharedPtr p_trigger_sub_;

    /**
     * @brief Store one received trigger pulse.
     */
    void onTriggerPulse(const camera_trigger_msgs::msg::CameraTrigger& msg);
#endif

    /// YAML node holding diagnostic features
    YAML::Node diagnostic_features_;

    /// Message strings to warn the user of inconsistencies at summary output.
    std::vector<std::string> config_warn_msgs_;
};

}  // namespace camera_aravis2

#endif  // CAMERA_ARAVIS2__CAMERA_DRIVER_H_
