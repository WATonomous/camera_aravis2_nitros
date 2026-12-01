// Copyright (c) 2026 WATonomous and contributors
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

#ifndef CAMERA_ARAVIS2__TRIGGER_STAMPER_H_
#define CAMERA_ARAVIS2__TRIGGER_STAMPER_H_

// Std
#include <cstdint>

#include "camera_aravis2/device_clock_mapper.h"
#include "camera_aravis2/trigger_pulse_buffer.h"

namespace camera_aravis2
{

/**
 * @brief Settings for stamping frames from trigger pulses.
 */
struct TriggerStampConfig
{
    /// Trigger period in ns (20 Hz).
    int64_t period_ns = 50000000;

    /// Expected (device-clock stamp - pulse time) in ns, subtracted before matching.
    int64_t latency_ns = 500000;

    /// Maximum |capture - pulse| for a match in ns. Must be below period_ns / 2.
    int64_t tolerance_ns = 5000000;

    /// Time without a valid pulse after which the topic counts as stale, in ns.
    int64_t stale_ns = 500000000;

    /// Rounding error above which a rounded stamp is flagged, in ns.
    int64_t round_warn_ns = 10000000;
};

/**
 * @brief How a frame's stamp was produced.
 */
enum class TriggerStampKind
{
    /// Stamp is the reported pulse time.
    kMatched,
    /// No valid pulses (topic stale): stamp rounded onto the trigger period grid.
    kRoundedNoTrigger,
    /// Pulses are arriving but none is within tolerance: device-clock stamp kept (flagged).
    kUnmatched,
    /// The frame's pulse has probably not been reported yet: device-clock stamp kept (flagged).
    kPulseNotYetReceived,
    /// Device clock mapper not converged: its stamp (the arrival time) is passed through.
    kNoDeviceClock
};

/**
 * @brief Result of stamping one frame.
 */
struct TriggerStampResult
{
    /// Stamp to publish in ns.
    int64_t stamp_ns = 0;

    TriggerStampKind kind = TriggerStampKind::kNoDeviceClock;

    /// capture - pulse (kMatched) or capture - grid point (kRoundedNoTrigger), in ns.
    int64_t residual_ns = 0;

    /// True if a rounded stamp moved by more than round_warn_ns.
    bool large_round_error = false;

    /// Number of frames missing before this one, from the device clock gap.
    int64_t frames_dropped = 0;
};

/**
 * @brief Stamps the frames of one stream with the trigger pulse that captured them.
 *
 * Frames are only ever given a pulse that was reported and is within tolerance. Frames without
 * such a pulse keep their device-clock stamp and are flagged. Nothing is guessed.
 *
 * Not thread-safe. Intended to be owned by exactly one stream processing thread. The
 * TriggerPulseBuffer passed to stamp() may be shared.
 */
class TriggerStamper
{
  public:
    /**
     * @brief Apply a configuration and reset the stamper.
     *
     * @throws std::invalid_argument if period_ns <= 0, tolerance_ns <= 0 or
     * tolerance_ns >= period_ns / 2 (the nearest pulse would be ambiguous).
     */
    void configure(const TriggerStampConfig& config);

    /// Forget the previous frame (dropped frame detection restarts).
    void reset();

    /**
     * @brief Stamp one frame.
     *
     * @param[in] clock Result of DeviceClockMapper::map for this frame.
     * @param[in] device_ns Device timestamp of the frame in ns.
     * @param[in] arrival_ns Host (system) arrival time of the frame in ns.
     * @param[in] pulses Pulses reported on the trigger topic.
     */
    TriggerStampResult stamp(const DeviceClockMapper::Result& clock, int64_t device_ns,
                             int64_t arrival_ns, const TriggerPulseBuffer& pulses);

    /// Current configuration.
    const TriggerStampConfig& config() const
    {
        return config_;
    }

  private:
    TriggerStampConfig config_;
    bool has_prev_frame_    = false;
    int64_t prev_device_ns_ = 0;
};

/**
 * @brief Accumulates TriggerStamper results between two diagnostic reports.
 */
struct TriggerStampStats
{
    int64_t n_matched       = 0;
    int64_t n_rounded       = 0;
    int64_t n_unmatched     = 0;
    int64_t n_not_yet       = 0;
    int64_t n_no_clock      = 0;
    int64_t n_large_round   = 0;
    int64_t n_dropped       = 0;
    int64_t min_residual_ns = 0;  // over matched frames
    int64_t max_residual_ns = 0;  // over matched frames

    /// Add one frame's result.
    void add(const TriggerStampResult& result);

    /// Clear all counters.
    void clear();
};

/**
 * @brief Round to the nearest multiple of period_ns. Ties round up. Works for negative values.
 */
int64_t roundToGrid(int64_t t_ns, int64_t period_ns);

}  // namespace camera_aravis2

#endif  // CAMERA_ARAVIS2__TRIGGER_STAMPER_H_
