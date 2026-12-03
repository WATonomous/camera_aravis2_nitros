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
 *
 * Each camera latches its device timestamp at exposure start, so (pulse - device timestamp) is a
 * constant clock offset plus slow crystal drift. The stamper first pairs frames with pulses using
 * the device clock mapper's estimate (which lags the pulse by exposure + readout + network, up to
 * ~20 ms), then locks onto that offset and predicts each frame as device timestamp + offset. Once
 * locked, matching no longer depends on exposure time or lighting.
 */
struct TriggerStampConfig
{
    /// Trigger period in ns (20 Hz).
    int64_t period_ns = 50000000;

    /// Pairing only: expected (device clock mapper stamp - pulse time) in ns. The mapper stamp
    /// lags the pulse by min exposure + readout + network, so this sits in the middle of the
    /// expected 0-18 ms range.
    int64_t latency_ns = 9000000;

    /// Pairing only: maximum |mapper stamp - latency - pulse| in ns. Must be below period_ns / 2.
    int64_t pair_tolerance_ns = 15000000;

    /// Once locked: maximum |device + offset - pulse| for a match in ns. Must be below
    /// period_ns / 2.
    int64_t tolerance_ns = 1000000;

    /// Consecutive paired frames whose offsets agree within tolerance_ns before locking.
    int pair_frames = 3;

    /// Consecutive frames with pulses around but none within tolerance_ns before re-pairing.
    int relock_misses = 20;

    /// Time without a matched frame after which the lock is dropped and frames are re-paired,
    /// in ns. Bounds the error from crystal drift during holdover (60 ppm * 10 s = 0.6 ms).
    int64_t holdover_ns = 10000000000;

    /// Weight of each matched frame in the offset filter, in (0, 1]. Only has to follow a few
    /// ppm of drift (~3 us per frame at 60 ppm, i.e. ~0.1 ms lag at 1/32).
    double offset_alpha = 1.0 / 32.0;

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
    kNoDeviceClock,
    /// Not locked onto the camera's clock offset yet: device-clock stamp kept while pairing.
    kPairing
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

    /// True if the stamper was locked onto the camera's clock offset for this frame.
    bool locked = false;

    /// True if the lock was dropped on this frame (camera reset, holdover expired, misses).
    bool lost_lock = false;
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
     * @throws std::invalid_argument if period_ns <= 0, a tolerance is <= 0 or >= period_ns / 2
     * (the nearest pulse would be ambiguous), pair_frames or relock_misses < 1, holdover_ns <= 0
     * or offset_alpha is outside (0, 1].
     */
    void configure(const TriggerStampConfig& config);

    /// Forget the previous frame and the clock offset lock (pairing restarts).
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

    /// True if locked onto the camera's clock offset.
    bool locked() const
    {
        return locked_;
    }

    /// Current configuration.
    const TriggerStampConfig& config() const
    {
        return config_;
    }

  private:
    /// Drop the lock and restart pairing.
    void unlock();

    /// Pull the offset towards one matched frame's (pulse - device).
    void updateOffset(int64_t measured_offset_ns);

    TriggerStampConfig config_;
    bool has_prev_frame_    = false;
    int64_t prev_device_ns_ = 0;

    //--- clock offset lock (pulse - device timestamp)
    bool locked_                   = false;
    int64_t offset_ns_             = 0;    // integer part of the filtered offset
    double offset_frac_ns_         = 0.0;  // fraction, so the filter keeps sub-ns steps
    int64_t last_match_arrival_ns_ = 0;
    int consecutive_misses_        = 0;
    int pair_count_                = 0;
    int64_t pair_offset_ns_        = 0;  // offset of the first frame of the current pairing run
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
    int64_t n_pairing       = 0;
    int64_t n_lost_lock     = 0;
    int64_t n_large_round   = 0;
    int64_t n_dropped       = 0;
    int64_t min_residual_ns = 0;      // over matched frames
    int64_t max_residual_ns = 0;      // over matched frames
    bool locked             = false;  // lock state of the last frame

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
