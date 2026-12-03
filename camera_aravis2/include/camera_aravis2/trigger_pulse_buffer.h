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

#ifndef CAMERA_ARAVIS2__TRIGGER_PULSE_BUFFER_H_
#define CAMERA_ARAVIS2__TRIGGER_PULSE_BUFFER_H_

// Std
#include <array>
#include <cstdint>
#include <mutex>

namespace camera_aravis2
{

/**
 * @brief Holds the most recent valid hardware trigger pulses reported on /camera_trigger.
 *
 * Filled by the trigger subscription and read by every stream's frame thread. Storage is a
 * fixed ring (no allocation) that overwrites the oldest pulse. Pulses are matched on time
 * only, never on their sequence number, so a trigger board reboot (seq back to 0) is harmless.
 *
 * Thread-safe. One mutex is held only for the copy-in or the scan.
 */
class TriggerPulseBuffer
{
  public:
    /// Number of stored pulses (3.2 s at 20 Hz).
    static constexpr int kCapacity = 64;

    /// Outcome of looking up a frame's capture time.
    enum class Status
    {
        /// A reported pulse lies within the tolerance of the capture time.
        kMatched,
        /// The capture time is newer than every stored pulse: the report may still be in flight.
        kNotYetReceived,
        /// Pulses exist around the capture time, but none is within the tolerance.
        kMissing,
        /// No valid pulse was ever added, or the last one is older than the stale timeout.
        kStale
    };

    /// Result of a lookup.
    struct Lookup
    {
        Status status = Status::kStale;

        /// Time of the matched pulse in ns. Valid if kMatched.
        int64_t pulse_ns = 0;

        /// capture_ns - pulse_ns. Valid if kMatched.
        int64_t residual_ns = 0;

        /// Sequence number of the matched pulse. Valid if kMatched.
        uint32_t seq = 0;
    };

    /**
     * @brief Add one reported pulse. Called from the subscription callback.
     *
     * Pulses with time_valid == false are counted, not stored, and do not refresh staleness.
     *
     * @param[in] stamp_ns Pulse time on the system clock in ns.
     * @param[in] seq Pulse counter from the trigger board.
     * @param[in] time_valid True if the pulse time can be trusted.
     * @param[in] now_ns Current system time in ns.
     */
    void add(int64_t stamp_ns, uint32_t seq, bool time_valid, int64_t now_ns);

    /**
     * @brief Find the pulse that captured a frame. Called from frame threads.
     *
     * @param[in] capture_ns Estimated capture time of the frame in ns.
     * @param[in] tolerance_ns Maximum |capture_ns - pulse_ns| for a match.
     * @param[in] now_ns Current system time in ns (frame arrival time).
     * @param[in] stale_ns Time since the last valid pulse after which the topic is stale.
     */
    Lookup find(int64_t capture_ns, int64_t tolerance_ns, int64_t now_ns, int64_t stale_ns) const;

    /// Number of pulses rejected because time_valid was false.
    uint64_t invalidCount() const;

    /// Forget all pulses and counters.
    void clear();

  private:
    struct Pulse
    {
        int64_t stamp_ns = 0;
        uint32_t seq     = 0;
    };

    mutable std::mutex mutex_;
    std::array<Pulse, kCapacity> pulses_{};
    int n_pulses_        = 0;
    int next_index_      = 0;
    int64_t last_add_ns_ = 0;
    uint64_t n_invalid_  = 0;
};

}  // namespace camera_aravis2

#endif  // CAMERA_ARAVIS2__TRIGGER_PULSE_BUFFER_H_
