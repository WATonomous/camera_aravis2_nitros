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

#ifndef CAMERA_ARAVIS2__STAMP_DIAGNOSTICS_H_
#define CAMERA_ARAVIS2__STAMP_DIAGNOSTICS_H_

// Std
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "camera_aravis2/device_clock_mapper.h"
#include "camera_aravis2/trigger_stamper.h"

namespace camera_aravis2
{

/**
 * @brief Status levels, with the same values as diagnostic_msgs/DiagnosticStatus.
 */
enum class StampLevel : uint8_t
{
    kOk    = 0,
    kWarn  = 1,
    kError = 2
};

/**
 * @brief Everything one stream's timestamp status is computed from.
 */
struct StampDiagnosticsInput
{
    /// Whether frames are matched to trigger pulses (else device clock stamps only).
    bool trigger_stamp_enable = false;
    /// Trigger period in ns, only used in messages.
    int64_t trigger_period_ns = 50000000;
    /// Device clock statistics since the last report.
    DeviceClockStats clock;
    /// Trigger stamp statistics since the last report (only if trigger_stamp_enable).
    TriggerStampStats trigger;
    /// Time since the stream's last frame in ns, or -1 if it never had one.
    int64_t since_last_frame_ns = -1;
    /// Time since the status started being published in ns, or -1 if unknown. Before the first
    /// frame, the status is only WARN (waiting) for no_frame_error_ns after the start.
    int64_t since_start_ns = -1;
    /// Time without frames after which the status is ERROR, in ns.
    int64_t no_frame_error_ns = 2000000000;
    /// Pulses ignored because time_valid was false, since start-up.
    uint64_t invalid_pulses_total = 0;
};

/**
 * @brief One stream's timestamp status, ready to be copied into a DiagnosticStatus.
 */
struct StampDiagnosis
{
    StampLevel level = StampLevel::kOk;
    std::string message;
    std::vector<std::pair<std::string, std::string>> values;
};

/**
 * @brief Compute the timestamp status of one stream.
 *
 * - ERROR: no frames for no_frame_error_ns, or (trigger stamping) more than half of the frames
 *   kept a device clock stamp although pulses were arriving (unmatched or pulse not yet received).
 * - WARN: device clock not converged, pairing with trigger pulses, lost trigger lock, stamps
 *   rounded to the trigger grid (no valid pulses), some frames unmatched, large rounding errors,
 *   dropped frames, clamped stamps or estimator resets.
 * - OK otherwise.
 */
StampDiagnosis diagnoseStamps(const StampDiagnosticsInput& input);

}  // namespace camera_aravis2

#endif  // CAMERA_ARAVIS2__STAMP_DIAGNOSTICS_H_
