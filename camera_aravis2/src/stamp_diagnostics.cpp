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

#include "camera_aravis2/stamp_diagnostics.h"

// Std
#include <cstdio>

namespace camera_aravis2
{

namespace
{

std::string formatMs(int64_t ns)
{
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(ns) * 1e-6);
    return buf;
}

std::string formatS(int64_t ns, const char* format)
{
    char buf[32];
    std::snprintf(buf, sizeof(buf), format, static_cast<double>(ns) * 1e-9);
    return buf;
}

/// Raise the level and append a reason to the message.
void raise(StampDiagnosis& diag, StampLevel level, const std::string& reason)
{
    if (level > diag.level)
        diag.level = level;
    if (!diag.message.empty())
        diag.message += "; ";
    diag.message += reason;
}

}  // namespace

//==================================================================================================
StampDiagnosis diagnoseStamps(const StampDiagnosticsInput& input)
{
    StampDiagnosis diag;
    const DeviceClockStats& CLOCK = input.clock;
    const TriggerStampStats& TRIG = input.trigger;

    //--- values (always the same keys, so plots and tools can rely on them)
    auto& values = diag.values;
    values.emplace_back("stamp_source",
                        input.trigger_stamp_enable ? "trigger pulses" : "device clock");
    values.emplace_back("frames", std::to_string(CLOCK.n_frames));
    values.emplace_back("seconds_since_last_frame",
                        input.since_last_frame_ns < 0
                          ? "never"
                          : formatS(input.since_last_frame_ns, "%.2f"));
    values.emplace_back("device_clock_converged", CLOCK.converged ? "true" : "false");
    values.emplace_back("device_clock_offset_s", formatS(CLOCK.offset_ns, "%.6f"));
    values.emplace_back("arrival_minus_stamp_min_ms",
                        CLOCK.n_frames > 0 ? formatMs(CLOCK.min_arrival_minus_stamp_ns) : "-");
    values.emplace_back("arrival_minus_stamp_max_ms",
                        CLOCK.n_frames > 0 ? formatMs(CLOCK.max_arrival_minus_stamp_ns) : "-");
    values.emplace_back("clamped", std::to_string(CLOCK.n_clamped));
    values.emplace_back("clock_resets", std::to_string(CLOCK.n_resets));
    if (input.trigger_stamp_enable)
    {
        values.emplace_back("matched", std::to_string(TRIG.n_matched));
        values.emplace_back("rounded", std::to_string(TRIG.n_rounded));
        values.emplace_back("unmatched", std::to_string(TRIG.n_unmatched));
        values.emplace_back("pulse_not_yet_received", std::to_string(TRIG.n_not_yet));
        values.emplace_back("no_device_clock", std::to_string(TRIG.n_no_clock));
        values.emplace_back("large_round_error", std::to_string(TRIG.n_large_round));
        values.emplace_back("dropped_frames", std::to_string(TRIG.n_dropped));
        values.emplace_back("residual_min_ms",
                            TRIG.n_matched > 0 ? formatMs(TRIG.min_residual_ns) : "-");
        values.emplace_back("residual_max_ms",
                            TRIG.n_matched > 0 ? formatMs(TRIG.max_residual_ns) : "-");
        values.emplace_back("invalid_pulses_total", std::to_string(input.invalid_pulses_total));
        values.emplace_back("locked", TRIG.locked ? "true" : "false");
        values.emplace_back("pairing", std::to_string(TRIG.n_pairing));
        values.emplace_back("lost_lock", std::to_string(TRIG.n_lost_lock));
    }

    //--- no frames: nothing else is meaningful
    if (input.since_last_frame_ns < 0 && input.since_start_ns >= 0 &&
        input.since_start_ns <= input.no_frame_error_ns)
    {
        raise(diag, StampLevel::kWarn, "waiting for the first frame");
        return diag;
    }
    if (input.since_last_frame_ns < 0 || input.since_last_frame_ns > input.no_frame_error_ns)
    {
        std::string reason =
          input.since_last_frame_ns < 0
            ? "no frames since start"
            : "no frames for " + formatS(input.since_last_frame_ns, "%.1f") + " s";
        if (input.trigger_stamp_enable)
            reason += " (in trigger mode: is the trigger board pulsing?)";
        raise(diag, StampLevel::kError, reason);
        return diag;
    }
    if (CLOCK.n_frames == 0)
    {
        raise(diag, StampLevel::kWarn, "no frames since the last report");
        return diag;
    }

    //--- device clock
    if (!CLOCK.converged)
        raise(diag, StampLevel::kWarn, "device clock converging: arrival-time stamps");
    if (CLOCK.n_resets > 0)
        raise(diag, StampLevel::kWarn,
              "device clock jumped (camera restart or host clock step): re-estimating");
    if (CLOCK.n_clamped > 0)
        raise(diag, StampLevel::kWarn,
              std::to_string(CLOCK.n_clamped) + " stamps later than arrival, clamped");

    //--- trigger pulses (frames without a device clock are already covered above)
    if (input.trigger_stamp_enable)
    {
        const int64_t N_TRIG =
          TRIG.n_matched + TRIG.n_rounded + TRIG.n_unmatched + TRIG.n_not_yet + TRIG.n_no_clock +
          TRIG.n_pairing;
        const int64_t N_KEPT   = TRIG.n_unmatched + TRIG.n_not_yet;
        const std::string GRID = formatMs(input.trigger_period_ns) + " ms grid";

        if (N_KEPT * 2 > N_TRIG)
        {
            raise(diag, StampLevel::kError,
                  std::to_string(N_KEPT) + " of " + std::to_string(N_TRIG) +
                    " frames match no trigger pulse (device clock stamps kept): check that "
                    "the camera is in trigger mode, and trigger_latency_ms / "
                    "trigger_pair_tolerance_ms if it never locks");
        }
        else if (N_KEPT > 0)
        {
            raise(diag, StampLevel::kWarn,
                  std::to_string(N_KEPT) + " of " + std::to_string(N_TRIG) +
                    " frames match no trigger pulse (device clock stamps kept)");
        }

        if (TRIG.n_rounded > 0 && TRIG.n_rounded == N_TRIG)
            raise(diag, StampLevel::kWarn,
                  "no valid trigger pulses (trigger node down, board unlocked or clock not "
                  "synced): all stamps rounded to the " +
                    GRID);
        else if (TRIG.n_rounded > 0)
            raise(diag, StampLevel::kWarn,
                  std::to_string(TRIG.n_rounded) + " stamps rounded to the " + GRID +
                    " (no valid trigger pulses)");

        if (TRIG.n_pairing > 0)
            raise(diag, StampLevel::kWarn,
                  "pairing with trigger pulses (" + std::to_string(TRIG.n_pairing) +
                    " frames kept device clock stamps)");
        if (TRIG.n_lost_lock > 0)
            raise(diag, StampLevel::kWarn,
                  "lost trigger lock " + std::to_string(TRIG.n_lost_lock) +
                    " times (camera reset, long pulse gap or wrong offset): re-pairing");

        if (TRIG.n_large_round > 0)
            raise(diag, StampLevel::kWarn,
                  std::to_string(TRIG.n_large_round) + " rounded stamps moved by a lot");
        if (TRIG.n_dropped > 0)
            raise(diag, StampLevel::kWarn, std::to_string(TRIG.n_dropped) + " frames dropped");
    }

    if (diag.level == StampLevel::kOk)
        diag.message = input.trigger_stamp_enable ? "stamped from trigger pulses"
                                                  : "stamped from device clock";
    return diag;
}

}  // namespace camera_aravis2
