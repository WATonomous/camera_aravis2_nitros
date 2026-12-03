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

#include <gtest/gtest.h>

// Std
#include <cstdint>
#include <string>

#include "camera_aravis2/stamp_diagnostics.h"

using camera_aravis2::diagnoseStamps;
using camera_aravis2::StampDiagnosis;
using camera_aravis2::StampDiagnosticsInput;
using camera_aravis2::StampLevel;

namespace
{

/// A healthy second of a triggered camera: 20 frames, all matched.
StampDiagnosticsInput healthyTriggered()
{
    StampDiagnosticsInput in;
    in.trigger_stamp_enable             = true;
    in.since_last_frame_ns              = 30000000;
    in.clock.n_frames                   = 20;
    in.clock.converged                  = true;
    in.clock.min_arrival_minus_stamp_ns = 8000000;
    in.clock.max_arrival_minus_stamp_ns = 12000000;
    in.trigger.n_matched                = 20;
    in.trigger.min_residual_ns          = 300000;
    in.trigger.max_residual_ns          = 1100000;
    return in;
}

std::string valueOf(const StampDiagnosis& diag, const std::string& key)
{
    for (const auto& pair : diag.values)
        if (pair.first == key)
            return pair.second;
    return "<missing>";
}

bool contains(const std::string& text, const std::string& part)
{
    return text.find(part) != std::string::npos;
}

}  // namespace

TEST(StampDiagnostics, AllMatchedIsOk)
{
    const StampDiagnosis DIAG = diagnoseStamps(healthyTriggered());
    EXPECT_EQ(DIAG.level, StampLevel::kOk);
    EXPECT_EQ(DIAG.message, "stamped from trigger pulses");
    EXPECT_EQ(valueOf(DIAG, "matched"), "20");
    EXPECT_EQ(valueOf(DIAG, "residual_min_ms"), "0.30");
    EXPECT_EQ(valueOf(DIAG, "residual_max_ms"), "1.10");
    EXPECT_EQ(valueOf(DIAG, "stamp_source"), "trigger pulses");
}

TEST(StampDiagnostics, DeviceClockOnlyIsOkAndHasNoTriggerKeys)
{
    StampDiagnosticsInput in  = healthyTriggered();
    in.trigger_stamp_enable   = false;
    in.trigger                = {};
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kOk);
    EXPECT_EQ(DIAG.message, "stamped from device clock");
    EXPECT_EQ(valueOf(DIAG, "matched"), "<missing>");
    EXPECT_EQ(valueOf(DIAG, "frames"), "20");
}

TEST(StampDiagnostics, NoFramesIsErrorWithTriggerHint)
{
    StampDiagnosticsInput in  = healthyTriggered();
    in.since_last_frame_ns    = 3000000000;
    in.clock                  = {};
    in.trigger                = {};
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kError);
    EXPECT_TRUE(contains(DIAG.message, "no frames for 3.0 s"));
    EXPECT_TRUE(contains(DIAG.message, "trigger board"));
}

TEST(StampDiagnostics, NeverAFrameIsError)
{
    StampDiagnosticsInput in;
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kError);
    EXPECT_EQ(DIAG.message, "no frames since start");
    EXPECT_EQ(valueOf(DIAG, "seconds_since_last_frame"), "never");
}

TEST(StampDiagnostics, WaitingForFirstFrameIsWarnThenError)
{
    StampDiagnosticsInput in;
    in.since_start_ns   = 1000000000;
    StampDiagnosis diag = diagnoseStamps(in);
    EXPECT_EQ(diag.level, StampLevel::kWarn);
    EXPECT_EQ(diag.message, "waiting for the first frame");

    in.since_start_ns = 2500000000;
    diag              = diagnoseStamps(in);
    EXPECT_EQ(diag.level, StampLevel::kError);
    EXPECT_EQ(diag.message, "no frames since start");
}

TEST(StampDiagnostics, ShortGapWithoutFramesIsWarn)
{
    StampDiagnosticsInput in = healthyTriggered();
    in.since_last_frame_ns   = 1500000000;  // below the 2 s error threshold
    in.clock                 = {};
    in.trigger               = {};
    EXPECT_EQ(diagnoseStamps(in).level, StampLevel::kWarn);
}

TEST(StampDiagnostics, ConvergingIsWarn)
{
    StampDiagnosticsInput in  = healthyTriggered();
    in.clock.converged        = false;
    in.trigger.n_matched      = 0;
    in.trigger.n_no_clock     = 20;
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kWarn);
    EXPECT_TRUE(contains(DIAG.message, "converging"));
}

TEST(StampDiagnostics, MostlyUnmatchedIsError)
{
    // Exposure lag beyond the tolerance, or a free-running camera: pulses arrive, but the frames
    // don't match.
    StampDiagnosticsInput in  = healthyTriggered();
    in.trigger.n_matched      = 4;
    in.trigger.n_unmatched    = 15;
    in.trigger.n_not_yet      = 1;
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kError);
    EXPECT_TRUE(contains(DIAG.message, "16 of 20 frames match no trigger pulse"));
    EXPECT_TRUE(contains(DIAG.message, "trigger mode"));
}

TEST(StampDiagnostics, ExactlyHalfUnmatchedIsWarn)
{
    StampDiagnosticsInput in = healthyTriggered();
    in.trigger.n_matched     = 10;
    in.trigger.n_unmatched   = 10;
    EXPECT_EQ(diagnoseStamps(in).level, StampLevel::kWarn);
}

TEST(StampDiagnostics, FewUnmatchedIsWarn)
{
    StampDiagnosticsInput in  = healthyTriggered();
    in.trigger.n_matched      = 19;
    in.trigger.n_not_yet      = 1;
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kWarn);
    EXPECT_TRUE(contains(DIAG.message, "1 of 20 frames"));
}

TEST(StampDiagnostics, AllRoundedIsWarnNamingTheCause)
{
    StampDiagnosticsInput in  = healthyTriggered();
    in.trigger.n_matched      = 0;
    in.trigger.n_rounded      = 20;
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kWarn);
    EXPECT_TRUE(contains(DIAG.message, "no valid trigger pulses"));
    EXPECT_TRUE(contains(DIAG.message, "50.00 ms grid"));
    EXPECT_EQ(valueOf(DIAG, "residual_min_ms"), "-");
}

TEST(StampDiagnostics, SomeRoundedIsWarn)
{
    StampDiagnosticsInput in  = healthyTriggered();
    in.trigger.n_matched      = 12;
    in.trigger.n_rounded      = 8;
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kWarn);
    EXPECT_TRUE(contains(DIAG.message, "8 stamps rounded"));
}

TEST(StampDiagnostics, DroppedClampedAndResetsAreWarnAndListed)
{
    StampDiagnosticsInput in  = healthyTriggered();
    in.trigger.n_dropped      = 2;
    in.clock.n_clamped        = 1;
    in.clock.n_resets         = 1;
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kWarn);
    EXPECT_TRUE(contains(DIAG.message, "2 frames dropped"));
    EXPECT_TRUE(contains(DIAG.message, "clamped"));
    EXPECT_TRUE(contains(DIAG.message, "jumped"));
    EXPECT_EQ(valueOf(DIAG, "dropped_frames"), "2");
}

TEST(StampDiagnostics, ValuesKeepTheSameKeysWhenUnhealthy)
{
    const StampDiagnosis OK  = diagnoseStamps(healthyTriggered());
    StampDiagnosticsInput in = healthyTriggered();
    in.since_last_frame_ns   = 5000000000;
    const StampDiagnosis BAD = diagnoseStamps(in);
    ASSERT_EQ(OK.values.size(), BAD.values.size());
    for (size_t i = 0; i < OK.values.size(); ++i)
        EXPECT_EQ(OK.values[i].first, BAD.values[i].first);
}

TEST(StampDiagnostics, PairingIsWarnNotError)
{
    // Start-up and re-pairing keep device clock stamps for a few frames: visible, but expected.
    StampDiagnosticsInput in  = healthyTriggered();
    in.trigger.n_matched      = 18;
    in.trigger.n_pairing      = 2;
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kWarn);
    EXPECT_TRUE(contains(DIAG.message, "pairing"));
    EXPECT_EQ(valueOf(DIAG, "pairing"), "2");
}

TEST(StampDiagnostics, LockStateAndLostLockAreReported)
{
    StampDiagnosticsInput in = healthyTriggered();
    in.trigger.locked        = true;
    EXPECT_EQ(valueOf(diagnoseStamps(in), "locked"), "true");
    EXPECT_EQ(diagnoseStamps(in).level, StampLevel::kOk);

    in.trigger.n_lost_lock    = 1;
    const StampDiagnosis DIAG = diagnoseStamps(in);
    EXPECT_EQ(DIAG.level, StampLevel::kWarn);
    EXPECT_TRUE(contains(DIAG.message, "lost trigger lock"));
    EXPECT_EQ(valueOf(DIAG, "lost_lock"), "1");
}
