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

// End-to-end scenarios for trigger pulse stamping, based on the car setup (#563, #564):
// one trigger board fires all 12 cameras at 20 Hz on the GPS-aligned grid, camera_trigger_node
// reports each pulse on /camera_trigger about 10 ms later, and every camera frame goes through
// the real DeviceClockMapper, TriggerPulseBuffer and TriggerStamper, as in the driver.

#include <gtest/gtest.h>

// Std
#include <cstdint>
#include <cstdlib>
#include <random>
#include <set>
#include <vector>

#include "camera_aravis2/device_clock_mapper.h"
#include "camera_aravis2/trigger_pulse_buffer.h"
#include "camera_aravis2/trigger_stamper.h"

using camera_aravis2::DeviceClockMapper;
using camera_aravis2::TriggerPulseBuffer;
using camera_aravis2::TriggerStampConfig;
using camera_aravis2::TriggerStamper;
using camera_aravis2::TriggerStampKind;
using camera_aravis2::TriggerStampResult;

namespace
{

constexpr int64_t kMs      = 1000000;
constexpr int64_t kSec     = 1000 * kMs;
constexpr int64_t kPeriod  = 50 * kMs;             // 20 Hz trigger
constexpr int64_t kT0      = 1760000000LL * kSec;  // on the 50 ms grid (GPS second)
constexpr int kNumCameras  = 12;
constexpr int kConvergedK  = 220;       // > 10 s mapper window at 20 Hz
constexpr int64_t kProcess = 20 * kMs;  // full frame transfer after 1st packet

int64_t pulseAt(int k)
{
    return kT0 + k * kPeriod;
}

constexpr int64_t kLatchNs   = 30000;     // pulse to exposure start (device timestamp latch)
constexpr int64_t kReadoutNs = 1 * kMs;   // exposure end to first packet, minimum
constexpr int64_t kBrightNs  = 1 * kMs;   // exposure in sun
constexpr int64_t kDarkNs    = 15 * kMs;  // AutoExposureTimeUpperLimit

/// One triggered camera: its own free-running device clock (offset + drift). As measured on the
/// car, the device timestamp is latched at exposure START, and the first packet (aravis arrival
/// time) comes after exposure + readout + network: exposure + 1 ms + exp(0.7 ms).
class TriggeredCamera
{
  public:
    TriggeredCamera(int index, double drift_ppm) :
      drift_(drift_ppm * 1e-6),
      device_base_ns_((100 + 7 * index) * kSec),
      rng_(1000 + index),
      jitter_(1.0 / (0.7 * kMs))
    {
    }

    struct Frame
    {
        int64_t device_ns;
        int64_t arrival_ns;  // first packet (aravis system timestamp)
    };

    /// Frame exposed on pulse k for exposure_ns.
    Frame capture(int k, int64_t exposure_ns = kBrightNs)
    {
        const int64_t LATCH_NS = pulseAt(k) + kLatchNs;
        Frame f;
        f.device_ns = device_base_ns_ +
                      static_cast<int64_t>(static_cast<double>(LATCH_NS - kT0) * (1.0 + drift_));
        f.arrival_ns =
          LATCH_NS + exposure_ns + kReadoutNs + static_cast<int64_t>(jitter_(rng_));
        return f;
    }

    /// Camera restart: the device clock starts again from a much smaller value.
    void reboot()
    {
        device_base_ns_ -= 90 * kSec;
    }

  private:
    double drift_;
    int64_t device_base_ns_;
    std::mt19937 rng_;
    std::exponential_distribution<double> jitter_;
};

/// The 12-camera rig plus the driver-side state, fed in time order.
class Rig
{
  public:
    explicit Rig(TriggerStampConfig config = TriggerStampConfig())
    {
        for (int i = 0; i < kNumCameras; ++i)
        {
            cameras_.emplace_back(i, (i % 2 ? 1.0 : -1.0) * 5.0 * (i + 1));  // up to +-60 ppm
            mappers_.emplace_back();
            mappers_.back().configure(10 * kSec, 10, 0);
            stampers_.emplace_back();
            stampers_.back().configure(config);
        }
    }

    /// Report pulse k on /camera_trigger, received report_delay_ns after the pulse.
    void reportPulse(int k, bool time_valid = true, int64_t report_delay_ns = 10 * kMs)
    {
        pulses_.add(pulseAt(k), static_cast<uint32_t>(k), time_valid,
                    pulseAt(k) + report_delay_ns);
    }

    /// Camera i exposes on pulse k for exposure_ns and the driver stamps the frame.
    TriggerStampResult frame(int i, int k, int64_t exposure_ns = kBrightNs)
    {
        const TriggeredCamera::Frame F        = cameras_[i].capture(k, exposure_ns);
        const DeviceClockMapper::Result CLOCK = mappers_[i].map(F.device_ns, F.arrival_ns);
        return stampers_[i].stamp(CLOCK, F.device_ns, F.arrival_ns + kProcess, pulses_);
    }

    /// Run pulses [first, last]: report each pulse, then stamp every camera's frame.
    /// Returns results[k - first][camera].
    std::vector<std::vector<TriggerStampResult>> run(int first, int last)
    {
        std::vector<std::vector<TriggerStampResult>> results;
        for (int k = first; k <= last; ++k)
        {
            reportPulse(k);
            std::vector<TriggerStampResult> row;
            for (int i = 0; i < kNumCameras; ++i)
                row.push_back(frame(i, k));
            results.push_back(row);
        }
        return results;
    }

    TriggerPulseBuffer& pulses()
    {
        return pulses_;
    }

    TriggeredCamera& camera(int i)
    {
        return cameras_[i];
    }

  private:
    std::vector<TriggeredCamera> cameras_;
    std::vector<DeviceClockMapper> mappers_;
    std::vector<TriggerStamper> stampers_;
    TriggerPulseBuffer pulses_;
};

}  // namespace

TEST(TriggerStampScenario, AllTwelveCamerasGetTheIdenticalPulseStamp)
{
    // The goal of #564: every frame from one pulse carries that pulse's time, on all cameras.
    Rig rig;
    const auto RESULTS = rig.run(0, kConvergedK + 200);

    for (int k = 0; k < static_cast<int>(RESULTS.size()); ++k)
    {
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult& R = RESULTS[k][i];
            if (k < 195)
            {
                // Mapper still warming up: arrival time is passed through, never a pulse time.
                EXPECT_EQ(R.kind, TriggerStampKind::kNoDeviceClock) << "k=" << k << " cam=" << i;
                continue;
            }
            if (k < kConvergedK)
                continue;
            ASSERT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k << " cam=" << i;
            EXPECT_EQ(R.stamp_ns, pulseAt(k)) << "k=" << k << " cam=" << i;
            EXPECT_EQ(R.frames_dropped, 0);
        }
    }
}

TEST(TriggerStampScenario, LostPulseReportNeverBorrowsANeighbouringPulse)
{
    // Lost reports are never published. Their frames must not get the pulse before or after.
    Rig rig;
    rig.run(0, kConvergedK);
    std::set<int> lost = {kConvergedK + 10, kConvergedK + 11, kConvergedK + 47};
    for (int k = kConvergedK + 1; k <= kConvergedK + 100; ++k)
    {
        if (!lost.count(k))
            rig.reportPulse(k);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k);
            if (lost.count(k))
            {
                EXPECT_NE(R.kind, TriggerStampKind::kMatched) << "k=" << k << " cam=" << i;
                EXPECT_NE(R.stamp_ns, pulseAt(k - 1));
                EXPECT_NE(R.stamp_ns, pulseAt(k + 1));
                // Device clock stamp kept: close to the true pulse, not moved onto the grid.
                EXPECT_NEAR(static_cast<double>(R.stamp_ns), static_cast<double>(pulseAt(k)),
                            static_cast<double>(5 * kMs));
            }
            else
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k << " cam=" << i;
                EXPECT_EQ(R.stamp_ns, pulseAt(k));
            }
        }
    }
}

TEST(TriggerStampScenario, CameraThatMissesATriggerIsCountedAndStaysInSlot)
{
    // Pull-a-cable style drop on one camera: the gap is counted and later frames keep their slot.
    Rig rig;
    rig.run(0, kConvergedK);
    const int DROP_K   = kConvergedK + 20;
    const int DROP_CAM = 5;
    for (int k = kConvergedK + 1; k <= kConvergedK + 60; ++k)
    {
        rig.reportPulse(k);
        for (int i = 0; i < kNumCameras; ++i)
        {
            if (i == DROP_CAM && (k == DROP_K || k == DROP_K + 1))
                continue;  // camera misses two pulses
            const TriggerStampResult R = rig.frame(i, k);
            EXPECT_EQ(R.kind, TriggerStampKind::kMatched);
            EXPECT_EQ(R.stamp_ns, pulseAt(k));
            const bool IS_FIRST_AFTER_DROP = (i == DROP_CAM && k == DROP_K + 2);
            EXPECT_EQ(R.frames_dropped, IS_FIRST_AFTER_DROP ? 2 : 0) << "k=" << k << " cam=" << i;
        }
    }
}

TEST(TriggerStampScenario, TriggerNodeStopsThenRecovers)
{
    // Trigger node crashes for 2 s: frames are flagged, then rounded onto the grid after
    // trigger_stale_s, images keep coming, and matching resumes when pulses return.
    Rig rig;
    rig.run(0, kConvergedK);
    const int STOP_K   = kConvergedK + 1;
    const int RESUME_K = STOP_K + 40;
    int n_not_yet      = 0;
    int n_rounded      = 0;
    for (int k = STOP_K; k <= RESUME_K + 20; ++k)
    {
        if (k >= RESUME_K)
            rig.reportPulse(k);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k);
            if (k >= RESUME_K)
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k;
                EXPECT_EQ(R.stamp_ns, pulseAt(k));
            }
            else if (R.kind == TriggerStampKind::kRoundedNoTrigger)
            {
                ++n_rounded;
                // The trigger grid is GPS-aligned, so rounding lands on the true pulse time.
                EXPECT_EQ(R.stamp_ns, pulseAt(k));
                EXPECT_FALSE(R.large_round_error);
            }
            else
            {
                // Before the topic counts as stale the pulse may just be late: flagged, kept.
                EXPECT_EQ(R.kind, TriggerStampKind::kPulseNotYetReceived) << "k=" << k;
                ++n_not_yet;
            }
        }
    }
    EXPECT_GT(n_not_yet, 0);
    EXPECT_GT(n_rounded, 0);
    // Stale after 0.5 s = ~10 pulses; the rest of the 2 s outage is rounded.
    EXPECT_LE(n_not_yet, 11 * kNumCameras);
}

TEST(TriggerStampScenario, UnsyncedClockPulsesAreNeverUsed)
{
    // chrony not synced (#560): every report has time_valid=false. They must be ignored.
    Rig rig;
    for (int k = 0; k <= kConvergedK + 40; ++k)
    {
        rig.reportPulse(k, false);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k);
            EXPECT_NE(R.kind, TriggerStampKind::kMatched);
            if (k > kConvergedK)
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kRoundedNoTrigger);
            }
        }
    }
    EXPECT_EQ(rig.pulses().invalidCount(), static_cast<uint64_t>(kConvergedK + 41));
}

TEST(TriggerStampScenario, LatePulseReportsAreFlaggedNotShiftedToThePreviousPulse)
{
    // Review focus 1 at the system level: reports slower than frame processing.
    Rig rig;
    rig.run(0, kConvergedK);
    for (int k = kConvergedK + 1; k <= kConvergedK + 40; ++k)
    {
        // Report of pulse k arrives only after its frames were stamped.
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k);
            EXPECT_EQ(R.kind, TriggerStampKind::kPulseNotYetReceived) << "k=" << k;
            EXPECT_NE(R.stamp_ns, pulseAt(k - 1));
        }
        rig.reportPulse(k);
    }
}

TEST(TriggerStampScenario, ExposureSweepOneToFifteenMsStaysMatched)
{
    // Review of #6: the mapper stamp lags the pulse by min exposure in its 10 s window + readout,
    // so at 15 ms exposure (dusk, tunnel) the old fixed-latency match lost every frame, and the
    // lag stepped up 10 s after the exposure changed. Locked on each camera's clock offset,
    // matching must not depend on exposure at all.
    Rig rig;
    const int RAMP_START = kConvergedK + 20;
    const int RAMP_END   = RAMP_START + 100;  // 1 -> 15 ms over 5 s
    const int HOLD_END   = RAMP_END + 300;    // 15 s at 15 ms: the window minimum steps up
    for (int k = 0; k <= HOLD_END; ++k)
    {
        int64_t exposure_ns = kBrightNs;
        if (k >= RAMP_END)
            exposure_ns = kDarkNs;
        else if (k > RAMP_START)
            exposure_ns =
              kBrightNs + (kDarkNs - kBrightNs) * (k - RAMP_START) / (RAMP_END - RAMP_START);

        rig.reportPulse(k);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k, exposure_ns);
            if (k < kConvergedK)
                continue;
            ASSERT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k << " cam=" << i;
            EXPECT_EQ(R.stamp_ns, pulseAt(k)) << "k=" << k << " cam=" << i;
            EXPECT_TRUE(R.locked);
            EXPECT_FALSE(R.lost_lock);
            EXPECT_LT(std::llabs(R.residual_ns), 200000) << "k=" << k << " cam=" << i;
        }
    }
}

TEST(TriggerStampScenario, ColdStartInTheDarkPairsAndLocks)
{
    // Start-up at the 15 ms exposure limit: the mapper lag (~16 ms) is still well inside the
    // pairing window, so every camera pairs and locks onto the right pulse.
    Rig rig;
    int n_pairing = 0;
    for (int k = 0; k <= kConvergedK + 100; ++k)
    {
        rig.reportPulse(k);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k, kDarkNs);
            EXPECT_NE(R.kind, TriggerStampKind::kUnmatched) << "k=" << k << " cam=" << i;
            if (R.kind == TriggerStampKind::kPairing)
            {
                ++n_pairing;
                EXPECT_NE(R.stamp_ns, pulseAt(k));  // device clock stamp kept, not a pulse
            }
            if (R.kind == TriggerStampKind::kMatched)
            {
                EXPECT_EQ(R.stamp_ns, pulseAt(k)) << "k=" << k << " cam=" << i;
            }
            if (k >= kConvergedK)
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k << " cam=" << i;
            }
        }
    }
    // pair_frames - 1 frames per camera keep their device clock stamp before locking.
    EXPECT_EQ(n_pairing, (TriggerStampConfig().pair_frames - 1) * kNumCameras);
}

TEST(TriggerStampScenario, HoldoverThroughAPulseGapKeepsTheOffset)
{
    // Trigger node down for 2 s while it gets dark: the locked offset keeps predicting the pulse
    // grid exactly (independent of exposure), and matching resumes without re-pairing.
    Rig rig;
    rig.run(0, kConvergedK);
    const int STOP_K   = kConvergedK + 1;
    const int RESUME_K = STOP_K + 40;
    int n_rounded      = 0;
    for (int k = STOP_K; k <= RESUME_K + 40; ++k)
    {
        if (k >= RESUME_K)
            rig.reportPulse(k);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k, kDarkNs);
            EXPECT_TRUE(R.locked) << "k=" << k << " cam=" << i;
            EXPECT_FALSE(R.lost_lock);
            EXPECT_NE(R.kind, TriggerStampKind::kPairing);
            if (k >= RESUME_K)
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k << " cam=" << i;
                EXPECT_EQ(R.stamp_ns, pulseAt(k));
            }
            else if (R.kind == TriggerStampKind::kRoundedNoTrigger)
            {
                ++n_rounded;
                EXPECT_EQ(R.stamp_ns, pulseAt(k)) << "k=" << k << " cam=" << i;
                EXPECT_LT(std::llabs(R.residual_ns), 200000);
                EXPECT_FALSE(R.large_round_error);
            }
            else
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kPulseNotYetReceived) << "k=" << k;
            }
        }
    }
    EXPECT_GT(n_rounded, 0);
}

TEST(TriggerStampScenario, LongPulseGapDropsTheLockAndRepairs)
{
    // Holdover is bounded (crystal drift): after trigger_holdover_s without a match, the camera
    // pairs again instead of trusting an old offset.
    Rig rig;
    rig.run(0, kConvergedK);
    const int STOP_K   = kConvergedK + 1;
    const int RESUME_K = STOP_K + 240;  // 12 s > 10 s holdover
    std::vector<int> n_lost(kNumCameras, 0);
    std::vector<int> n_pairing(kNumCameras, 0);
    for (int k = STOP_K; k <= RESUME_K + 20; ++k)
    {
        if (k >= RESUME_K)
            rig.reportPulse(k);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k);
            n_lost[i] += R.lost_lock ? 1 : 0;
            n_pairing[i] += (R.kind == TriggerStampKind::kPairing) ? 1 : 0;
            if (R.kind == TriggerStampKind::kMatched)
            {
                EXPECT_EQ(R.stamp_ns, pulseAt(k)) << "k=" << k << " cam=" << i;
            }
            if (k >= RESUME_K + TriggerStampConfig().pair_frames)
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k << " cam=" << i;
            }
        }
    }
    for (int i = 0; i < kNumCameras; ++i)
    {
        EXPECT_EQ(n_lost[i], 1) << "cam=" << i;
        EXPECT_EQ(n_pairing[i], TriggerStampConfig().pair_frames - 1) << "cam=" << i;
    }
}

TEST(TriggerStampScenario, CameraResetRepairsWithTheNewClock)
{
    // A camera restart jumps its device clock: the old offset would point at a pulse 90 s
    // away. The lock is dropped, the mapper re-converges, and the camera pairs again.
    Rig rig;
    rig.run(0, kConvergedK);
    const int RESET_K   = kConvergedK + 10;
    const int RESET_CAM = 3;
    bool saw_lost       = false;
    int n_pairing       = 0;
    for (int k = kConvergedK + 1; k <= RESET_K + kConvergedK + 40; ++k)
    {
        if (k == RESET_K)
            rig.camera(RESET_CAM).reboot();
        rig.reportPulse(k);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k);
            if (R.kind == TriggerStampKind::kMatched)
            {
                EXPECT_EQ(R.stamp_ns, pulseAt(k)) << "k=" << k << " cam=" << i;
            }
            if (i != RESET_CAM)
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k << " cam=" << i;
                continue;
            }
            if (k == RESET_K)
            {
                EXPECT_TRUE(R.lost_lock);
                saw_lost = true;
            }
            if (R.kind == TriggerStampKind::kPairing)
                ++n_pairing;
            if (k > RESET_K && k < RESET_K + 190)
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kNoDeviceClock) << "k=" << k;
            }
            if (k >= RESET_K + kConvergedK)
            {
                EXPECT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k;
            }
        }
    }
    EXPECT_TRUE(saw_lost);
    EXPECT_EQ(n_pairing, TriggerStampConfig().pair_frames - 1);
}

TEST(TriggerStampScenario, LongRunTracksCrystalDrift)
{
    // Cameras drift by up to +-60 ppm against the host clock (3 us per frame). Over two minutes
    // the offset filter must follow without losing a single match.
    Rig rig;
    rig.run(0, kConvergedK);
    for (int k = kConvergedK + 1; k <= kConvergedK + 2400; ++k)
    {
        rig.reportPulse(k);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k);
            ASSERT_EQ(R.kind, TriggerStampKind::kMatched) << "k=" << k << " cam=" << i;
            EXPECT_EQ(R.stamp_ns, pulseAt(k));
            EXPECT_LT(std::llabs(R.residual_ns), 200000) << "k=" << k << " cam=" << i;
        }
    }
}

TEST(TriggerStampScenario, TriggerBoardRebootMidRun)
{
    // Review focus 2 at the system level: seq restarts at 0, the pulse grid continues.
    Rig rig;
    rig.run(0, kConvergedK);
    for (int k = kConvergedK + 1; k <= kConvergedK + 40; ++k)
    {
        const uint32_t SEQ = static_cast<uint32_t>(k - (kConvergedK + 1));  // reboot: 0, 1, 2...
        rig.pulses().add(pulseAt(k), SEQ, true, pulseAt(k) + 10 * kMs);
        for (int i = 0; i < kNumCameras; ++i)
        {
            const TriggerStampResult R = rig.frame(i, k);
            EXPECT_EQ(R.kind, TriggerStampKind::kMatched);
            EXPECT_EQ(R.stamp_ns, pulseAt(k));
        }
    }
}
