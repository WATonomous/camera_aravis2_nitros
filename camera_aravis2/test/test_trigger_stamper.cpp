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
#include <cstdlib>
#include <stdexcept>

#include "camera_aravis2/device_clock_mapper.h"
#include "camera_aravis2/trigger_pulse_buffer.h"
#include "camera_aravis2/trigger_stamper.h"

using camera_aravis2::DeviceClockMapper;
using camera_aravis2::roundToGrid;
using camera_aravis2::TriggerPulseBuffer;
using camera_aravis2::TriggerStampConfig;
using camera_aravis2::TriggerStamper;
using camera_aravis2::TriggerStampKind;
using camera_aravis2::TriggerStampResult;
using camera_aravis2::TriggerStampStats;

namespace
{

constexpr int64_t kMs     = 1000000;
constexpr int64_t kPeriod = 50 * kMs;
constexpr int64_t kT0     = 1700000000LL * 1000000000LL;

int64_t pulseAt(int k)
{
    return kT0 + k * kPeriod;
}

void addPulses(TriggerPulseBuffer& buffer, int first, int last)
{
    for (int k = first; k <= last; ++k)
        buffer.add(pulseAt(k), static_cast<uint32_t>(k), true, pulseAt(k) + 10 * kMs);
}

DeviceClockMapper::Result clockAt(int64_t stamp_ns, bool converged = true, bool was_reset = false)
{
    DeviceClockMapper::Result result;
    result.stamp_ns  = stamp_ns;
    result.converged = converged;
    result.was_reset = was_reset;
    return result;
}

/// Single-frame pairing, so one frame is enough to lock and match.
TriggerStampConfig quickConfig()
{
    TriggerStampConfig config;
    config.pair_frames = 1;
    return config;
}

TriggerStamper makeStamper(const TriggerStampConfig& config = quickConfig())
{
    TriggerStamper stamper;
    stamper.configure(config);
    return stamper;
}

/// Device timestamp of a frame latched on pulse k (offset kT0 against the host clock).
int64_t deviceAt(int k)
{
    return pulseAt(k) - kT0;
}

/// Stamps a frame whose device-clock stamp is clock_ns, arriving 12 ms later.
TriggerStampResult stampAt(TriggerStamper& stamper, const TriggerPulseBuffer& buffer,
                           int64_t clock_ns, int64_t device_ns = 0)
{
    return stamper.stamp(clockAt(clock_ns), device_ns, clock_ns + 12 * kMs, buffer);
}

}  // namespace

TEST(TriggerStamper, NotConvergedPassesThrough)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    const int64_t ARRIVAL = pulseAt(3) + 12 * kMs;
    const auto RESULT     = stamper.stamp(clockAt(ARRIVAL, false), 0, ARRIVAL, buffer);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kNoDeviceClock);
    EXPECT_EQ(RESULT.stamp_ns, ARRIVAL);
}

TEST(TriggerStamper, MatchedUsesPulseTime)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    const auto RESULT = stampAt(stamper, buffer, pulseAt(3) + 2 * kMs);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kMatched);
    EXPECT_EQ(RESULT.stamp_ns, pulseAt(3));
    EXPECT_EQ(RESULT.residual_ns, 2 * kMs - TriggerStampConfig().latency_ns);
    EXPECT_TRUE(RESULT.locked);
}

TEST(TriggerStamper, LatencyThreeMsStillMatchesRightPulse)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    EXPECT_EQ(stampAt(stamper, buffer, pulseAt(3) + 3 * kMs).stamp_ns, pulseAt(3));
}

TEST(TriggerStamper, StaleTopicRoundsToGrid)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    const auto RESULT = stampAt(stamper, buffer, pulseAt(3) + 2 * kMs);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kRoundedNoTrigger);
    EXPECT_EQ(RESULT.stamp_ns, pulseAt(3));
    EXPECT_FALSE(RESULT.large_round_error);
}

TEST(TriggerStamper, LargeRoundErrorFlagged)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    // 22 ms - 9 ms pairing latency = 13 ms from the grid point.
    const auto RESULT = stampAt(stamper, buffer, pulseAt(3) + 22 * kMs);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kRoundedNoTrigger);
    EXPECT_EQ(RESULT.stamp_ns, pulseAt(3));
    EXPECT_TRUE(RESULT.large_round_error);
}

TEST(TriggerStamper, UnmatchedKeepsDeviceStamp)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    const int64_t CLOCK = pulseAt(3) + 25 * kMs;
    const auto RESULT   = stampAt(stamper, buffer, CLOCK);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kUnmatched);
    EXPECT_EQ(RESULT.stamp_ns, CLOCK);
}

TEST(TriggerStamper, PulseNotYetReceivedKeepsDeviceStamp)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    const int64_t CLOCK = pulseAt(10) + 1 * kMs;
    const auto RESULT   = stampAt(stamper, buffer, CLOCK);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kPulseNotYetReceived);
    EXPECT_EQ(RESULT.stamp_ns, CLOCK);
}

TEST(TriggerStamper, TwoCamerasSamePulseIdenticalStamps)
{
    // Review focus 4: two cameras see the same pulse with different latencies.
    TriggerStamper cam_a = makeStamper();
    TriggerStamper cam_b = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    const auto RESULT_A = stampAt(cam_a, buffer, pulseAt(5) + 1 * kMs);
    const auto RESULT_B = stampAt(cam_b, buffer, pulseAt(5) + 2500000);
    EXPECT_EQ(RESULT_A.kind, TriggerStampKind::kMatched);
    EXPECT_EQ(RESULT_B.kind, TriggerStampKind::kMatched);
    EXPECT_EQ(RESULT_A.stamp_ns, pulseAt(5));
    EXPECT_EQ(RESULT_A.stamp_ns, RESULT_B.stamp_ns);
}

TEST(TriggerStamper, DroppedFrameDetected)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    EXPECT_EQ(stampAt(stamper, buffer, pulseAt(0), 0).frames_dropped, 0);
    EXPECT_EQ(stampAt(stamper, buffer, pulseAt(1), 50 * kMs).frames_dropped, 0);
    const auto RESULT = stampAt(stamper, buffer, pulseAt(3), 150 * kMs);
    EXPECT_EQ(RESULT.frames_dropped, 1);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kMatched);
    EXPECT_EQ(RESULT.stamp_ns, pulseAt(3));
}

TEST(TriggerStamper, NoDropCountAfterReset)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    stampAt(stamper, buffer, pulseAt(0), 0);
    const auto RESULT =
      stamper.stamp(clockAt(pulseAt(5), true, true), 900 * kMs, pulseAt(5) + 12 * kMs, buffer);
    EXPECT_EQ(RESULT.frames_dropped, 0);
}

TEST(TriggerStamper, ResetForgetsPreviousFrame)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    stampAt(stamper, buffer, pulseAt(0), 0);
    stamper.reset();
    EXPECT_EQ(stampAt(stamper, buffer, pulseAt(5), 900 * kMs).frames_dropped, 0);
}

TEST(TriggerStamper, RejectsAmbiguousTolerance)
{
    // Review focus 5: tolerance >= period / 2 makes the nearest pulse ambiguous.
    TriggerStamper stamper;
    TriggerStampConfig config;
    config.tolerance_ns = 25 * kMs;
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
    config.tolerance_ns = 0;
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
    config.tolerance_ns = 5 * kMs;
    config.period_ns    = 0;
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
}

TEST(TriggerStamper, RejectsInvalidLockConfig)
{
    TriggerStamper stamper;
    const TriggerStampConfig GOOD;
    EXPECT_NO_THROW(stamper.configure(GOOD));

    TriggerStampConfig config = GOOD;
    config.pair_tolerance_ns  = 25 * kMs;  // ambiguous
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
    config                   = GOOD;
    config.pair_tolerance_ns = 0;
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
    config             = GOOD;
    config.pair_frames = 0;
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
    config               = GOOD;
    config.relock_misses = 0;
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
    config             = GOOD;
    config.holdover_ns = 0;
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
    config              = GOOD;
    config.offset_alpha = 0.0;
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
    config.offset_alpha = 1.5;
    EXPECT_THROW(stamper.configure(config), std::invalid_argument);
}

TEST(TriggerStamper, PairingNeedsAgreeingFramesBeforeLocking)
{
    TriggerStamper stamper = makeStamper(TriggerStampConfig());  // pair_frames = 3
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    for (int k = 1; k <= 2; ++k)
    {
        const int64_t CLOCK = pulseAt(k) + 12 * kMs;
        const auto RESULT   = stampAt(stamper, buffer, CLOCK, deviceAt(k));
        EXPECT_EQ(RESULT.kind, TriggerStampKind::kPairing) << "k=" << k;
        EXPECT_EQ(RESULT.stamp_ns, CLOCK);  // device clock stamp kept while pairing
        EXPECT_FALSE(RESULT.locked);
    }
    const auto RESULT = stampAt(stamper, buffer, pulseAt(3) + 12 * kMs, deviceAt(3));
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kMatched);
    EXPECT_EQ(RESULT.stamp_ns, pulseAt(3));
    EXPECT_TRUE(RESULT.locked);
    EXPECT_TRUE(stamper.locked());
}

TEST(TriggerStamper, PairingRestartsWhenOffsetsDisagree)
{
    // A free-running camera is not on the pulse grid: (pulse - device) jumps between frames.
    TriggerStamper stamper = makeStamper(TriggerStampConfig());
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    for (int k = 1; k <= 8; ++k)
    {
        const int64_t PHASE_NS = (k % 2) ? 0 : 6 * kMs;  // offset alternates by 6 ms
        const auto RESULT =
          stampAt(stamper, buffer, pulseAt(k) + 12 * kMs + PHASE_NS, deviceAt(k) + PHASE_NS);
        EXPECT_EQ(RESULT.kind, TriggerStampKind::kPairing) << "k=" << k;
        EXPECT_FALSE(RESULT.locked);
    }
}

TEST(TriggerStamper, LockedMatchIgnoresTheMapperLag)
{
    // Once locked, the device clock alone predicts the pulse. A mapper stamp 24 ms late (long
    // exposure, window minimum lagging) must not matter: it would be outside the pairing window.
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    ASSERT_EQ(stampAt(stamper, buffer, pulseAt(2) + 2 * kMs, deviceAt(2)).kind,
              TriggerStampKind::kMatched);
    const auto RESULT = stampAt(stamper, buffer, pulseAt(5) + 24 * kMs, deviceAt(5));
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kMatched);
    EXPECT_EQ(RESULT.stamp_ns, pulseAt(5));
    EXPECT_EQ(RESULT.residual_ns, 0);
}

TEST(TriggerStamper, LockedRejectsPulseBeyondTolerance)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    stampAt(stamper, buffer, pulseAt(2) + 2 * kMs, deviceAt(2));
    const int64_t CLOCK = pulseAt(5) + 2 * kMs;
    const auto RESULT   = stampAt(stamper, buffer, CLOCK, deviceAt(5) + 3 * kMs);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kUnmatched);
    EXPECT_EQ(RESULT.stamp_ns, CLOCK);
    EXPECT_TRUE(RESULT.locked);
}

TEST(TriggerStamper, RepairsAfterRelockMisses)
{
    // Pulses keep arriving but none fits the offset (e.g. a small device clock jump the mapper
    // did not catch): after relock_misses frames the stamper pairs again.
    TriggerStampConfig config = quickConfig();
    config.relock_misses      = 3;
    TriggerStamper stamper    = makeStamper(config);
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 20);
    stampAt(stamper, buffer, pulseAt(1) + 2 * kMs, deviceAt(1));
    const int64_t JUMP_NS = 7 * kMs;
    for (int k = 2; k <= 4; ++k)
    {
        const auto RESULT = stampAt(stamper, buffer, pulseAt(k) + 2 * kMs, deviceAt(k) + JUMP_NS);
        EXPECT_EQ(RESULT.kind, TriggerStampKind::kUnmatched) << "k=" << k;
        EXPECT_EQ(RESULT.lost_lock, k == 4) << "k=" << k;
    }
    EXPECT_FALSE(stamper.locked());
    const auto RESULT = stampAt(stamper, buffer, pulseAt(5) + 2 * kMs, deviceAt(5) + JUMP_NS);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kMatched);
    EXPECT_EQ(RESULT.stamp_ns, pulseAt(5));
    EXPECT_TRUE(RESULT.locked);
}

TEST(TriggerStamper, HoldoverExpiryDropsTheLock)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 3);
    stampAt(stamper, buffer, pulseAt(2) + 2 * kMs, deviceAt(2));

    //--- 5 s later, no pulses: holdover still predicts the grid from the locked offset
    const int K_HOLD   = 2 + 100;
    const auto HOLDING = stampAt(stamper, buffer, pulseAt(K_HOLD) + 20 * kMs, deviceAt(K_HOLD));
    EXPECT_EQ(HOLDING.kind, TriggerStampKind::kRoundedNoTrigger);
    EXPECT_EQ(HOLDING.stamp_ns, pulseAt(K_HOLD));
    EXPECT_EQ(HOLDING.residual_ns, 0);
    EXPECT_TRUE(HOLDING.locked);

    //--- 11 s after the last match: lock dropped, rounding falls back to the mapper estimate
    const int K_LOST = 2 + 220;
    const auto LOST  = stampAt(stamper, buffer, pulseAt(K_LOST) + 2 * kMs, deviceAt(K_LOST));
    EXPECT_TRUE(LOST.lost_lock);
    EXPECT_FALSE(LOST.locked);
    EXPECT_EQ(LOST.kind, TriggerStampKind::kRoundedNoTrigger);
    EXPECT_FALSE(stamper.locked());
}

TEST(TriggerStamper, DeviceClockResetDropsTheLock)
{
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    stampAt(stamper, buffer, pulseAt(2) + 2 * kMs, deviceAt(2));
    ASSERT_TRUE(stamper.locked());
    const auto RESULT = stamper.stamp(clockAt(pulseAt(5) + 2 * kMs, false, true), 1000,
                                      pulseAt(5) + 14 * kMs, buffer);
    EXPECT_TRUE(RESULT.lost_lock);
    EXPECT_EQ(RESULT.kind, TriggerStampKind::kNoDeviceClock);
    EXPECT_FALSE(stamper.locked());
}

TEST(TriggerStamper, OffsetFilterFollowsDrift)
{
    // 60 ppm drift: (pulse - device) changes by 3 us per frame. The filter lag must stay far
    // inside the 1 ms locked tolerance.
    TriggerStamper stamper = makeStamper();
    TriggerPulseBuffer buffer;
    const double DRIFT = 60e-6;
    for (int k = 0; k < 2000; ++k)
    {
        buffer.add(pulseAt(k), static_cast<uint32_t>(k), true, pulseAt(k) + 10 * kMs);
        const int64_t DEVICE =
          static_cast<int64_t>(static_cast<double>(deviceAt(k)) * (1.0 + DRIFT));
        const auto RESULT = stampAt(stamper, buffer, pulseAt(k) + 2 * kMs, DEVICE);
        ASSERT_EQ(RESULT.kind, TriggerStampKind::kMatched) << "k=" << k;
        EXPECT_EQ(RESULT.stamp_ns, pulseAt(k));
        if (k > 200)
        {
            EXPECT_LT(std::llabs(RESULT.residual_ns), 150000) << "k=" << k;
        }
    }
}

TEST(TriggerStamper, RoundToGridNegativeAndTies)
{
    EXPECT_EQ(roundToGrid(-26 * kMs, kPeriod), -50 * kMs);
    EXPECT_EQ(roundToGrid(-25 * kMs, kPeriod), 0);
    EXPECT_EQ(roundToGrid(25 * kMs, kPeriod), 50 * kMs);
    EXPECT_EQ(roundToGrid(24 * kMs, kPeriod), 0);
    EXPECT_EQ(roundToGrid(pulseAt(3) + 2 * kMs, kPeriod), pulseAt(3));
}

TEST(TriggerStamper, StatsCounts)
{
    TriggerStampStats stats;
    TriggerStampResult result;

    result.kind        = TriggerStampKind::kMatched;
    result.residual_ns = 2 * kMs;
    stats.add(result);
    result.residual_ns = -1 * kMs;
    stats.add(result);

    result                   = TriggerStampResult();
    result.kind              = TriggerStampKind::kRoundedNoTrigger;
    result.large_round_error = true;
    stats.add(result);

    result                = TriggerStampResult();
    result.kind           = TriggerStampKind::kUnmatched;
    result.frames_dropped = 2;
    stats.add(result);

    result.kind           = TriggerStampKind::kPulseNotYetReceived;
    result.frames_dropped = 0;
    stats.add(result);

    result.kind = TriggerStampKind::kNoDeviceClock;
    stats.add(result);

    result           = TriggerStampResult();
    result.kind      = TriggerStampKind::kPairing;
    result.lost_lock = true;
    stats.add(result);
    EXPECT_FALSE(stats.locked);

    result        = TriggerStampResult();
    result.kind   = TriggerStampKind::kMatched;
    result.locked = true;
    stats.add(result);
    EXPECT_TRUE(stats.locked);

    EXPECT_EQ(stats.n_pairing, 1);
    EXPECT_EQ(stats.n_lost_lock, 1);
    EXPECT_EQ(stats.n_matched, 3);
    EXPECT_EQ(stats.n_rounded, 1);
    EXPECT_EQ(stats.n_large_round, 1);
    EXPECT_EQ(stats.n_unmatched, 1);
    EXPECT_EQ(stats.n_not_yet, 1);
    EXPECT_EQ(stats.n_no_clock, 1);
    EXPECT_EQ(stats.n_dropped, 2);
    EXPECT_EQ(stats.min_residual_ns, -1 * kMs);
    EXPECT_EQ(stats.max_residual_ns, 2 * kMs);

    stats.clear();
    EXPECT_EQ(stats.n_matched, 0);
    EXPECT_EQ(stats.n_rounded, 0);
    EXPECT_EQ(stats.n_dropped, 0);
    EXPECT_EQ(stats.max_residual_ns, 0);
}
