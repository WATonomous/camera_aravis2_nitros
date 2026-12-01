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
#include <atomic>
#include <cstdint>
#include <thread>

#include "camera_aravis2/trigger_pulse_buffer.h"

using camera_aravis2::TriggerPulseBuffer;
using Status = camera_aravis2::TriggerPulseBuffer::Status;

namespace
{

constexpr int64_t kMs     = 1000000;
constexpr int64_t kPeriod = 50 * kMs;
constexpr int64_t kT0     = 1700000000LL * 1000000000LL;
constexpr int64_t kTol    = 5 * kMs;
constexpr int64_t kStale  = 500 * kMs;

int64_t pulseAt(int k)
{
    return kT0 + k * kPeriod;
}

/// Adds pulse k with the report arriving 10 ms after the pulse.
void addPulse(TriggerPulseBuffer& buffer, int k, uint32_t seq, bool time_valid = true)
{
    buffer.add(pulseAt(k), seq, time_valid, pulseAt(k) + 10 * kMs);
}

void addPulses(TriggerPulseBuffer& buffer, int first, int last)
{
    for (int k = first; k <= last; ++k)
        addPulse(buffer, k, static_cast<uint32_t>(k));
}

/// Looks up a capture time with "now" just after the newest pulse report.
TriggerPulseBuffer::Lookup findAt(const TriggerPulseBuffer& buffer, int64_t capture_ns,
                                  int last_k)
{
    return buffer.find(capture_ns, kTol, pulseAt(last_k) + 20 * kMs, kStale);
}

}  // namespace

TEST(TriggerPulseBuffer, EmptyIsStale)
{
    TriggerPulseBuffer buffer;
    EXPECT_EQ(buffer.find(kT0, kTol, kT0, kStale).status, Status::kStale);
}

TEST(TriggerPulseBuffer, MatchesNearestWithinTolerance)
{
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    const auto LOOKUP = findAt(buffer, pulseAt(3) + 2 * kMs, 9);
    EXPECT_EQ(LOOKUP.status, Status::kMatched);
    EXPECT_EQ(LOOKUP.pulse_ns, pulseAt(3));
    EXPECT_EQ(LOOKUP.residual_ns, 2 * kMs);
    EXPECT_EQ(LOOKUP.seq, 3u);
}

TEST(TriggerPulseBuffer, NegativeResidualMatches)
{
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    const auto LOOKUP = findAt(buffer, pulseAt(3) - 3 * kMs, 9);
    EXPECT_EQ(LOOKUP.status, Status::kMatched);
    EXPECT_EQ(LOOKUP.pulse_ns, pulseAt(3));
    EXPECT_EQ(LOOKUP.residual_ns, -3 * kMs);
}

TEST(TriggerPulseBuffer, OutsideToleranceBetweenPulsesIsMissing)
{
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    EXPECT_EQ(findAt(buffer, pulseAt(3) + 25 * kMs, 9).status, Status::kMissing);
}

TEST(TriggerPulseBuffer, NewerThanLastPulseIsNotYetReceived)
{
    // Review focus 1: the frame is processed before its pulse report arrives.
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    EXPECT_EQ(findAt(buffer, pulseAt(10) + 1 * kMs, 9).status, Status::kNotYetReceived);
}

TEST(TriggerPulseBuffer, StaleAfterTimeout)
{
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    const int64_t LAST_ADD_NOW = pulseAt(9) + 10 * kMs;
    EXPECT_EQ(buffer.find(pulseAt(9), kTol, LAST_ADD_NOW + 499 * kMs, kStale).status,
              Status::kMatched);
    EXPECT_EQ(buffer.find(pulseAt(9), kTol, LAST_ADD_NOW + 501 * kMs, kStale).status,
              Status::kStale);
}

TEST(TriggerPulseBuffer, InvalidPulsesNotStored)
{
    // Review focus 3: clock not synced, every pulse has time_valid == false.
    TriggerPulseBuffer buffer;
    for (int k = 0; k < 20; ++k)
        addPulse(buffer, k, static_cast<uint32_t>(k), false);
    EXPECT_EQ(findAt(buffer, pulseAt(10), 19).status, Status::kStale);
    EXPECT_EQ(buffer.invalidCount(), 20u);
}

TEST(TriggerPulseBuffer, InvalidPulsesDoNotRefreshStaleness)
{
    TriggerPulseBuffer buffer;
    addPulse(buffer, 0, 0);
    for (int k = 1; k < 20; ++k)
        addPulse(buffer, k, static_cast<uint32_t>(k), false);
    // Last valid report at pulseAt(0) + 10 ms, now is ~1 s later.
    EXPECT_EQ(findAt(buffer, pulseAt(19), 19).status, Status::kStale);
}

TEST(TriggerPulseBuffer, SeqResetStillAccepted)
{
    // Review focus 2: the trigger board reboots and seq restarts at 0.
    TriggerPulseBuffer buffer;
    for (int k = 0; k < 5; ++k)
        addPulse(buffer, k, static_cast<uint32_t>(100 + k));
    for (int k = 5; k < 10; ++k)
        addPulse(buffer, k, static_cast<uint32_t>(k - 5));
    const auto LOOKUP = findAt(buffer, pulseAt(7), 9);
    EXPECT_EQ(LOOKUP.status, Status::kMatched);
    EXPECT_EQ(LOOKUP.seq, 2u);
}

TEST(TriggerPulseBuffer, RingOverwritesOldest)
{
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 69);
    EXPECT_EQ(findAt(buffer, pulseAt(2), 69).status, Status::kMissing);
    EXPECT_EQ(findAt(buffer, pulseAt(69), 69).status, Status::kMatched);
}

TEST(TriggerPulseBuffer, FarOffClockIsNotMatched)
{
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    const auto LOOKUP = findAt(buffer, kT0 + 30LL * 1000 * kMs, 9);
    EXPECT_EQ(LOOKUP.status, Status::kNotYetReceived);
}

TEST(TriggerPulseBuffer, ClearForgetsEverything)
{
    TriggerPulseBuffer buffer;
    addPulses(buffer, 0, 9);
    addPulse(buffer, 10, 10, false);
    buffer.clear();
    EXPECT_EQ(findAt(buffer, pulseAt(3), 9).status, Status::kStale);
    EXPECT_EQ(buffer.invalidCount(), 0u);
}

TEST(TriggerPulseBuffer, ConcurrentAddAndFind)
{
    TriggerPulseBuffer buffer;
    std::atomic<bool> done{false};
    std::thread writer([&]()
                       {
        for (int k = 0; k < 2000; ++k)
            addPulse(buffer, k, static_cast<uint32_t>(k));
        done = true; });
    int64_t n_lookups = 0;
    while (!done)
    {
        buffer.find(pulseAt(1000), kTol, pulseAt(1000), kStale);
        ++n_lookups;
    }
    writer.join();
    EXPECT_GT(n_lookups, 0);
    EXPECT_EQ(findAt(buffer, pulseAt(1999), 1999).status, Status::kMatched);
}
