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

#include "camera_aravis2/trigger_pulse_buffer.h"

// Std
#include <limits>

namespace camera_aravis2
{

//==================================================================================================
void TriggerPulseBuffer::add(int64_t stamp_ns, uint32_t seq, bool time_valid, int64_t now_ns)
{
    std::lock_guard<std::mutex> lock(mutex_);

    if (!time_valid)
    {
        ++n_invalid_;
        return;
    }

    pulses_[next_index_] = Pulse{stamp_ns, seq};
    next_index_          = (next_index_ + 1) % kCapacity;
    if (n_pulses_ < kCapacity)
        ++n_pulses_;
    last_add_ns_ = now_ns;
}

//==================================================================================================
TriggerPulseBuffer::Lookup TriggerPulseBuffer::find(int64_t capture_ns, int64_t tolerance_ns,
                                                    int64_t now_ns, int64_t stale_ns) const
{
    Lookup lookup;

    std::lock_guard<std::mutex> lock(mutex_);

    if (n_pulses_ == 0 || now_ns - last_add_ns_ > stale_ns)
        return lookup;  // kStale

    int64_t best_abs_ns = std::numeric_limits<int64_t>::max();
    int64_t newest_ns   = std::numeric_limits<int64_t>::min();
    for (int i = 0; i < n_pulses_; ++i)
    {
        const Pulse& PULSE      = pulses_[i];
        const int64_t RESIDUAL  = capture_ns - PULSE.stamp_ns;
        const int64_t ABS_RESID = RESIDUAL < 0 ? -RESIDUAL : RESIDUAL;
        if (ABS_RESID < best_abs_ns)
        {
            best_abs_ns        = ABS_RESID;
            lookup.pulse_ns    = PULSE.stamp_ns;
            lookup.residual_ns = RESIDUAL;
            lookup.seq         = PULSE.seq;
        }
        if (PULSE.stamp_ns > newest_ns)
            newest_ns = PULSE.stamp_ns;
    }

    if (best_abs_ns <= tolerance_ns)
    {
        lookup.status = Status::kMatched;
        return lookup;
    }

    lookup        = Lookup();
    lookup.status = (newest_ns < capture_ns - tolerance_ns) ? Status::kNotYetReceived
                                                            : Status::kMissing;
    return lookup;
}

//==================================================================================================
uint64_t TriggerPulseBuffer::invalidCount() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return n_invalid_;
}

//==================================================================================================
void TriggerPulseBuffer::clear()
{
    std::lock_guard<std::mutex> lock(mutex_);
    n_pulses_    = 0;
    next_index_  = 0;
    last_add_ns_ = 0;
    n_invalid_   = 0;
}

}  // namespace camera_aravis2
