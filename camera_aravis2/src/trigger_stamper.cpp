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

#include "camera_aravis2/trigger_stamper.h"

// Std
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace camera_aravis2
{

//==================================================================================================
int64_t roundToGrid(int64_t t_ns, int64_t period_ns)
{
    // floor((t + period / 2) / period) * period, with floor division for negative values.
    const int64_t SHIFTED = t_ns + period_ns / 2;
    int64_t quotient      = SHIFTED / period_ns;
    if (SHIFTED % period_ns != 0 && SHIFTED < 0)
        --quotient;
    return quotient * period_ns;
}

//==================================================================================================
void TriggerStamper::configure(const TriggerStampConfig& config)
{
    if (config.period_ns <= 0)
        throw std::invalid_argument("trigger_period_s must be > 0.");
    if (config.tolerance_ns <= 0)
        throw std::invalid_argument("trigger_tolerance_ms must be > 0.");
    if (config.tolerance_ns * 2 >= config.period_ns)
        throw std::invalid_argument(
          "trigger_tolerance_ms must be below half the trigger period, "
          "otherwise the nearest pulse is ambiguous.");

    config_ = config;
    reset();
}

//==================================================================================================
void TriggerStamper::reset()
{
    has_prev_frame_ = false;
    prev_device_ns_ = 0;
}

//==================================================================================================
TriggerStampResult TriggerStamper::stamp(const DeviceClockMapper::Result& clock,
                                         int64_t device_ns, int64_t arrival_ns,
                                         const TriggerPulseBuffer& pulses)
{
    TriggerStampResult result;

    //--- dropped frames from the device clock gap (skipped on the first frame and after a reset)
    if (has_prev_frame_ && !clock.was_reset)
    {
        const int64_t GAP_NS = device_ns - prev_device_ns_;
        if (GAP_NS * 2 > config_.period_ns * 3)
        {
            result.frames_dropped =
              std::llround(static_cast<double>(GAP_NS) / static_cast<double>(config_.period_ns)) -
              1;
        }
    }
    has_prev_frame_ = true;
    prev_device_ns_ = device_ns;

    if (!clock.converged)
    {
        result.stamp_ns = clock.stamp_ns;
        result.kind     = TriggerStampKind::kNoDeviceClock;
        return result;
    }

    const int64_t CAPTURE_NS = clock.stamp_ns - config_.latency_ns;
    const TriggerPulseBuffer::Lookup LOOKUP =
      pulses.find(CAPTURE_NS, config_.tolerance_ns, arrival_ns, config_.stale_ns);

    switch (LOOKUP.status)
    {
    case TriggerPulseBuffer::Status::kMatched:
        result.stamp_ns    = LOOKUP.pulse_ns;
        result.kind        = TriggerStampKind::kMatched;
        result.residual_ns = LOOKUP.residual_ns;
        break;

    case TriggerPulseBuffer::Status::kStale:
        result.stamp_ns          = roundToGrid(CAPTURE_NS, config_.period_ns);
        result.kind              = TriggerStampKind::kRoundedNoTrigger;
        result.residual_ns       = CAPTURE_NS - result.stamp_ns;
        result.large_round_error = std::llabs(result.residual_ns) > config_.round_warn_ns;
        break;

    case TriggerPulseBuffer::Status::kMissing:
        result.stamp_ns = clock.stamp_ns;
        result.kind     = TriggerStampKind::kUnmatched;
        break;

    case TriggerPulseBuffer::Status::kNotYetReceived:
        result.stamp_ns = clock.stamp_ns;
        result.kind     = TriggerStampKind::kPulseNotYetReceived;
        break;
    }

    return result;
}

//==================================================================================================
void TriggerStampStats::add(const TriggerStampResult& result)
{
    switch (result.kind)
    {
    case TriggerStampKind::kMatched:
        if (n_matched == 0 || result.residual_ns < min_residual_ns)
            min_residual_ns = result.residual_ns;
        if (n_matched == 0 || result.residual_ns > max_residual_ns)
            max_residual_ns = result.residual_ns;
        ++n_matched;
        break;
    case TriggerStampKind::kRoundedNoTrigger:
        ++n_rounded;
        break;
    case TriggerStampKind::kUnmatched:
        ++n_unmatched;
        break;
    case TriggerStampKind::kPulseNotYetReceived:
        ++n_not_yet;
        break;
    case TriggerStampKind::kNoDeviceClock:
        ++n_no_clock;
        break;
    }
    if (result.large_round_error)
        ++n_large_round;
    n_dropped += result.frames_dropped;
}

//==================================================================================================
void TriggerStampStats::clear()
{
    *this = TriggerStampStats();
}

}  // namespace camera_aravis2
