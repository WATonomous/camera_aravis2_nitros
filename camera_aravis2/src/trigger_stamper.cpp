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
    if (config.pair_tolerance_ns <= 0)
        throw std::invalid_argument("trigger_pair_tolerance_ms must be > 0.");
    if (config.tolerance_ns * 2 >= config.period_ns ||
        config.pair_tolerance_ns * 2 >= config.period_ns)
        throw std::invalid_argument(
          "trigger_tolerance_ms and trigger_pair_tolerance_ms must be below half the trigger "
          "period, otherwise the nearest pulse is ambiguous.");
    if (config.pair_frames < 1 || config.relock_misses < 1)
        throw std::invalid_argument("pair_frames and relock_misses must be >= 1.");
    if (config.holdover_ns <= 0)
        throw std::invalid_argument("trigger_holdover_s must be > 0.");
    if (!(config.offset_alpha > 0.0 && config.offset_alpha <= 1.0))
        throw std::invalid_argument("offset_alpha must be in (0, 1].");

    config_ = config;
    reset();
}

//==================================================================================================
void TriggerStamper::reset()
{
    has_prev_frame_ = false;
    prev_device_ns_ = 0;
    unlock();
}

//==================================================================================================
void TriggerStamper::unlock()
{
    locked_                = false;
    offset_ns_             = 0;
    offset_frac_ns_        = 0.0;
    last_match_arrival_ns_ = 0;
    consecutive_misses_    = 0;
    pair_count_            = 0;
    pair_offset_ns_        = 0;
}

//==================================================================================================
void TriggerStamper::updateOffset(int64_t measured_offset_ns)
{
    // Offsets are ~1e18 ns, beyond double precision, so only the error is filtered in double.
    const double STEP =
      config_.offset_alpha * static_cast<double>(measured_offset_ns - offset_ns_) +
      offset_frac_ns_;
    const int64_t WHOLE = std::llround(STEP);
    offset_ns_ += WHOLE;
    offset_frac_ns_ = STEP - static_cast<double>(WHOLE);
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

    //--- drop the lock on a camera reset (device clock jump) or when holdover has run out
    if (locked_ && (clock.was_reset || arrival_ns - last_match_arrival_ns_ > config_.holdover_ns))
    {
        unlock();
        result.lost_lock = true;
    }
    else if (clock.was_reset)
    {
        unlock();
    }

    if (!clock.converged)
    {
        result.stamp_ns = clock.stamp_ns;
        result.kind     = TriggerStampKind::kNoDeviceClock;
        return result;
    }

    //--- capture time estimate: locked offset, or the mapper estimate while pairing
    const int64_t CAPTURE_NS =
      locked_ ? device_ns + offset_ns_ : clock.stamp_ns - config_.latency_ns;
    const int64_t TOLERANCE_NS = locked_ ? config_.tolerance_ns : config_.pair_tolerance_ns;
    const TriggerPulseBuffer::Lookup LOOKUP =
      pulses.find(CAPTURE_NS, TOLERANCE_NS, arrival_ns, config_.stale_ns);

    if (locked_)
    {
        result.locked = true;
        switch (LOOKUP.status)
        {
        case TriggerPulseBuffer::Status::kMatched:
            result.stamp_ns        = LOOKUP.pulse_ns;
            result.kind            = TriggerStampKind::kMatched;
            result.residual_ns     = LOOKUP.residual_ns;
            consecutive_misses_    = 0;
            last_match_arrival_ns_ = arrival_ns;
            updateOffset(LOOKUP.pulse_ns - device_ns);
            break;

        case TriggerPulseBuffer::Status::kStale:
            // Holdover: the locked offset still predicts the pulse, independent of exposure.
            result.stamp_ns          = roundToGrid(CAPTURE_NS, config_.period_ns);
            result.kind              = TriggerStampKind::kRoundedNoTrigger;
            result.residual_ns       = CAPTURE_NS - result.stamp_ns;
            result.large_round_error = std::llabs(result.residual_ns) > config_.round_warn_ns;
            break;

        case TriggerPulseBuffer::Status::kMissing:
            result.stamp_ns = clock.stamp_ns;
            result.kind     = TriggerStampKind::kUnmatched;
            if (++consecutive_misses_ >= config_.relock_misses)
            {
                // Pulses keep arriving but none fits: the offset is wrong. Pair again.
                unlock();
                result.locked    = false;
                result.lost_lock = true;
            }
            break;

        case TriggerPulseBuffer::Status::kNotYetReceived:
            result.stamp_ns = clock.stamp_ns;
            result.kind     = TriggerStampKind::kPulseNotYetReceived;
            break;
        }
        return result;
    }

    //--- pairing: unambiguous while the mapper lag stays below half the period
    switch (LOOKUP.status)
    {
    case TriggerPulseBuffer::Status::kMatched:
    {
        const int64_t MEASURED_NS = LOOKUP.pulse_ns - device_ns;
        if (pair_count_ == 0 || std::llabs(MEASURED_NS - pair_offset_ns_) > config_.tolerance_ns)
        {
            pair_count_     = 0;
            pair_offset_ns_ = MEASURED_NS;
        }
        ++pair_count_;
        if (pair_count_ >= config_.pair_frames)
        {
            locked_                = true;
            offset_ns_             = MEASURED_NS;
            offset_frac_ns_        = 0.0;
            last_match_arrival_ns_ = arrival_ns;
            consecutive_misses_    = 0;
            result.stamp_ns        = LOOKUP.pulse_ns;
            result.kind            = TriggerStampKind::kMatched;
            result.residual_ns     = LOOKUP.residual_ns;
            result.locked          = true;
        }
        else
        {
            result.stamp_ns = clock.stamp_ns;
            result.kind     = TriggerStampKind::kPairing;
        }
        break;
    }

    case TriggerPulseBuffer::Status::kStale:
        pair_count_              = 0;
        result.stamp_ns          = roundToGrid(CAPTURE_NS, config_.period_ns);
        result.kind              = TriggerStampKind::kRoundedNoTrigger;
        result.residual_ns       = CAPTURE_NS - result.stamp_ns;
        result.large_round_error = std::llabs(result.residual_ns) > config_.round_warn_ns;
        break;

    case TriggerPulseBuffer::Status::kMissing:
        pair_count_     = 0;
        result.stamp_ns = clock.stamp_ns;
        result.kind     = TriggerStampKind::kUnmatched;
        break;

    case TriggerPulseBuffer::Status::kNotYetReceived:
        pair_count_     = 0;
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
    case TriggerStampKind::kPairing:
        ++n_pairing;
        break;
    }
    if (result.lost_lock)
        ++n_lost_lock;
    locked = result.locked;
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
