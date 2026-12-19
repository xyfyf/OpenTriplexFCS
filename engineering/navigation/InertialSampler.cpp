// SPDX-License-Identifier: GPL-3.0-or-later
// Assemble one control frame from five distinct, timestamped samples.
#include "InertialSampler.hpp"
#include "FlightController.hpp"
#include <cmath>

namespace opentriplex
{
namespace
{
static_assert(InertialSampler::sample_period_us * imu_samples_per_frame ==
              FlightController::period_us);

bool usable(const ImuData& data) noexcept
{
    if (!(data.temp_c >= -40.f && data.temp_c <= 85.f))
        return false;
    // Never let a low-pass filter hide a saturated or non-finite reading.
    for (unsigned axis = 0; axis < 3; ++axis)
        if (!(std::abs(data.a[axis]) <= 40.f && std::abs(data.w[axis]) <= 8.f))
            return false;
    return true;
}
} // namespace

bool InertialSampler::start(const VibrationSettings& settings) noexcept
{
    if (ready_ || !settings.valid())
        return false;
    settings_ = settings;
    if (settings.filter == InertialFilter::FourPole) {
        // Two pole pairs of a fourth-order Butterworth low-pass filter.
        fixed_[0].coefficients = lowpass(settings.lowpass_hz, .541196100146197);
        fixed_[1].coefficients = lowpass(settings.lowpass_hz, 1.306562964876377);
        fixed_count_ = 2;
    } else {
        // Low-delay option. The two centers fold to DC at 200 Hz.
        // Between those centers rejection is weaker than the four-pole path.
        constexpr double control_hz = 1.e6 / FlightController::period_us;
        fixed_[0].coefficients = lowpass(settings.lowpass_hz, .707106781186548);
        fixed_[1].coefficients = notch(control_hz, 2.5);
        fixed_[2].coefficients = notch(2. * control_hz, 2.5);
        fixed_count_ = 3;
    }
    ready_ = true;
    return true;
}

SResult InertialSampler::observe(unsigned station, ShaftSpeed speed, Microseconds received) noexcept
{
    if (!ready_ || station >= F11_STATIONS)
        return S_CONFIG;
    if (!(speed.rpm >= 0. && speed.rpm <= 12000.))
        return S_BAD;
    auto& last = tachometers_[station];
    if (received - speed.sampled_us > settings_.max_rpm_age_us ||
        (timed_ && received - last_us_ >= 0x80000000u))
        return S_STALE;
    if (last.valid &&
        (received - last.received_us >= 0x80000000u || speed.sampled_us == last.speed.sampled_us ||
         speed.sampled_us - last.speed.sampled_us >= 0x80000000u))
        return S_STALE;
    last = {speed, received, true};
    expired_ &= ~(1u << station);
    return S_OK;
}

SResult InertialSampler::push(const ImuData& sample, InertialBlock& block) noexcept
{
    if (!ready_)
        return S_CONFIG;
    const auto elapsed = sample.us - last_us_;
    if (timed_ && (!elapsed || elapsed >= 0x80000000u))
        return S_STALE;
    last_us_ = sample.us;
    timed_ = true;
    if (fixed_[0].primed && elapsed != sample_period_us) {
        discard();
        return S_OVERRUN;
    }
    if (!usable(sample)) {
        discard();
        return S_BAD;
    }

    update_frequencies(sample.us);
    ImuData filtered{};
    if (!filter(sample, filtered)) {
        discard();
        return S_BAD;
    }
    report_.collected = used_ + 1;
    if (used_ < earlier_.size()) {
        earlier_[used_++] = filtered;
        return S_WAIT;
    }
    block = {earlier_, filtered};
    used_ = 0;
    return S_OK;
}

void InertialSampler::discard() noexcept
{
    used_ = 0;
    report_ = {};
    for (auto& section : filters_)
        section = {};
    for (auto& section : fixed_)
        section.primed = false;
}

void InertialSampler::reset() noexcept
{
    discard();
    tachometers_.fill({});
    expired_ = 0;
    ready_ = timed_ = false;
    last_us_ = 0;
}
} // namespace opentriplex
