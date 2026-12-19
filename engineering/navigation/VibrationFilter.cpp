// SPDX-License-Identifier: GPL-3.0-or-later
// 转速跟踪陷波器 / Track measured rotor harmonics at the IMU sample rate.
#include "InertialSampler.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>

namespace opentriplex
{
namespace
{
constexpr double sample_seconds = 1.e-6 * InertialSampler::sample_period_us;
constexpr double radians_per_hz = 2. * std::numbers::pi * sample_seconds;

bool overlaps(const std::array<double, notch_count>& targets, unsigned before, double hz,
              double quality) noexcept
{
    // Do not cascade six identical sections when six rotors turn together.
    // Earlier slots win, so fundamentals precede their harmonics.
    for (unsigned i = 0; i < before; ++i) {
        const double center = targets[i];
        if (center > 0. && std::abs(hz - center) <= .5 * std::min(hz, center) / quality)
            return true;
    }
    return false;
}
} // namespace

bool VibrationSettings::valid() const noexcept
{
    return (filter == InertialFilter::FourPole ||
            filter == InertialFilter::TwoPoleWithFoldNotches) &&
           orders[0] <= 12 && orders[1] <= 12 && (!orders[0] || orders[0] != orders[1]) &&
           quality >= 2. && quality <= 20. && lowpass_hz >= 20. && lowpass_hz <= 85. &&
           tracking_hz_s >= 10. && tracking_hz_s <= 1500. && max_rpm_age_us >= 1000u &&
           max_rpm_age_us <= 250000u;
}

InertialSampler::Coefficients InertialSampler::lowpass(double hz, double quality) noexcept
{
    const double angle = hz * radians_per_hz;
    const double c = std::cos(angle), damping = std::sin(angle) / (2. * quality);
    const double scale = 1. / (1. + damping);
    const double b0 = .5 * (1. - c) * scale;
    return {b0, 2. * b0, b0, -2. * c * scale, (1. - damping) * scale};
}

InertialSampler::Coefficients InertialSampler::notch(double hz, double quality) noexcept
{
    const double angle = hz * radians_per_hz;
    const double c = std::cos(angle), damping = std::sin(angle) / (2. * quality);
    const double scale = 1. / (1. + damping);
    const double middle = -2. * c * scale;
    return {scale, middle, scale, middle, (1. - damping) * scale};
}

void InertialSampler::Biquad::filter(Channels& values, double depth) noexcept
{
    // Direct form I retains real input/output histories across retuning.
    // Initialize at a steady input to avoid interpreting gravity as a step.
    if (!primed) {
        x1 = x2 = y1 = y2 = values;
        primed = true;
        return;
    }
    const auto& c = coefficients;
    for (unsigned i = 0; i < values.size(); ++i) {
        const double input = values[i];
        const double filtered =
            c.b0 * input + c.b1 * x1[i] + c.b2 * x2[i] - c.a1 * y1[i] - c.a2 * y2[i];
        x2[i] = x1[i];
        x1[i] = input;
        y2[i] = y1[i];
        y1[i] = filtered;
        values[i] = input + depth * (filtered - input);
    }
}

void InertialSampler::retune(Notch& filter, double target) const noexcept
{
    // A sudden large RPM jump first removes the old notch. Never sweep
    // an active deep notch through unrelated frequencies to catch up.
    const double error = target - filter.center_hz;
    const bool reacquire = std::abs(error) > filter.center_hz / settings_.quality;
    if (target == 0. || (filter.depth && reacquire)) {
        if (filter.depth && --filter.depth == 0)
            filter = {};
        return;
    }

    const double step = settings_.tracking_hz_s * sample_seconds;
    const double center = filter.depth ? filter.center_hz + std::clamp(error, -step, step) : target;
    if (center != filter.center_hz) {
        filter.section.coefficients = notch(center, settings_.quality);
        filter.center_hz = center;
    }
    if (filter.depth < fade_samples)
        ++filter.depth;
}

void InertialSampler::update_frequencies(Microseconds now) noexcept
{
    report_ = {.last_us = now};
    std::array<double, notch_count> targets{};
    for (unsigned station = 0; station < F11_STATIONS; ++station) {
        auto& tach = tachometers_[station];
        if (!tach.valid || now - tach.received_us >= 0x80000000u)
            continue;
        // Retire expired samples even if the microsecond clock wraps again.
        if (now - tach.speed.sampled_us > settings_.max_rpm_age_us) {
            expired_ |= 1u << station;
            tach.valid = false;
        } else
            report_.current_stations |= 1u << station;
    }
    report_.expired_stations = expired_;
    for (unsigned slot = 0; slot < notch_count; ++slot) {
        const unsigned station = slot % F11_STATIONS;
        const unsigned order = settings_.orders[slot / F11_STATIONS];
        const unsigned mask = 1u << slot;
        const double hz = tachometers_[station].speed.rpm * order / 60.;
        if (!(report_.current_stations & (1u << station)) || hz < min_notch_hz || hz > max_notch_hz)
            report_.disabled_orders |= mask;
        else if (overlaps(targets, slot, hz, settings_.quality))
            report_.merged_orders |= mask;
        else
            targets[slot] = hz;

        auto& section = filters_[slot];
        const unsigned prior = section.depth;
        retune(section, targets[slot]);
        report_.center_hz[slot] = section.center_hz;
        report_.depth[slot] = static_cast<double>(section.depth) / fade_samples;
        if (section.depth < prior)
            report_.fading_orders |= mask;
        else if (section.depth)
            report_.tracking_orders |= mask;
    }
}

bool InertialSampler::filter(const ImuData& raw, ImuData& result) noexcept
{
    Channels values{};
    for (unsigned axis = 0; axis < 3; ++axis) {
        values[axis] = raw.a[axis];
        values[axis + 3] = raw.w[axis];
    }
    for (unsigned i = 0; i < notch_count; ++i)
        if (filters_[i].depth)
            filters_[i].section.filter(values, report_.depth[i]);
    for (unsigned i = 0; i < fixed_count_; ++i)
        fixed_[i].filter(values, 1.);

    result = raw;
    for (unsigned axis = 0; axis < 3; ++axis) {
        if (!(std::abs(values[axis]) <= 40. && std::abs(values[axis + 3]) <= 8.))
            return false;
        result.a[axis] = static_cast<float>(values[axis]);
        result.w[axis] = static_cast<float>(values[axis + 3]);
    }
    return true;
}
std::optional<FrequencyResponse> InertialSampler::response(double hz) const noexcept
{
    if (!ready_ || !(hz >= 0. && hz <= .5 / sample_seconds))
        return std::nullopt;

    // Evaluate H and -d(arg H)/d(omega) without numerical differentiation.
    // For a fading section H = ((1-depth)*D + depth*N)/D.
    using Complex = std::complex<double>;
    const Complex z = std::polar(1., -radians_per_hz * hz);
    const Complex z2 = z * z;
    Complex response{1., 0.};
    double delay_samples = 0.;
    const auto section = [&](const Coefficients& c, double depth) {
        const double b0 = (1. - depth) + depth * c.b0;
        const double b1 = (1. - depth) * c.a1 + depth * c.b1;
        const double b2 = (1. - depth) * c.a2 + depth * c.b2;
        const Complex numerator = b0 + b1 * z + b2 * z2;
        const Complex denominator = 1. + c.a1 * z + c.a2 * z2;
        if (std::abs(numerator) < 1.e-12)
            return false;
        response *= numerator / denominator;
        delay_samples += std::real((b1 * z + 2. * b2 * z2) / numerator -
                                   (c.a1 * z + 2. * c.a2 * z2) / denominator);
        return true;
    };
    for (unsigned i = 0; i < notch_count; ++i)
        if (filters_[i].depth && !section(filters_[i].section.coefficients, report_.depth[i]))
            return FrequencyResponse{};
    for (unsigned i = 0; i < fixed_count_; ++i)
        if (!section(fixed_[i].coefficients, 1.))
            return FrequencyResponse{};
    const double amplitude = std::abs(response);
    if (amplitude < 1.e-9)
        return FrequencyResponse{.gain = amplitude};
    return FrequencyResponse{.gain = amplitude,
                             .phase_rad = std::arg(response),
                             .group_delay_us = delay_samples * sample_period_us,
                             .phase_defined = true};
}
} // namespace opentriplex
