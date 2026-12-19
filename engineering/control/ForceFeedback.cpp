// SPDX-License-Identifier: GPL-3.0-or-later
// 沿迹、升力与俯仰的抗饱和 / Signed control authority at the issued split.
#include "ForceFeedback.hpp"
#include "ThrustBounds.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double rounding_n = 1.e-7;
constexpr double force_deadband_n = 150.;
constexpr double pitch_deadband_nm = 150.;

bool valid(const F11IntegralValues& v) noexcept
{
    return std::abs(v.speed_mps2) <= .75 && std::abs(v.height_mps2) <= 1. &&
           std::abs(v.power_w_kg) <= 30. && std::abs(v.balance_mps) <= .75;
}

bool outside(const OtAxisForce& axis) noexcept
{
    return axis.requested_n < axis.lower_n - rounding_n ||
           axis.requested_n > axis.upper_n + rounding_n;
}

bool same_axis(const OtAxisForce& a, const OtAxisForce& b) noexcept
{
    return a.requested_n == b.requested_n && a.issued_n == b.issued_n &&
           a.residual_n == b.residual_n && a.lower_n == b.lower_n && a.upper_n == b.upper_n;
}

struct Interval {
    double low{}, high{};
};

Interval unrestricted(const StationValues& projection, const ThrustTravel& travel) noexcept
{
    Interval range{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double a = travel.lower[i] * projection[i];
        const double b = travel.upper[i] * projection[i];
        range.low += std::min(a, b);
        range.high += std::max(a, b);
    }
    return range;
}

OtAxisForce axis_force(double demand, double issued, Interval bounds) noexcept
{
    return {demand, issued, demand - issued, bounds.low, bounds.high};
}

// A motor can trade vertical support for forward force. Do not combine
// the two optimistic endpoints into a supposedly feasible command.
std::optional<OtForceReport> resolve(const F11ForceTrial& x, const ForceObservation& m) noexcept
{
    const auto travel = thrust_travel(m.previous_n, m.limits);
    const auto axes = propulsion_axes(m.attitude, m.measured_tilt_rad, x.course_rad);
    if (!travel || !axes)
        return std::nullopt;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        if (!(m.issued_n[i] >= travel->lower[i] - rounding_n &&
              m.issued_n[i] <= travel->upper[i] + rounding_n))
            return std::nullopt;
    const auto actual = resolve_thrust(*axes, m.issued_n);
    if (!actual)
        return std::nullopt;

    OtForceReport r{
        .flags = OT_FORCE_ACTIVE, .course_rad = x.course_rad, .minimum_up_n = x.minimum_up_n};
    auto up = unrestricted(axes->up, *travel);
    auto along = unrestricted(axes->along, *travel);
    if (up.high < x.minimum_up_n) {
        r.flags |= OT_FORCE_FLOOR_IMPOSSIBLE;
    } else if (up.low < x.minimum_up_n) {
        const auto window =
            force_window(axes->along, axes->up, m.previous_n, m.limits, x.minimum_up_n);
        if (!window || window->lower_n > window->upper_n + rounding_n)
            return std::nullopt;
        along = {window->lower_n, std::max(window->lower_n, window->upper_n)};
        up.low = x.minimum_up_n;
    }
    r.up = axis_force(x.up_n, actual->up_n, up);
    r.along = axis_force(x.along_n, actual->along_n, along);
    if (r.up.issued_n + rounding_n < x.minimum_up_n)
        r.flags |= OT_FORCE_FLOOR_MISSED;
    if (std::abs(r.along.residual_n) > force_deadband_n)
        r.flags |= OT_FORCE_ALONG_MISSED;
    if (std::abs(r.up.residual_n) > force_deadband_n)
        r.flags |= OT_FORCE_UP_MISSED;
    if (outside(r.along))
        r.flags |= OT_FORCE_ALONG_OUTSIDE;
    if (outside(r.up))
        r.flags |= OT_FORCE_UP_OUTSIDE;
    return r;
}

struct BlockedDirections {
    bool increase{}, decrease{};
};

// Preserve decay and unwind. If a large correcting step would cross
// zero into the other blocked half-line, retain only the part up to zero.
double constrained(double start, double candidate, BlockedDirections stop, unsigned bit,
                   unsigned& blocked) noexcept
{
    double value = candidate;
    if (stop.increase && candidate > start)
        value = std::min(candidate, std::max(0., start));
    if (stop.decrease && candidate < start)
        value = std::max(candidate, std::min(0., start));
    if (value != candidate)
        blocked |= bit;
    return value;
}
} // namespace

std::optional<ForceDecision> force_feedback(const F11ForceTrial& trial,
                                            const ForceObservation& observation) noexcept
{
    if (trial.active != 1u ||
        !(std::abs(trial.along_n) <= 100000. && std::abs(trial.up_n) <= 100000. &&
          trial.minimum_up_n >= 0. && trial.minimum_up_n <= 100000. &&
          std::abs(observation.pitch_shortfall_nm) <= 1.e6) ||
        !valid(trial.retained) || !valid(trial.proposed))
        return std::nullopt;
    const auto report = resolve(trial, observation);
    if (!report)
        return std::nullopt;
    ForceDecision result{.report = *report};
    const auto& r = result.report;
    const bool priority = r.flags & OT_FORCE_FLOOR_MISSED;
    const BlockedDirections forward{priority || r.along.residual_n > force_deadband_n,
                                    r.along.residual_n < -force_deadband_n};
    const BlockedDirections up{r.up.residual_n > force_deadband_n,
                               priority || r.up.residual_n < -force_deadband_n};
    const BlockedDirections pitch{observation.pitch_shortfall_nm > pitch_deadband_nm,
                                  observation.pitch_shortfall_nm < -pitch_deadband_nm};
    const auto& a = trial.retained;
    const auto& b = trial.proposed;
    auto& y = result.accepted;
    auto& blocked = result.report.blocked;
    y.speed_mps2 = constrained(a.speed_mps2, b.speed_mps2, forward, OT_BLOCK_SPEED, blocked);
    y.height_mps2 = constrained(a.height_mps2, b.height_mps2, up, OT_BLOCK_HEIGHT, blocked);
    y.power_w_kg = constrained(a.power_w_kg, b.power_w_kg, forward, OT_BLOCK_POWER, blocked);
    // In wing-borne flight the lift controller acts through pitch. An
    // absence of vertical rotor authority is not a loss of elevator authority.
    y.balance_mps = constrained(a.balance_mps, b.balance_mps, pitch, OT_BLOCK_BALANCE, blocked);
    return result;
}

bool same_force_report(const OtForceReport& a, const OtForceReport& b) noexcept
{
    return a.flags == b.flags && a.blocked == b.blocked && a.course_rad == b.course_rad &&
           a.minimum_up_n == b.minimum_up_n && same_axis(a.along, b.along) && same_axis(a.up, b.up);
}
} // namespace opentriplex
