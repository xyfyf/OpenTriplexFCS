// SPDX-License-Identifier: GPL-3.0-or-later
// 推力可达区间 / The same command box applies to all three nominal lanes.
#include "FlightInputs.hpp"
#include "ThrustBounds.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double maximum_n = 7000.;
constexpr double minimum_total_n = 1200.; // lower domain of the wing support model

bool bounded(double value) noexcept
{
    return value >= 0. && value <= maximum_n;
}
} // namespace

double thrust_upper_bound(const F11Actuators& previous, const F11ThrustLimits& limits,
                          unsigned station) noexcept
{
    const double cap = limits.active ? limits.upper_n[station] : maximum_n;
    return std::min(cap, previous.thrust[station] + F11_THRUST_STEP_N);
}

bool valid_thrust_bounds(const F11Actuators& previous, const F11ThrustLimits& limits) noexcept
{
    if (limits.active > 1u)
        return false;
    double total = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        if (!bounded(previous.thrust[i]) || !bounded(limits.upper_n[i]) ||
            (!limits.active && limits.upper_n[i] != 0.))
            return false;
        const double upper = thrust_upper_bound(previous, limits, i);
        if (upper < previous.thrust[i] - F11_THRUST_STEP_N)
            return false;
        total += upper;
    }
    return total >= minimum_total_n;
}

std::optional<ThrustTravel> thrust_travel(const StationValues& previous_n,
                                          const std::optional<ThrustLimits>& limits) noexcept
{
    F11Actuators previous{};
    std::copy(previous_n.begin(), previous_n.end(), previous.thrust);
    const auto ceiling = limits ? limits->encode() : F11ThrustLimits{};
    if (!valid_thrust_bounds(previous, ceiling))
        return std::nullopt;
    ThrustTravel result{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        result.lower[i] = std::max(0., previous_n[i] - F11_THRUST_STEP_N);
        result.upper[i] = thrust_upper_bound(previous, ceiling, i);
        result.minimum += result.lower[i];
        result.maximum += result.upper[i];
    }
    return result;
}

StationValues ThrustTravel::split(double total_n) const noexcept
{
    if (total_n <= minimum)
        return lower;
    if (total_n >= maximum)
        return upper;
    const double fraction = (total_n - minimum) / (maximum - minimum);
    StationValues result{};
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        result[i] = std::lerp(lower[i], upper[i], fraction);
    return result;
}

ThrustLimits ThrustLimits::uniform(double maximum) noexcept
{
    ThrustLimits result{};
    result.upper_n.fill(maximum);
    return result;
}

bool ThrustLimits::valid() const noexcept
{
    return std::all_of(upper_n.begin(), upper_n.end(), bounded);
}

bool ThrustLimits::reachable_from(const Actuators& previous) const noexcept
{
    if (!previous.valid_command())
        return false;
    F11Actuators raw{};
    std::copy(previous.thrust_newtons.begin(), previous.thrust_newtons.end(), raw.thrust);
    return valid_thrust_bounds(raw, encode());
}

unsigned ThrustLimits::exceeded_by(const Actuators& command) const noexcept
{
    unsigned mask = 0;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        if (!bounded(upper_n[i]) || !bounded(command.thrust_newtons[i]) ||
            command.thrust_newtons[i] > upper_n[i])
            mask |= 1u << i;
    return mask;
}

unsigned ThrustLimits::binding_at(const Actuators& command) const noexcept
{
    unsigned mask = 0;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        if (std::abs(command.thrust_newtons[i] - upper_n[i]) <= 1.e-8)
            mask |= 1u << i;
    return mask;
}

F11ThrustLimits ThrustLimits::encode() const noexcept
{
    F11ThrustLimits limits{.active = 1u};
    std::copy(upper_n.begin(), upper_n.end(), limits.upper_n);
    return limits;
}
} // namespace opentriplex
