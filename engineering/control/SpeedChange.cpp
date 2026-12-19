// SPDX-License-Identifier: GPL-3.0-or-later
// 先求当前加速度以最大加加速度回零时的地速，再决定加速或减速。
#include "SpeedChange.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double maximum = speed_change_acceleration_mps2;
constexpr double jerk = speed_change_jerk_mps3;

bool valid_speed(double speed)
{
    return speed >= 0. && speed <= 150.;
}

struct Motion {
    double speed, distance{};

    // Integrate linear acceleration exactly, including ramps that cross
    // zero acceleration. Distance retains the original forward direction.
    void integrate(double initial, double final, double seconds)
    {
        distance += seconds * (speed + seconds * (2. * initial + final) / 6.);
        speed += .5 * (initial + final) * seconds;
    }
};

void profile(double acceleration, double remaining, SpeedChange& result)
{
    if (remaining == 0.) {
        // The target is exactly where the present acceleration runs out.
        result.switch_acceleration_mps2 = acceleration;
        result.release_s = std::abs(acceleration) / jerk;
        return;
    }
    // Work in the direction from the release speed to the target. When
    // the initial acceleration opposes that direction, the first ramp
    // crosses zero and continues with the same jerk. This also covers
    // a target passed before the initial acceleration can be removed.
    const double direction = std::copysign(1., remaining);
    const double initial = direction * acceleration;
    const double aligned = std::max(0., initial);
    const double gap = std::abs(remaining);

    // The two ramp areas beyond free release sum to (p^2 - aligned^2)/J.
    // At saturation the remaining area belongs to a constant plateau.
    const double threshold = (maximum - aligned) * (maximum + aligned) / jerk;
    double peak = maximum;
    if (gap >= threshold) {
        result.steady_s = (gap - threshold) / maximum;
        result.ramp_s = (maximum - initial) / jerk;
    } else {
        peak = std::min(maximum, std::sqrt(aligned * aligned + jerk * gap));
        // Rationalize (peak-initial)/J for a short accelerating ramp.
        result.ramp_s = initial > 0. ? gap / (peak + initial) : (peak - initial) / jerk;
    }
    result.switch_acceleration_mps2 = direction * peak;
    result.release_s = peak / jerk;
}
} // namespace

std::optional<SpeedChange> speed_change(double from, double acceleration, double to) noexcept
{
    if (!valid_speed(from) || !valid_speed(to) || !(std::abs(acceleration) <= maximum))
        return std::nullopt;

    // Even the fastest possible release adds a*|a|/(2J) to the speed.
    // A reference that must cross zero or 150 cannot be repaired by
    // clamping an endpoint. The reached extremum is also needed by a
    // caller with a tighter speed envelope.
    const double gain = .5 * acceleration * std::abs(acceleration) / jerk;
    const double released = from + gain;
    if (!valid_speed(released) || (from == 0. && acceleration < 0.) ||
        (from == 150. && acceleration > 0.))
        return std::nullopt;

    SpeedChange result{};
    profile(acceleration, from == to ? -gain : to - released, result);
    const double change = result.switch_acceleration_mps2;
    result.duration_s = result.ramp_s + result.steady_s + result.release_s;
    result.peak_mps = std::max({from, to, released});
    result.minimum_mps = std::min({from, to, released});
    result.peak_acceleration_mps2 = std::max(std::abs(acceleration), std::abs(change));

    Motion motion{from};
    motion.integrate(acceleration, change, result.ramp_s);
    motion.integrate(change, change, result.steady_s);
    motion.integrate(change, 0., result.release_s);
    if (!(std::abs(motion.speed - to) <= 1.e-10 && motion.distance >= 0. &&
          motion.distance <= result.peak_mps * result.duration_s + 1.e-9))
        return std::nullopt;
    result.distance_m = motion.distance;
    return result;
}
} // namespace opentriplex

namespace wing
{
void release_acceleration(double& speed, double& acceleration) noexcept
{
    constexpr double jerk = opentriplex::speed_change_jerk_mps3;
    const double step = jerk * dt;
    // If the final release is shorter than one tick, integrate only
    // the ramp. The remaining time is spent at zero acceleration.
    if (std::abs(acceleration) <= step) {
        speed = opentriplex::released_speed(speed, acceleration);
        acceleration = 0.;
        return;
    }
    const double next = acceleration - std::copysign(step, acceleration);
    speed += .5 * (acceleration + next) * dt;
    acceleration = next;
}
} // namespace wing
