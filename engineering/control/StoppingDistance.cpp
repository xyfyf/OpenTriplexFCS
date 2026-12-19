// SPDX-License-Identifier: GPL-3.0-or-later
// Integrate a bounded jerk ramp, optional plateau and final release
// analytically. No time stepping, vehicle model or trajectory sampling.
#include "FinalApproach.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
struct Segment {
    double speed, braking, distance{};

    void advance(double seconds, double jerk) noexcept
    {
        distance += seconds * (speed - seconds * (.5 * braking + seconds * jerk / 6.));
        speed -= seconds * (braking + .5 * seconds * jerk);
        braking += jerk * seconds;
    }
};

bool configured(const OtApproachLimits& limits) noexcept
{
    return limits.deceleration_mps2 >= .60 && limits.deceleration_mps2 <= 1.20 &&
           limits.jerk_mps3 >= .20 && limits.jerk_mps3 <= .60 && limits.response_s >= 0. &&
           limits.response_s <= 2. && limits.speed_margin_mps >= 0. &&
           limits.speed_margin_mps <= 8.;
}
} // namespace

bool valid_approach(const OtApproachLimits& limits, double speed) noexcept
{
    return configured(limits) && speed >= 40. && speed <= 75. &&
           speed + limits.speed_margin_mps <= 80.;
}

std::optional<StoppingDistance> stopping_distance(const OtApproachLimits& limits, double speed,
                                                  double braking) noexcept
{
    if (!configured(limits) || !(speed >= 0. && speed <= 150.) ||
        !(braking >= 0. && braking <= limits.deceleration_mps2))
        return std::nullopt;
    const double jerk = limits.jerk_mps3;
    const double release_loss = .5 * braking * braking / jerk;
    if (speed + 1.e-11 < release_loss)
        return std::nullopt;
    if (speed == 0.)
        return braking == 0. ? std::optional{StoppingDistance{}} : std::nullopt;

    // Increasing from b to B loses (B² - b²)/(2J) in speed. Returning
    // from B to zero loses B²/(2J). Their sum determines the triangular
    // peak. Any remaining speed is shed at the configured plateau.
    const double triangle = std::sqrt(jerk * speed + .5 * braking * braking);
    const double peak = std::clamp(triangle, braking, limits.deceleration_mps2);
    const double loss = peak * peak / jerk - release_loss;
    StoppingDistance stop{.increase_s = (peak - braking) / jerk,
                          .steady_s = std::max(0., speed - loss) / peak,
                          .release_s = peak / jerk,
                          .peak_mps2 = peak};
    Segment segment{speed, braking};
    segment.advance(stop.increase_s, jerk);
    segment.advance(stop.steady_s, 0.);
    segment.advance(stop.release_s, -jerk);
    if (std::abs(segment.speed) > 1.e-8 || std::abs(segment.braking) > 1.e-9 ||
        !(segment.distance >= 0. && segment.distance <= 20000.))
        return std::nullopt;

    stop.motion_m = segment.distance;
    stop.response_m = limits.response_s * speed;
    stop.total_m = stop.motion_m + stop.response_m;
    return stop;
}
} // namespace opentriplex
