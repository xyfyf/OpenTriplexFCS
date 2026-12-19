// SPDX-License-Identifier: GPL-3.0-or-later
#include "AttitudeProfile.hpp"
#include "DiscreteBraking.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace opentriplex
{
namespace
{
using wing::dt;
constexpr double max_rate = 2. * wing::pi;
constexpr double angle_epsilon = 32. * std::numeric_limits<double>::epsilon();
constexpr double rate_epsilon = 32. * std::numeric_limits<double>::epsilon();

bool valid(const OtAttitudeProfile& state, const AttitudeProfileRequest& r) noexcept
{
    using wing::bounded;
    using wing::ok;
    return bounded(r.lower_rad, wing::pi) && bounded(r.upper_rad, wing::pi) &&
           r.lower_rad < r.upper_rad && ok(state.angle_rad, r.lower_rad, r.upper_rad) &&
           ok(r.target_rad, r.lower_rad, r.upper_rad) && bounded(r.target_rate_rad_s, max_rate) &&
           bounded(state.rate_rad_s, max_rate) && ok(r.positive_rate_rad_s, 1.e-6, max_rate) &&
           ok(r.negative_rate_rad_s, 1.e-6, max_rate) && ok(r.acceleration_rad_s2, 1.e-6, 1.e3);
}

// 刹停距离包括最后一个不足整步的梯形。连续公式 v²/(2a) 会低估余量。
// Integrate v, v-d, ... down to the last positive rate, then zero.
// This is the travel *after* publishing v, without the incoming half step.
bool stoppable(const OtAttitudeProfile& x, const AttitudeProfileRequest& r) noexcept
{
    if (!wing::ok(x.rate_rad_s, -r.negative_rate_rad_s, r.positive_rate_rad_s))
        return false;
    const double speed = std::abs(x.rate_rad_s);
    if (speed == 0.)
        return true;
    const double step = r.acceleration_rad_s2 * dt;
    const double frames = std::ceil(speed / step);
    const double stop = dt * (.5 * speed + (frames - 1.) * (speed - .5 * frames * step));
    const double room = x.rate_rad_s > 0. ? r.upper_rad - x.angle_rad : x.angle_rad - r.lower_rad;
    // Even an extremely small outward rate cannot be published at a stop.
    return room > 0. && stop <= room + angle_epsilon;
}

OtAttitudeProfile recover(const OtAttitudeProfile& x, const AttitudeProfileRequest& r) noexcept
{
    // 保护时立即撤销旧趋势。按本方向最大速率回到安全目标，不借用反向余度。
    // Protection can switch rate at the frame boundaries. Reserve enough
    // room at exit to resume ordinary braking even on the very next tick.
    const double error = r.target_rad - x.angle_rad;
    const double peak = error > 0. ? r.positive_rate_rad_s : r.negative_rate_rad_s;
    if (std::abs(error) <= dt * peak)
        return {r.target_rad, 0.};
    const double angle = x.angle_rad + std::copysign(dt * peak, error);
    const double remaining = std::abs(r.target_rad - angle);
    const double speed = std::min(peak, wing::stoppable_rate(remaining, r.acceleration_rad_s2));
    return {angle, std::copysign(speed, error)};
}

OtAttitudeProfile follow(const OtAttitudeProfile& x, const AttitudeProfileRequest& r) noexcept
{
    const double step = r.acceleration_rad_s2 * dt;
    const double slope =
        std::clamp(r.target_rate_rad_s, -r.negative_rate_rad_s, r.positive_rate_rad_s);
    // Close relative position in the moving target frame. The target
    // position already includes this frame's motion. Do not lead it twice.
    const double error = (r.target_rad - x.angle_rad) - .5 * dt * (x.rate_rad_s + slope);
    const OtAttitudeProfile joined{r.target_rad, slope};
    if (std::abs(error) <= angle_epsilon && std::abs(slope - x.rate_rad_s) <= step &&
        stoppable(joined, r))
        return joined;
    const double demand =
        slope + std::copysign(wing::stoppable_rate(std::abs(error), r.acceleration_rad_s2), error);

    // Keep distinct pitch-up and pitch-down limits, including when
    // decelerating or reversing. A zero crossing inside this frame
    // moves at most dt*|old rate|/2 before reversal, reserved by stoppable().
    const double middle = x.angle_rad + .5 * dt * x.rate_rad_s;
    const double up = std::min(r.positive_rate_rad_s,
                               wing::stoppable_rate(r.upper_rad - middle, r.acceleration_rad_s2));
    const double down = std::min(r.negative_rate_rad_s,
                                 wing::stoppable_rate(middle - r.lower_rad, r.acceleration_rad_s2));
    const double rate =
        std::clamp(std::clamp(demand, -down, up), x.rate_rad_s - step, x.rate_rad_s + step);
    const double angle = x.angle_rad + .5 * dt * (x.rate_rad_s + rate);
    // The final half-step can round onto the stop with a residual rate
    // of a few ulps. Finish the release if one step covers the old rate.
    if (std::abs(x.rate_rad_s) <= step + rate_epsilon &&
        ((angle >= r.upper_rad && rate > 0.) || (angle <= r.lower_rad && rate < 0.)))
        return {middle, 0.};
    return {angle, rate};
}
} // namespace

bool step_attitude_profile(OtAttitudeProfile& state, const AttitudeProfileRequest& r) noexcept
{
    if (!valid(state, r) || (!r.protect && !stoppable(state, r)))
        return false;
    auto next = r.protect ? recover(state, r) : follow(state, r);
    if (!wing::ok(next.angle_rad, r.lower_rad - angle_epsilon, r.upper_rad + angle_epsilon))
        return false;
    next.angle_rad = std::clamp(next.angle_rad, r.lower_rad, r.upper_rad);
    if (!stoppable(next, r))
        return false;
    state = next;
    return true;
}
} // namespace opentriplex
