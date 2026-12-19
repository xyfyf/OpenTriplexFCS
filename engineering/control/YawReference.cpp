// SPDX-License-Identifier: GPL-3.0-or-later
#include "YawReference.hpp"
#include "wing_internal.h"

namespace opentriplex
{
namespace
{
using wing::bounded;
using wing::clamp;
using wing::ok;
using wing::pi;
constexpr double max_step = maximum_yaw_rate_rad_s * F11_DT;

bool valid(const YawDemand& d, const F11YawHistory& last)
{
    if (last.active > 1u || !bounded(last.yaw_rad, pi) || !ok(last.heading_blend, 0., 1.))
        return false;
    const uint32_t elapsed = d.frame - last.frame;
    if (last.active && (elapsed == 0u || elapsed >= UINT32_C(0x80000000)))
        return false;
    return bounded(d.course_rad, pi) && bounded(d.course_rate_rad_s, .09) &&
           bounded(d.rotor_crab_rad, .18) && bounded(d.rotor_crab_rate_rad_s, .024 + 1.e-12) &&
           bounded(d.wing_offset_rad, .50) && bounded(d.wing_rate_rad_s, maximum_yaw_rate_rad_s) &&
           ok(d.heading_blend, 0., 1.) && ok(d.heading_limit_rad, 0., pi);
}

double circle(double angle)
{
    // Validated offsets and differences keep |angle| at or below 2*pi.
    if (angle > pi)
        return angle - 2. * pi;
    if (angle < -pi)
        return angle + 2. * pi;
    return angle;
}

double blended_rate(const YawDemand& d, const F11YawHistory& last)
{
    if (d.fixed_heading)
        return d.course_rate_rad_s;

    // 对角度混合式作离散乘积求导。上一帧权重乘各支路角速度，
    // 本帧两支路的角差乘权重变化率。不能再叠加整段航向差分。
    // For psi = (1-w)R + wW use the old weight on the two branch rates
    // and the current separation on dw/dt. Both offsets share a tangent,
    // so there is no 2*pi jump when the tangent crosses south.
    const bool consecutive = last.active && d.frame - last.frame == 1u && !d.frame_gap;
    const double prior = consecutive ? last.heading_blend : d.heading_blend;
    const double rotor_rate = d.course_rate_rad_s + (consecutive ? d.rotor_crab_rate_rad_s : 0.);
    const double transfer = (d.heading_blend - prior) * (d.wing_offset_rad - d.rotor_crab_rad);
    return wing::mix(rotor_rate, d.wing_rate_rad_s, prior) + transfer / F11_DT;
}
} // namespace

bool yaw_reference(const YawDemand& d, F11YawHistory& history, YawReference& output) noexcept
{
    if (!valid(d, history))
        return false;
    const bool sector = d.heading_limit_rad > 0. && d.heading_limit_rad < pi;
    const double limit = sector ? d.heading_limit_rad : pi;
    const double offset =
        d.fixed_heading ? 0. : wing::mix(d.rotor_crab_rad, d.wing_offset_rad, d.heading_blend);
    const double goal = circle(d.course_rad + offset);
    YawReference command{};
    command.yaw_rad = clamp(goal, -limit, limit);
    command.heading_limited = command.yaw_rad != goal;
    command.rate_rad_s =
        clamp(blended_rate(d, history), -maximum_yaw_rate_rad_s, maximum_yaw_rate_rad_s);

    if (history.active) {
        // A tighter hard limit takes priority. Within a sector the
        // shortest circular path can pass through forbidden headings.
        // A gap earns no extra slew and provides no derivative sample.
        const double start = clamp(history.yaw_rad, -limit, limit);
        command.heading_limited |= start != history.yaw_rad;
        const double delta = command.yaw_rad - start;
        double travel = sector ? delta : circle(delta);
        // Match the attitude controller's positive half-turn convention.
        // Opposite signed zeros in atan2 must not split a triplex vote.
        if (!sector && fabs(travel) > pi - 1.e-12)
            travel = pi;
        if (fabs(travel) > max_step) {
            command.slew_limited = true;
            command.yaw_rad = circle(start + copysign(max_step, travel));
            // A slew-limited command follows the ramp, irrespective of
            // the unconstrained model rate or the sideslip damper.
            command.rate_rad_s = copysign(maximum_yaw_rate_rad_s, travel);
        }
    }
    if (sector) {
        command.yaw_rad = clamp(command.yaw_rad, -limit, limit);
        // Prevent the feed-forward alone from driving past either stop,
        // even on the frame that lands exactly on the boundary.
        const double allowed = clamp(command.rate_rad_s, (-limit - command.yaw_rad) / F11_DT,
                                     (limit - command.yaw_rad) / F11_DT);
        command.heading_limited |= allowed != command.rate_rad_s;
        command.rate_rad_s = allowed;
    }
    history = {1u, d.frame, command.yaw_rad, d.heading_blend};
    output = command;
    return true;
}
} // namespace opentriplex
