// SPDX-License-Identifier: GPL-3.0-or-later
#include "RateSchedule.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
bool same_table(const OtRateTable& a, const OtRateTable& b) noexcept
{
    for (unsigned axis = 0; axis < 3u; ++axis) {
        const auto& x = a.axis[axis];
        const auto& y = b.axis[axis];
        if (x.kp != y.kp || x.ki != y.ki || x.kd != y.kd || x.kff != y.kff ||
            x.cutoff_hz != y.cutoff_hz)
            return false;
    }
    return true;
}

bool valid_table(const OtRateTable& table) noexcept
{
    for (const auto& gains : table.axis)
        if (!ot_rate_gains_valid(&gains))
            return false;
    return true;
}

bool valid_point(const RateOperatingPoint& x) noexcept
{
    using wing::ok;
    return ok(x.density_kg_m3, .7, 1.5) && ok(x.axial_mps, 0., 100.) &&
           ok(x.minimum_tilt_rad, 0., wing::half_pi) && ok(x.wing_support, -1., 2.) &&
           ok(x.roll_weight, 0., 1.) && ok(x.pitch_weight, 0., 1.) && ok(x.yaw_weight, 0., 1.);
}

OtRateGains coefficients(const OtRateSchedule& schedule, unsigned axis, double weight) noexcept
{
    // Interpolate the two adjacent tables only. std::lerp preserves the
    // exact endpoints and stays between them even for decreasing gains.
    const bool first = weight <= .5;
    const auto& low = (first ? schedule.rotor : schedule.transfer).axis[axis];
    const auto& high = (first ? schedule.transfer : schedule.wing).axis[axis];
    const double t = first ? 2. * weight : 2. * weight - 1.;
    return {std::lerp(low.kp, high.kp, t), std::lerp(low.ki, high.ki, t),
            std::lerp(low.kd, high.kd, t), std::lerp(low.kff, high.kff, t),
            std::lerp(low.cutoff_hz, high.cutoff_hz, t)};
}
} // namespace

bool valid_rate_schedule(const OtRateSchedule& s) noexcept
{
    if (s.start_pa == 0.)
        return s.full_pa == 0. && s.rise_per_s == 0. && s.fall_per_s == 0. &&
               same_table(s.rotor, {}) && same_table(s.transfer, {}) && same_table(s.wing, {});
    using wing::ok;
    return ok(s.start_pa, 100., 4900.) && ok(s.full_pa, s.start_pa + 100., 5000.) &&
           ok(s.rise_per_s, .1, 2.) && ok(s.fall_per_s, .1, 2.) && valid_table(s.rotor) &&
           valid_table(s.transfer) && valid_table(s.wing);
}

bool valid_rate_history(const OtRateHistory& h) noexcept
{
    if (!h.active)
        return same_rate_history(h, {});
    return h.active == 1u && wing::ok(h.weight[0], 0., 1.) && wing::ok(h.weight[1], 0., 1.) &&
           wing::ok(h.weight[2], 0., 1.);
}

bool same_rate_history(const OtRateHistory& a, const OtRateHistory& b) noexcept
{
    return a.active == b.active && a.frame == b.frame && a.weight[0] == b.weight[0] &&
           a.weight[1] == b.weight[1] && a.weight[2] == b.weight[2];
}

bool same_rate_schedule_report(const OtRateScheduleReport& a,
                               const OtRateScheduleReport& b) noexcept
{
    return a.flags == b.flags && same_rate_history(a.origin, b.origin) &&
           same_rate_history(a.issued, b.issued) && a.pressure_pa == b.pressure_pa &&
           a.pressure_fraction == b.pressure_fraction && a.tilt_fraction == b.tilt_fraction &&
           a.support_fraction == b.support_fraction && a.goal[0] == b.goal[0] &&
           a.goal[1] == b.goal[1] && a.goal[2] == b.goal[2] && same_table(a.gains, b.gains);
}

bool schedule_rates(const OtRateSchedule& schedule, const OtRateHistory& before,
                    const RateOperatingPoint& point, OtRateScheduleReport& report) noexcept
{
    if (!valid_rate_schedule(schedule) || !valid_rate_history(before))
        return false;
    if (schedule.start_pa == 0.) {
        if (before.active)
            return false;
        report = {};
        return true;
    }
    const uint32_t elapsed = point.frame - before.frame;
    if (!valid_point(point) || (before.active && (!elapsed || elapsed >= UINT32_C(0x80000000))))
        return false;

    // 局部通道掉帧不能丢掉共同原点。全局漏发也只允许下降一个步长。
    // A lane rejoining an intact publication inherits the same origin.
    // No missed releases earn extra increments in either direction.
    const bool skipped = before.active && elapsed > 1u;
    const bool held = point.hold || point.gap || skipped || point.repeated_readback;
    OtRateScheduleReport y{.flags = OT_RATE_SCHEDULE_ACTIVE, .origin = before};
    if (!before.active || skipped)
        y.flags |= OT_RATE_SCHEDULE_RESET;
    if (held)
        y.flags |= OT_RATE_SCHEDULE_HELD;
    if (point.repeated_readback)
        y.flags |= OT_RATE_SCHEDULE_REUSED_READBACK;
    y.issued.active = 1u;
    y.issued.frame = point.frame;

    // 动压、最小实测倾角、机翼承载必须同时具备。每根轴再受本轴权限约束。
    y.pressure_pa = .5 * point.density_kg_m3 * point.axial_mps * point.axial_mps;
    y.pressure_fraction = wing::ramp(y.pressure_pa, schedule.start_pa, schedule.full_pa);
    y.tilt_fraction = wing::ramp(point.minimum_tilt_rad, .95, 1.46);
    y.support_fraction = wing::ramp(point.wing_support, .55, .85);
    const double available = std::min({y.pressure_fraction, y.tilt_fraction, y.support_fraction});
    const double authority[3] = {point.roll_weight, point.pitch_weight, point.yaw_weight};
    const double rise = held ? 0. : schedule.rise_per_s * wing::dt;
    const double fall = schedule.fall_per_s * wing::dt;
    for (unsigned i = 0; i < 3u; ++i) {
        y.goal[i] = std::min(available, authority[i]);
        const double last = before.weight[i];
        if (before.active)
            y.issued.weight[i] = std::clamp(y.goal[i], last - fall, last + rise);
        else
            y.issued.weight[i] = held ? 0. : y.goal[i];
        y.gains.axis[i] = coefficients(schedule, i, y.issued.weight[i]);
    }
    if (!valid_rate_history(y.issued) || !valid_table(y.gains))
        return false;
    report = y;
    return true;
}
} // namespace opentriplex
