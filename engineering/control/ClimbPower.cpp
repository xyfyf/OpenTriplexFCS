// SPDX-License-Identifier: GPL-3.0-or-later
// 满足空速变化所需功率后，还有多少可用于爬升？
#include "ClimbPower.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double climb_limit = 3.5;
constexpr unsigned known = OT_CLIMB_POWER_ACTIVE | OT_CLIMB_POWER_UNAVAILABLE |
                           OT_CLIMB_POWER_LOW_LIFT | OT_CLIMB_POWER_BELOW_LEVEL |
                           OT_CLIMB_POWER_ABOVE_LEVEL | OT_CLIMB_POWER_LIMITED;

bool valid(const ClimbRequest& x) noexcept
{
    return valid_power_path(x.path) && x.path.status != OT_PATH_POWER_OFF &&
           wing::ok(x.mass_kg, 1600., 3000.) && wing::ok(x.density_kg_m3, .7, 1.5) &&
           wing::bounded(x.bank_rad, .70) && wing::bounded(x.wind_down_mps, 30.) &&
           wing::bounded(x.tas_rate_mps2, 8.) && wing::bounded(x.requested_mps, climb_limit);
}

void supply(const ClimbRequest& x, const PowerEnvelope& budget, OtClimbPower& y) noexcept
{
    y.minimum_tas_mps = budget.minimum_tas_mps;
    y.lift_ratio = budget.lift_ratio;
    if (!budget.lift_available) {
        y.flags |= OT_CLIMB_POWER_LOW_LIFT;
        return;
    }
    y.drag_n = budget.drag_n;
    y.minimum_excess_w = budget.minimum_excess_w;
    y.maximum_excess_w = budget.maximum_excess_w;
    y.kinetic_w = budget.kinetic_w;
    // NED wind is positive down. Power is relative to the air mass,
    // while the managed altitude target is relative to local ground.
    y.minimum_ground_climb_mps = budget.minimum_climb_mps - x.wind_down_mps;
    y.maximum_ground_climb_mps = budget.maximum_climb_mps - x.wind_down_mps;
    y.ceiling_mps = std::clamp(y.maximum_ground_climb_mps, 0., climb_limit);
    if (y.maximum_ground_climb_mps < 0.)
        y.flags |= OT_CLIMB_POWER_BELOW_LEVEL;
    if (y.minimum_ground_climb_mps > 0.)
        y.flags |= OT_CLIMB_POWER_ABOVE_LEVEL;
}
} // namespace

bool at_climb_ceiling(const OtClimbPower& report, double feed_mps2) noexcept
{
    return report.flags &&
           report.permitted_mps + F11_DT * std::max(0., feed_mps2) >= report.ceiling_mps;
}

bool power_governs_climb(unsigned mode, unsigned flags, double blend,
                         bool overspeed_recovery) noexcept
{
    // An overspeed recovery can legitimately require a nose-up command.
    // The ordinary climb scheduler may never suppress that protection.
    // OT_OVERSPEED also means an excessive reference was clipped.
    // Only measured or latched overspeed is a recovery maneuver.
    return mode == OT_WING && blend >= .90 && !overspeed_recovery &&
           !(flags & (OT_RETURN_LATCH | OT_NO_AUTHORITY | OT_FRAME_GAP));
}

bool same_climb_power(const OtClimbPower& a, const OtClimbPower& b) noexcept
{
    return same_power_path(a.path, b.path) && a.flags == b.flags &&
           a.tas_rate_mps2 == b.tas_rate_mps2 && a.minimum_tas_mps == b.minimum_tas_mps &&
           a.lift_ratio == b.lift_ratio && a.drag_n == b.drag_n &&
           a.minimum_excess_w == b.minimum_excess_w && a.maximum_excess_w == b.maximum_excess_w &&
           a.kinetic_w == b.kinetic_w && a.minimum_ground_climb_mps == b.minimum_ground_climb_mps &&
           a.maximum_ground_climb_mps == b.maximum_ground_climb_mps &&
           a.requested_mps == b.requested_mps && a.ceiling_mps == b.ceiling_mps &&
           a.permitted_mps == b.permitted_mps;
}

bool valid_climb_power(const OtClimbPower& y) noexcept
{
    if (!y.flags)
        return same_climb_power(y, {});
    const bool usable = y.path.status == OT_PATH_POWER_USABLE;
    const bool lift_low = y.flags & OT_CLIMB_POWER_LOW_LIFT;
    if (!(y.flags & OT_CLIMB_POWER_ACTIVE) || (y.flags & ~known) || !valid_power_path(y.path) ||
        y.path.status == OT_PATH_POWER_OFF ||
        bool(y.flags & OT_CLIMB_POWER_UNAVAILABLE) == usable ||
        !wing::bounded(y.tas_rate_mps2, 8.) || !wing::bounded(y.requested_mps, climb_limit) ||
        !wing::ok(y.ceiling_mps, 0., climb_limit) ||
        y.permitted_mps != std::min(y.requested_mps, y.ceiling_mps) ||
        bool(y.flags & OT_CLIMB_POWER_LIMITED) != (y.permitted_mps < y.requested_mps) ||
        !wing::ok(y.minimum_tas_mps, 0., 200.) || !wing::ok(y.lift_ratio, 0., 30.) ||
        (!usable && (lift_low || y.minimum_tas_mps != 0. || y.lift_ratio != 0.)) ||
        (usable && (y.minimum_tas_mps == 0. || y.lift_ratio == 0. ||
                    lift_low != (y.path.tas_mps < y.minimum_tas_mps))))
        return false;
    if (!usable || lift_low)
        return !(y.flags & (OT_CLIMB_POWER_BELOW_LEVEL | OT_CLIMB_POWER_ABOVE_LEVEL)) &&
               y.ceiling_mps == 0. && y.drag_n == 0. && y.minimum_excess_w == 0. &&
               y.maximum_excess_w == 0. && y.kinetic_w == 0. && y.minimum_ground_climb_mps == 0. &&
               y.maximum_ground_climb_mps == 0.;
    return wing::ok(y.drag_n, 0., 100000.) && std::isfinite(y.minimum_excess_w) &&
           std::isfinite(y.maximum_excess_w) && y.minimum_excess_w <= y.maximum_excess_w &&
           std::isfinite(y.kinetic_w) && std::isfinite(y.minimum_ground_climb_mps) &&
           std::isfinite(y.maximum_ground_climb_mps) &&
           y.minimum_ground_climb_mps <= y.maximum_ground_climb_mps &&
           bool(y.flags & OT_CLIMB_POWER_BELOW_LEVEL) == (y.maximum_ground_climb_mps < 0.) &&
           bool(y.flags & OT_CLIMB_POWER_ABOVE_LEVEL) == (y.minimum_ground_climb_mps > 0.) &&
           y.ceiling_mps == std::clamp(y.maximum_ground_climb_mps, 0., climb_limit);
}

std::optional<OtClimbPower> limit_climb(const ClimbRequest& x) noexcept
{
    if (!valid(x))
        return std::nullopt;
    OtClimbPower y{.path = x.path,
                   .flags = OT_CLIMB_POWER_ACTIVE,
                   .tas_rate_mps2 = x.tas_rate_mps2,
                   .requested_mps = x.requested_mps};
    if (x.path.status != OT_PATH_POWER_USABLE)
        y.flags |= OT_CLIMB_POWER_UNAVAILABLE;
    else {
        const auto budget = power_envelope({.mass_kg = x.mass_kg,
                                            .density_kg_m3 = x.density_kg_m3,
                                            .tas_mps = x.path.tas_mps,
                                            .bank_rad = x.bank_rad,
                                            .minimum_air_force_n = x.path.minimum_air_force_n,
                                            .maximum_air_force_n = x.path.maximum_air_force_n,
                                            .tas_rate_mps2 = x.tas_rate_mps2,
                                            .axial_fraction = x.path.axial_fraction});
        if (!budget)
            return std::nullopt;
        supply(x, *budget, y);
    }
    y.permitted_mps = std::min(y.requested_mps, y.ceiling_mps);
    if (y.permitted_mps < y.requested_mps)
        y.flags |= OT_CLIMB_POWER_LIMITED;
    if (!valid_climb_power(y))
        return std::nullopt;
    return y;
}

bool review_climb_power(const F11Sense& sample, const F11Actuators& previous,
                        const F11ThrustLimits& limits, double floor_fraction, unsigned mode,
                        unsigned flags, double blend, double bank_rad, double tas_rate_mps2,
                        const OtEnergyProtection& guard, const OtClimbPower& report) noexcept
{
    if (!valid_climb_power(report))
        return false;
    const bool recovery = !guard.history.active && (flags & OT_OVERSPEED);
    if (floor_fraction == 0. || !power_governs_climb(mode, flags, blend, recovery))
        return !report.flags;
    constexpr unsigned shortage = OT_CLIMB_POWER_LIMITED | OT_CLIMB_POWER_UNAVAILABLE |
                                  OT_CLIMB_POWER_LOW_LIFT | OT_CLIMB_POWER_BELOW_LEVEL;
    if (!report.flags || !guard.history.active ||
        ((report.flags & shortage) && !(flags & OT_POWER_LIMIT)) ||
        ((report.flags & OT_CLIMB_POWER_LIMITED) && !(flags & OT_CLIMB_LIMIT)) ||
        report.permitted_mps != guard.requested_mps || guard.permitted_mps > report.ceiling_mps)
        return false;
    const auto path = power_path(sample, previous, limits, floor_fraction);
    if (!path)
        return false;
    const auto rebuilt = limit_climb({.path = *path,
                                      .mass_kg = sample.mass,
                                      .density_kg_m3 = sample.density,
                                      .bank_rad = bank_rad,
                                      .wind_down_mps = sample.wind[2],
                                      .tas_rate_mps2 = tas_rate_mps2,
                                      .requested_mps = report.requested_mps});
    return rebuilt && same_climb_power(*rebuilt, report);
}
} // namespace opentriplex
