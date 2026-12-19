// SPDX-License-Identifier: GPL-3.0-or-later
// 航线高度与选速协调 / Vertical navigation owns a spatial curve, while
// the speed controller owns the rate at which that curve is traversed.
#include "PathRetiming.hpp"
#include "modes.h"
#include "wing_internal.h"
#include <algorithm>

namespace wing
{
namespace
{
OtLeg leg(const OtSetpoint& x) noexcept
{
    const auto& v = x.profile;
    return {.path = {.kind = OT_LINE},
            .length = std::max(2., v.end_m),
            .initial_h = v.initial_m,
            .final_h = v.final_m,
            .climb_start = v.start_m,
            .climb_end = v.end_m};
}
} // namespace

bool has_profile(const OtSetpoint& x) noexcept
{
    const auto& v = x.profile;
    return v.initial_m != 0. || v.final_m != 0. || v.start_m != 0. || v.end_m != 0.;
}

bool profile_at(const OtSetpoint& x, double speed, double acceleration,
                opentriplex::VerticalPathReport& out) noexcept
{
    return x.phase == OT_ENROUTE && x.request.intent == OT_CRUISE &&
           x.profile.initial_m != x.profile.final_m &&
           opentriplex::vertical_path(leg(x), x.progress, speed, acceleration, out);
}

bool matches_profile(const OtSetpoint& x) noexcept
{
    if (!has_profile(x))
        return true;
    opentriplex::VerticalPathReport y{};
    return profile_at(x, x.speed, x.acceleration, y) && y.within_limits() &&
           y.height_m == x.altitude && y.climb_mps == x.climb &&
           y.climb_accel_mps2 == x.climb_accel;
}

bool speed_admissible(const OtSetpoint& x, double goal, double max_acceleration) noexcept
{
    if (!has_profile(x) || goal == x.speed)
        return true;
    // Check both ends. A slow selection also has to rejoin the planned
    // speed under the same acceleration bound. Do not invalidate an
    // otherwise legal constant-speed leg when there is no such margin.
    const double ceiling = opentriplex::vertical_speed_ceiling(leg(x), max_acceleration);
    return std::max(goal, x.speed) <= ceiling + 1.e-10;
}

bool retime(OtSetpoint& x) noexcept
{
    if (!has_profile(x))
        return true;
    opentriplex::VerticalPathReport y{};
    if (!profile_at(x, x.speed, x.acceleration, y) || !y.within_limits())
        return false;
    x.altitude = y.height_m;
    x.climb = y.climb_mps;
    x.climb_accel = y.climb_accel_mps2;
    return true;
}

opentriplex::VerticalPathReport published_profile(const OtSetpoint& x, unsigned axes) noexcept
{
    opentriplex::VerticalPathReport report{};
    if (has_profile(x) && !(axes & OT_VERTICAL_AXIS))
        static_cast<void>(profile_at(x, x.speed, x.acceleration, report));
    return report;
}
} // namespace wing
