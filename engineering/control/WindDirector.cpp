// SPDX-License-Identifier: GPL-3.0-or-later
// 定速巡航的风修正 / Maintain a feasible track without a speed step.
#include "WindDirector.hpp"
#include "WindTriangle.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace wing
{
namespace
{
constexpr double acceleration_limit = 1.2, jerk_limit = .6;
constexpr unsigned no_interval = static_cast<unsigned>(opentriplex::WindLimit::NoSpeedInterval);

bool orbit(const OtSetpoint& route)
{
    return route.phase == OT_LOITER && route.request.path.kind == OT_ORBIT;
}

// Reserve rejoin distance before the next turn or braking point. This
// uses the entire authorized speed range, so the guard cannot shrink as
// the controller slows down. A terminal orbit has no upcoming gate.
bool room_to_rejoin(const OtModeInput& x, const OtSetpoint& route)
{
    if (orbit(route))
        return true;
    const double max_speed = std::min(75., route.speed + x.wind_speed_margin_mps);
    const double recovery = std::max(16., x.wind_speed_margin_mps / acceleration_limit + 6.);
    return x.distance_to_gate > max_speed * recovery;
}

opentriplex::WindRequest request(const OtModeInput& x, const OtTrack& track,
                                 const OtSetpoint& route)
{
    const double margin = x.wind_speed_margin_mps;
    double high = std::min(75., route.speed + margin);
    // The measured ground speed still drives the lateral guidance law.
    // This is only the speed cap for the steady, planned circle.
    if (orbit(route)) {
        const double radius = std::abs(route.request.path.radius);
        const double cap = std::sqrt(planned_turn_limit * radius);
        high = std::min(high, cap);
    }
    return {.bearing_rad = track.bearing,
            .wind_north_mps = x.ground.wind_n,
            .wind_east_mps = x.ground.wind_e,
            .wind_down_mps = x.wind_down,
            .climb_mps = route.climb,
            .ground_mps = route.speed,
            .min_ground_mps = std::max(40., route.speed - margin),
            .max_ground_mps = high,
            .min_tas_mps = x.min_tas_mps,
            .max_tas_mps = max_tas_target,
            .max_crab_rad = max_crab};
}

void shape(OtModeState& state, double goal, OtSetpoint& target, OtWindReport& report)
{
    if (!state.wind_active) {
        state.speed_mps = target.speed;
        state.acceleration_mps2 = 0.;
    }
    capture(state.speed_mps, state.acceleration_mps2, goal, 0., acceleration_limit, jerk_limit, 40.,
            75.);
    state.speed_mps = std::clamp(state.speed_mps, 40., 75.);
    state.wind_active = state.speed_mps != target.speed || state.acceleration_mps2 != 0.;
    state.axes = state.wind_active ? unsigned(OT_SPEED_AXIS) : 0u;
    target.speed = state.speed_mps;
    target.acceleration = state.acceleration_mps2;
    report.acceleration_mps2 = target.acceleration;
}

bool close(double a, double b)
{
    return std::abs(a - b) <= 1.e-8;
}
} // namespace

bool wind_reference(OtModeState& next, const OtModeInput& x, const OtTrack& nominal,
                    OtSetpoint& target, OtModeReport& result)
{
    if (target.request.intent != OT_CRUISE || !ok(target.speed, 40., 75.) ||
        target.acceleration != 0. || target.climb != 0. || target.climb_accel != 0. ||
        (next.axes && !next.wind_active))
        return false;
    next.course_rad = nominal.bearing;
    next.height_m = target.altitude;
    next.climb_mps = target.climb;
    auto& out = result.wind;
    if (!room_to_rejoin(x, target) || nominal.along < 20.) {
        // Leave time for the normal plan to take over. Do not credit a
        // marginal solution on a lane that has lost wing authority.
        if (next.wind_active) {
            out = {.status = OT_WIND_RESUMING,
                   .planned_mps = target.speed,
                   .goal_mps = target.speed,
                   .bearing_rad = nominal.bearing};
            shape(next, target.speed, target, out);
        }
        return true;
    }

    const auto limits = request(x, nominal, target);
    const auto fit = opentriplex::solve_wind_triangle(limits);
    if (fit.status == opentriplex::WindStatus::Invalid)
        return false;
    out = {.constraints = fit.flags,
           .planned_mps = target.speed,
           .min_ground_mps = fit.min_ground_mps,
           .max_ground_mps = fit.max_ground_mps,
           .goal_mps = fit.ground_mps,
           .floor_tas_mps = limits.min_tas_mps,
           .planned_tas_mps = fit.requested_tas_mps,
           .goal_tas_mps = fit.tas_mps,
           .bearing_rad = nominal.bearing,
           .goal_heading_rad = fit.heading_rad};

    double goal = fit.ground_mps;
    if (!fit.feasible()) {
        // An empty interval is an explicit protection input, never a
        // zero speed command. Arrest any previous speed ramp while the
        // wing supervisor counts persistent adverse samples.
        target.request.wind_blocked = 1u;
        out.status = OT_WIND_BLOCKED;
        goal = next.wind_active ? next.speed_mps : target.speed;
    } else if (!x.established) {
        // Do not alternate a wind alarm with a clear frame just because
        // the preceding alarm removed command authority. Only a feasible
        // wind triangle may clear it. Rejoin until authority returns.
        out = {};
        if (next.wind_active) {
            out = {.status = OT_WIND_RESUMING,
                   .planned_mps = target.speed,
                   .goal_mps = target.speed,
                   .bearing_rad = nominal.bearing};
            shape(next, target.speed, target, out);
        }
        return true;
    } else if (fit.status == opentriplex::WindStatus::Adjusted)
        out.status = OT_WIND_ADJUSTING;
    else
        out.status = next.wind_active ? OT_WIND_RESUMING : OT_WIND_NOMINAL;
    shape(next, goal, target, out);
    return true;
}

bool valid_wind_report(const OtWindReport& w, double north, double east, double down, double climb,
                       double reference, unsigned protection)
{
    if (w.status > OT_WIND_BLOCKED || w.constraints > 127u || !bounded(w.bearing_rad, pi) ||
        !bounded(w.goal_heading_rad, pi) || !bounded(w.acceleration_mps2, acceleration_limit) ||
        !ok(w.floor_tas_mps, 0., 150.) || !ok(w.planned_tas_mps, 0., 130.) ||
        !ok(w.goal_tas_mps, 0., max_tas_target + 1.e-9))
        return false;
    if (w.status == OT_WIND_OFF)
        return !w.constraints && w.planned_mps == 0. && w.min_ground_mps == 0. &&
               w.max_ground_mps == 0. && w.goal_mps == 0. && w.bearing_rad == 0. &&
               w.floor_tas_mps == 0. && w.goal_heading_rad == 0. && w.acceleration_mps2 == 0. &&
               w.planned_tas_mps == 0. && w.goal_tas_mps == 0.;
    if (!ok(w.planned_mps, 40., 75.) || !ok(reference, 40., 75.) || climb != 0.)
        return false;
    if (w.status == OT_WIND_RESUMING && w.min_ground_mps == 0.)
        return !w.constraints && w.goal_mps == w.planned_mps && w.max_ground_mps == 0. &&
               w.goal_heading_rad == 0. && w.planned_tas_mps == 0. && w.goal_tas_mps == 0. &&
               w.floor_tas_mps == 0.;
    const double c = std::cos(w.bearing_rad), s = std::sin(w.bearing_rad);
    const double vn = w.planned_mps * c - north, ve = w.planned_mps * s - east;
    if (!close(w.planned_tas_mps, std::hypot(std::hypot(vn, ve), down + climb)))
        return false;
    if (w.status == OT_WIND_BLOCKED)
        return (w.constraints & no_interval) && (protection & OT_WIND_LIMIT) &&
               w.min_ground_mps == 0. && w.max_ground_mps == 0. && w.goal_mps == 0. &&
               w.goal_tas_mps == 0. && w.goal_heading_rad == 0.;
    if ((w.constraints & no_interval) || bool(w.constraints) != (w.status == OT_WIND_ADJUSTING) ||
        !ok(w.min_ground_mps, 40., w.max_ground_mps) || !ok(w.max_ground_mps, 40., 75.) ||
        w.goal_mps != std::clamp(w.planned_mps, w.min_ground_mps, w.max_ground_mps) ||
        std::abs(wrap(w.goal_heading_rad - w.bearing_rad)) > max_crab + 1.e-9 ||
        w.goal_tas_mps + 1.e-9 < w.floor_tas_mps)
        return false;
    const double air_n = w.goal_mps * c - north, air_e = w.goal_mps * s - east;
    const double horizontal = std::hypot(air_n, air_e);
    return air_n * c + air_e * s >= 5. - 1.e-9 &&
           close(air_n, horizontal * std::cos(w.goal_heading_rad)) &&
           close(air_e, horizontal * std::sin(w.goal_heading_rad)) &&
           close(w.goal_tas_mps, std::hypot(horizontal, down + climb));
}
} // namespace wing
