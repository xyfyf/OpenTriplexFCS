// SPDX-License-Identifier: GPL-3.0-or-later
// Compile a bounded polyline to tangent line / circular-arc primitives.
// Only the planning pass visits all fixes. No allocation or recursion.
#include "wing_internal.h"
#include "RateSchedule.hpp"
#include "route.h"
#include "FinalApproach.hpp"
#include "Departure.hpp"
#include "CorridorProtection.hpp"

namespace wing
{
namespace
{
bool local(double n, double e)
{
    return ok(n, -5000., 10000.) && bounded(e, 5000.);
}
bool radius_ok(double r, double speed)
{
    return ok(r, 50., 50000.) && speed * speed <= planned_turn_limit * r;
}

unsigned append_line(OtPlan& p, const OtFix& a, const OtFix& b, double course, double begin,
                     double finish, bool first, bool last)
{
    const double c = cos(course), s = sin(course);
    const double length = hypot(b.north - a.north, b.east - a.east) - begin - finish;
    OtLeg leg{};
    leg.start_n = a.north + begin * c;
    leg.start_e = a.east + begin * s;
    leg.end_n = b.north - finish * c;
    leg.end_e = b.east - finish * s;
    leg.start_course = leg.end_course = course;
    leg.initial_h = a.height;
    leg.final_h = b.height;
    leg.path = {OT_LINE, leg.start_n, leg.start_e, course, 0., 0.};
    leg.length = length;
    leg.climb_start = first ? p.takeoff_distance : 0.;
    leg.climb_end = length - (last && p.loiter_radius == 0. ? p.braking_distance : 0.);
    const double room = leg.climb_end - leg.climb_start;
    if (room < 30.)
        return OT_PLAN_LENGTH;
    // Analytic peak velocity and acceleration of a quintic height blend.
    const double dh = fabs(b.height - a.height), seconds = room / p.speed;
    if (dh * height_slope_peak > 2. * seconds || dh * height_accel_bound > .50 * seconds * seconds)
        return OT_PLAN_VERTICAL;
    p.leg[p.count++] = leg;
    return OT_PLAN_OK;
}

unsigned append_arc(OtPlan& p, const OtFix& at, double change, double exit, double radius,
                    bool loiter)
{
    const OtLeg& prior = p.leg[p.count - 1u];
    OtLeg arc{};
    arc.start_n = prior.end_n;
    arc.start_e = prior.end_e;
    arc.start_course = prior.end_course;
    arc.end_course = exit;
    arc.initial_h = arc.final_h = at.height;
    const double n = arc.start_n - radius * sin(arc.start_course);
    const double e = arc.start_e + radius * cos(arc.start_course);
    arc.path = {OT_ORBIT, n, e, 0., 0., radius};
    arc.end_n = n + radius * sin(exit);
    arc.end_e = e - radius * cos(exit);
    arc.length = fabs(radius * change);
    arc.climb_end = arc.length;
    if (arc.length < 2.)
        return OT_PLAN_LENGTH;
    if (!local(arc.start_n, arc.start_e) || !local(arc.end_n, arc.end_e))
        return OT_PLAN_BOUNDS;
    // Check extrema on the traversed portion, not just its endpoints.
    for (unsigned k = 0; k < 4; ++k) {
        const double tangent = static_cast<double>(k) * half_pi;
        const double angle = wrap(tangent - arc.start_course);
        if (loiter || (angle * change >= 0. && fabs(angle) <= fabs(change))) {
            if (!local(n + radius * sin(tangent), e - radius * cos(tangent)))
                return OT_PLAN_BOUNDS;
        }
    }
    if (!bounded(n, 50000.) || !bounded(e, 50000.))
        return OT_PLAN_BOUNDS;
    p.leg[p.count++] = arc;
    return OT_PLAN_OK;
}
} // namespace
} // namespace wing

extern "C" unsigned ot_plan(const OtRoute *route, OtPlan *out)
{
    using namespace wing;
    if (!route || !out || route->count < 2u || route->count > OT_MAX_FIXES ||
        route->entry > OT_FROM_CRUISE || !ok(route->speed, 40., 75.) ||
        !bounded(route->loiter_radius, 50000.) || !ok(route->wind_speed_margin_mps, 0., 12.))
        return OT_PLAN_INPUT;
    OtPlan p{};
    p.speed = route->speed;
    p.entry = route->entry;
    p.loiter_radius = route->loiter_radius;
    p.wind_speed_margin_mps = route->wind_speed_margin_mps;
    if (p.loiter_radius != 0. && !radius_ok(fabs(p.loiter_radius), p.speed))
        return OT_PLAN_RADIUS;
    // Symmetric jerk ramps at both ends of each speed profile.
    p.takeoff_distance = p.entry == OT_FROM_HOVER ? .5 * p.speed * (p.speed / 1.8 + 3.) : 0.;
    if (!opentriplex::valid_launch_limits(route->launch, p.entry) ||
        !wing::valid_corridor_limits(route->corridor) ||
        !valid_projected_support(route->min_projected_support) ||
        !valid_moment_floor(route->moment_floor, route->min_projected_support) ||
        !valid_attitude_limits(route->attitude_limits) ||
        !opentriplex::valid_rate_schedule(route->rate_schedule) || route->schedule_allocation > 1u ||
        !wing::valid_cruise_split(route->cruise_split))
        return OT_PLAN_INPUT;
    p.launch = route->launch;
    p.corridor = route->corridor;
    p.min_projected_support = route->min_projected_support;
    p.moment_floor = route->moment_floor;
    p.attitude_limits = route->attitude_limits;
    p.rate_schedule = route->rate_schedule;
    p.schedule_allocation = route->schedule_allocation;
    p.cruise_split = route->cruise_split;
    p.takeoff_distance += p.speed * p.launch.extra_straight_s;
    p.braking_distance = .5 * p.speed * (p.speed / 1.2 + 3.);
    const auto& limits = route->approach;
    if (limits.deceleration_mps2 != 0. || limits.jerk_mps3 != 0. || limits.response_s != 0. ||
        limits.speed_margin_mps != 0.) {
        if (p.loiter_radius != 0. || !opentriplex::valid_approach(limits, p.speed))
            return OT_PLAN_INPUT;
        // Complete the height profile before the earliest planned braking
        // point. The actual trigger follows measured along-track speed.
        const auto stop = opentriplex::stopping_distance(limits, p.speed + limits.speed_margin_mps);
        if (!stop)
            return OT_PLAN_INPUT;
        p.approach = limits;
        p.braking_distance = stop->total_m + opentriplex::hover_capture_m;
    }
    double course[OT_MAX_FIXES]{}, offset[OT_MAX_FIXES]{}, delta[OT_MAX_FIXES]{};
    const OtFix *fix = route->fix;
    for (unsigned i = 0; i < route->count; ++i) {
        const OtFix& b = fix[i];
        if (!local(b.north, b.east) || !ok(b.height, 2., 80.) || !ok(b.radius, 0., 50000.))
            return OT_PLAN_INPUT;
        if ((!i || i + 1u == route->count) && b.radius != 0.)
            return OT_PLAN_RADIUS;
        if (!i)
            continue;
        const OtFix& a = fix[i - 1u];
        const double dn = b.north - a.north, de = b.east - a.east;
        if (hypot(dn, de) < 30.)
            return OT_PLAN_LENGTH;
        course[i - 1u] = atan2(de, dn);
        if (i == 1u)
            continue;
        const double turn = wrap(course[i - 1u] - course[i - 2u]);
        if (fabs(turn) > 2.60)
            return OT_PLAN_REVERSAL;
        if (fabs(turn) < 1.e-9) {
            if (a.radius != 0.)
                return OT_PLAN_RADIUS;
            continue;
        }
        if (!radius_ok(a.radius, p.speed))
            return OT_PLAN_RADIUS;
        delta[i - 1u] = turn;
        offset[i - 1u] = a.radius * tan(.5 * fabs(turn));
    }
    for (unsigned i = 1u; i < route->count; ++i) {
        const bool last = i + 1u == route->count;
        unsigned result = append_line(p, fix[i - 1u], fix[i], course[i - 1u], offset[i - 1u],
                                      offset[i], i == 1u, last);
        if (result != OT_PLAN_OK)
            return result;
        if (!last && delta[i] != 0.) {
            const double radius = copysign(fix[i].radius, delta[i]);
            result = append_arc(p, fix[i], delta[i], course[i], radius, false);
        } else if (last && p.loiter_radius != 0.) {
            result = append_arc(p, fix[i], 2. * pi, course[i - 1u], p.loiter_radius, true);
        }
        if (result != OT_PLAN_OK)
            return result;
    }
    if (p.launch.max_lead_mps > 0.) {
        // A tangent return must fit before the first turn even if the
        // aircraft reaches cruise speed without acquiring wing authority.
        OtBrake stop{};
        if (!ot_brake(p.speed, 0., 0., &stop) ||
            p.leg[0].length < p.takeoff_distance + stop.stop_distance + .5 * p.speed)
            return OT_PLAN_LENGTH;
    }
    *out = p;
    return OT_PLAN_OK;
}
