// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed-storage flight director. Guidance is evaluated at measured
// position. Time parametrizes only velocity ramps, never waypoint passage.
#include "wing_internal.h"
#include "route.h"
#include "FinalApproach.hpp"
#include "TangentBrake.hpp"
#include "Reload.hpp"
#include "Departure.hpp"
#include "CorridorProtection.hpp"
#include "VerticalPath.hpp"

namespace wing
{
namespace
{
constexpr double decel = 1.2;
struct Motion {
    double time, v, a, d;
    void advance(double duration, double jerk)
    {
        const double t = fmin(time, duration);
        d += t * (v + .5 * a * t + jerk * t * t / 6.);
        v += t * (a + .5 * jerk * t);
        a += jerk * t;
        time = fmax(0., time - duration);
    }
};
void accelerate(double goal, double time, OtSetpoint& y)
{
    constexpr double join = 3., peak = 1.8;
    const double end = goal / peak + join;
    if (time >= end) {
        y.speed = goal;
        y.acceleration = 0.;
        return;
    }
    Motion m{time, 0., 0., 0.};
    m.advance(join, peak / join);
    m.advance(end - 2. * join, 0.);
    m.advance(join, -peak / join);
    y.speed = clamp(m.v, 0., goal);
    y.acceleration = clamp(m.a, 0., peak);
}
struct Projection {
    double along, cross, course;
};
bool project(const OtLeg& leg, const OtPosition& p, bool loiter, Projection& r)
{
    if (!ok(leg.length, 2., 320000.) || !bounded(leg.start_course, pi) ||
        !bounded(leg.end_course, pi) || !ok(leg.initial_h, 2., 80.) || !ok(leg.final_h, 2., 80.) ||
        !ok(leg.climb_start, 0., leg.length) ||
        !ok(leg.climb_end, leg.climb_start + 1., leg.length))
        return false;
    const OtPath& path = leg.path;
    const double n = p.north - path.north, e = p.east - path.east;
    if (path.kind == OT_LINE) {
        r.course = leg.start_course;
        r.along = n * cos(r.course) + e * sin(r.course);
        r.cross = e * cos(r.course) - n * sin(r.course);
    } else if (path.kind == OT_ORBIT && ok(fabs(path.radius), 50., 50000.)) {
        const double hand = path.radius > 0. ? 1. : -1.;
        const double d = hypot(n, e);
        if (d < 1.)
            return false;
        r.course = wrap(atan2(e, n) + hand * half_pi);
        double turn = hand * wrap(r.course - leg.start_course);
        if (loiter && turn < 0.)
            turn += 2. * pi;
        r.along = turn * fabs(path.radius);
        r.cross = hand * (fabs(path.radius) - d);
    } else
        return false;
    return bounded(r.along, 320000.) && bounded(r.cross, 150.);
}
bool height(const OtLeg& leg, double along, OtSetpoint& y)
{
    opentriplex::VerticalPathReport path{};
    if (!opentriplex::vertical_path(leg, along, y.speed, y.acceleration, path) ||
        !path.within_limits())
        return false;
    y.altitude = path.height_m;
    y.climb = path.climb_mps;
    y.climb_accel = path.climb_accel_mps2;
    return true;
}
bool valid_state(const OtCursor& s, const OtPlan& p)
{
    const auto& tangent = s.tangent;
    if (tangent.active) {
        if (tangent.active != 1u || !s.started || s.phase < OT_BRAKE || s.approach.active)
            return false;
    } else if (tangent.reshaped || tangent.restricted || tangent.shortage_samples ||
               tangent.speed_mps != 0. || tangent.acceleration_mps2 != 0. ||
               tangent.hold_acceleration_mps2 != 0. ||
               (s.phase >= OT_BRAKE && !s.approach.active &&
                (s.entry_speed != 0. || s.entry_accel != 0. || s.phase == OT_HOLD)))
        return false;
    return p.count >= 1u && p.count <= OT_MAX_LEGS && ok(p.speed, 40., 75.) &&
           opentriplex::valid_launch_limits(p.launch, p.entry) &&
           valid_corridor_limits(p.corridor) && valid_projected_support(p.min_projected_support) &&
           valid_moment_floor(p.moment_floor, p.min_projected_support) &&
           (!s.launch.initialized || p.launch.max_lead_mps > 0.) && p.entry <= OT_FROM_CRUISE &&
           bounded(p.loiter_radius, 50000.) && ok(p.wind_speed_margin_mps, 0., 12.) &&
           ok(p.braking_distance, 0., 6000.) && s.leg < p.count && s.started <= 1u &&
           s.approach.active <= 1u && s.diverted <= 1u &&
           (!s.diverted || (s.phase >= OT_BRAKE && !s.approach.active)) &&
           (!s.approach.active ||
            (s.phase >= OT_BRAKE && s.leg + 1u == p.count && p.loiter_radius == 0. &&
             opentriplex::valid_approach(p.approach, p.speed))) &&
           s.phase <= OT_HOLD && s.clock <= 100000u && bounded(s.heading, pi) &&
           bounded(s.anchor_n, 50000.) && bounded(s.anchor_e, 50000.) &&
           ok(s.height, s.phase >= OT_BRAKE ? 2. : 0., 80.) && ok(s.entry_speed, 0., 80.) &&
           bounded(s.entry_accel, 3.) && bounded(s.entry_climb, 2.) && s.established_orbit <= 1u &&
           (!s.established_orbit || s.phase == OT_LOITER);
}
bool admitted(const OtPlan& plan, const OtPosition& p, const Projection& r)
{
    const OtLeg& line = plan.leg[0];
    if (line.path.kind != OT_LINE || fabs(p.altitude - line.initial_h) > 3. ||
        fabs(r.cross) > 10. || fabs(r.along) > 15.)
        return false;
    const double along = p.vn * cos(r.course) + p.ve * sin(r.course);
    const double across = p.ve * cos(r.course) - p.vn * sin(r.course);
    return plan.entry == OT_FROM_HOVER ? hypot(p.vn, p.ve) < 3.
                                       : fabs(along - plan.speed) < 10. && fabs(across) < 5.;
}
bool arrest_climb(const OtCursor& s, OtSetpoint& y)
{
    // Preserve climb rate on entry. Shorten the capture if the original
    // climb was close to a height bound. A limit of 0.5 m/s^2 needs at
    // least v^2 metres to arrest a climb with constant acceleration.
    const double vz = s.entry_climb;
    y.altitude = s.height;
    y.climb = y.climb_accel = 0.;
    if (fabs(vz) > 1.e-8) {
        const double room = vz > 0. ? 80. - s.height : s.height - 2.;
        if (room + 1.e-10 < vz * vz)
            return false;
        const double capture = fmax(2. * fabs(vz), fmin(6., 2. * room / fabs(vz)));
        const double u = clamp(dt * static_cast<double>(s.clock) / capture, 0., 1.);
        y.altitude = clamp(s.height + capture * vz * u * (1. - .5 * u), 2., 80.);
        y.climb = vz * (1. - u);
        y.climb_accel = u < 1. ? -vz / capture : 0.;
    }
    return true;
}

bool returning(OtCursor& s, const OtPosition& p, OtSetpoint& y, unsigned elapsed,
               ApproachCrossing crossing = ApproachCrossing::Local)
{
    OtBrake b{};
    if (!ot_brake(s.entry_speed, s.entry_accel, dt * static_cast<double>(s.clock), &b) ||
        !arrest_climb(s, y))
        return false;
    y.request.path = {OT_LINE, s.anchor_n, s.anchor_e, s.heading, 0., 0.};
    const double dn = p.north - s.anchor_n, de = p.east - s.anchor_e;
    const double c = cos(s.heading), sn = sin(s.heading);
    y.progress = dn * c + de * sn;
    y.remaining = b.stop_distance - y.progress;
    y.cross_track = de * c - dn * sn;
    const opentriplex::TangentPoint point{.nominal = b,
                                          .along_mps = p.vn * c + p.ve * sn,
                                          .horizontal_mps = hypot(p.vn, p.ve),
                                          .remaining_m = y.remaining,
                                          .elapsed_frames = s.tangent.active ? elapsed : 0u,
                                          .pause_braking = p.pause_braking,
                                          .holding = s.phase == OT_HOLD,
                                          .defer_hold = crossing == ApproachCrossing::WaitForStop,
                                          .published_reference = p.published_reference != 0u};
    if (!bounded(y.cross_track, 150.) ||
        !opentriplex::update_tangent_brake(point, s.tangent, y.tangent))
        return false;
    const bool hold = y.tangent.flags & OT_TANGENT_HOLD;
    s.phase = hold ? OT_HOLD : OT_BRAKE;
    y.request.intent = hold ? OT_VERTICAL : OT_INBOUND;
    y.speed = y.tangent.speed_mps;
    y.acceleration = hold ? y.tangent.hold_acceleration_mps2 : y.tangent.acceleration_mps2;
    return true;
}

bool controlled_departure(const OtPlan& plan, const OtPosition& p, const Projection& r,
                          unsigned elapsed, OtCursor& s, OtSetpoint& y,
                          opentriplex::LaunchConstraint constraint)
{
    if (s.leg || plan.entry != OT_FROM_HOVER || plan.leg[0].path.kind != OT_LINE)
        return false;
    const auto& first = plan.leg[0];
    const double along = p.vn * cos(r.course) + p.ve * sin(r.course);
    const double remaining = first.length - r.along;
    double reserve = first.climb_start - r.along;
    // On a single straight, faster actual motion or gentle braking
    // can bring the terminal gate inside the nominal departure area.
    // Never issue both a cruise takeover and an arrival on one frame.
    if (plan.count == 1u && plan.approach.deceleration_mps2 > 0.) {
        const auto stop = opentriplex::stopping_distance(plan.approach, fmax(plan.speed, along));
        if (!stop)
            return false;
        reserve = fmin(reserve, remaining - (stop->total_m + opentriplex::hover_capture_m));
    }
    const opentriplex::LaunchPoint point{.frame = p.frame,
                                         .elapsed_frames = elapsed,
                                         .total_frames = s.clock,
                                         .plan_speed_mps = plan.speed,
                                         .along_mps = along,
                                         .cross_track_m = r.cross,
                                         .height_loss_m = first.initial_h - p.altitude,
                                         .straight_remaining_m = remaining,
                                         .reserve_m = reserve,
                                         .request_return = p.brake != 0,
                                         .constraint = constraint};
    if (!opentriplex::update_departure(plan.launch, point, p.launch, s.launch, y.launch))
        return false;
    y.speed = y.launch.reference_mps;
    y.acceleration = y.launch.acceleration_mps2;
    if (y.launch.flags & OT_LAUNCH_ACQUIRED)
        s.phase = OT_ENROUTE;
    if ((y.launch.flags & OT_LAUNCH_PAUSE) && !(y.launch.flags & OT_LAUNCH_ABORT))
        y.request.pause_transfer = 1u;
    return true;
}

bool final_approach(const OtPlan& plan, OtCursor& s, const OtPosition& p, unsigned elapsed,
                    OtSetpoint& y, ApproachCrossing crossing)
{
    const auto& leg = plan.leg[s.leg];
    Projection r{};
    if (leg.path.kind != OT_LINE || !project(leg, p, false, r))
        return false;
    const bool continuing = s.approach.active != 0;
    const bool already_stopped = continuing && s.approach.speed_mps == 0.;
    const double along = p.vn * cos(r.course) + p.ve * sin(r.course);
    const opentriplex::ApproachPoint point{.along_mps = along,
                                           .remaining_m = leg.length - r.along,
                                           .plan_speed_mps = plan.speed,
                                           .elapsed_s = continuing ? dt * elapsed : 0.,
                                           .early_brake =
                                               crossing == ApproachCrossing::BeginBraking,
                                           .pause_braking = p.pause_braking != 0u,
                                           .pause_by_peer = p.pause_braking == 2u,
                                           .published_reference = p.published_reference != 0u};
    if (!opentriplex::update_approach(plan.approach, point, s.approach, y.approach))
        return false;
    if (!s.approach.active)
        return true;
    if (!continuing) {
        s.phase = OT_BRAKE;
        s.clock = 0;
        s.heading = r.course;
        s.height = y.altitude;
        s.entry_climb = y.climb;
        s.entry_speed = y.speed;
    }
    if (!arrest_climb(s, y))
        return false;
    y.request.path = leg.path;
    y.progress = r.along;
    y.remaining = point.remaining_m;
    y.cross_track = r.cross;
    y.speed = s.approach.speed_mps;
    y.acceleration = -s.approach.braking_mps2;
    y.request.intent = OT_INBOUND;
    if (crossing != ApproachCrossing::WaitForStop && y.speed == 0. &&
        s.approach.braking_mps2 == 0. && hypot(p.vn, p.ve) <= opentriplex::hover_entry_speed_mps)
        s.phase = OT_HOLD;
    if (s.phase == OT_HOLD) {
        if (y.speed != 0. || s.approach.braking_mps2 != 0.)
            return false;
        y.request.intent = OT_VERTICAL;
        const double goal = clamp(.25 * y.remaining, -.8, .8);
        // A frame that already released braking cannot spend a second
        // full frame of jerk accelerating toward the hold point.
        const unsigned frames = p.published_reference ? 1u : elapsed;
        const double step = already_stopped ? plan.approach.jerk_mps3 * dt * frames : 0.;
        auto& current = s.approach.hold_acceleration_mps2;
        current = clamp(current + clamp(goal - current, -step, step), -.8, .8);
        y.acceleration = current;
    }
    return true;
}
} // namespace
} // namespace wing

extern "C" bool ot_brake(double speed, double acceleration, double elapsed, OtBrake *out)
{
    using namespace wing;
    if (!out || !ok(speed, 0., 80.) || !bounded(acceleration, 3.) || !ok(elapsed, 0., 500.))
        return false;
    if (speed < 1.e-9 && acceleration <= 0.) {
        *out = OtBrake{};
        return true;
    }
    // First shed any positive acceleration. Requiring the full braking
    // plateau at very low speed would reverse the requested direction.
    const double settle = fmax(0., acceleration) / .6;
    const double peak = speed + .5 * settle * acceleration;
    if (peak > 80.)
        return false;
    if (peak < 1.e-9) {
        *out = OtBrake{};
        return true;
    }
    const double a = fmin(0., acceleration);
    const double brake = fmin(decel, sqrt(.4 * peak));
    const double join = fmin(3., fmin(peak / brake, 1.5 * peak / (brake - a)));
    const double initial_jerk = -(brake + a) / join;
    const double v1 = fmax(0., peak + .5 * join * (a - brake));
    const double tail = fmin(3., 2. * v1 / brake);
    const double plateau = fmax(0., v1 / brake - .5 * tail);
    const double duration = settle + join + plateau + tail;
    Motion m{elapsed, speed, acceleration, 0.}, end{duration, speed, acceleration, 0.};
    m.advance(settle, -.6);
    end.advance(settle, -.6);
    m.advance(join, initial_jerk);
    end.advance(join, initial_jerk);
    m.advance(plateau, 0.);
    end.advance(plateau, 0.);
    if (tail > 0.) {
        m.advance(tail, brake / tail);
        end.advance(tail, brake / tail);
    }
    OtBrake result{clamp(m.v, 0., 80.), clamp(m.a, -3., 3.), m.d, end.d};
    if (elapsed >= duration)
        result = {0., 0., end.d, end.d};
    if (!ok(result.distance, 0., 5000.) || !ok(result.stop_distance, 0., 5000.))
        return false;
    *out = result;
    return true;
}

extern "C" bool ot_follow(const OtPlan *plan, OtCursor *cursor, const OtPosition *position,
                          OtSetpoint *out)
{
    return wing::follow(plan, cursor, position, out, wing::ApproachCrossing::Local,
                        opentriplex::LaunchConstraint::Local);
}

bool wing::follow(const OtPlan *plan, OtCursor *cursor, const OtPosition *position, OtSetpoint *out,
                  ApproachCrossing crossing, opentriplex::LaunchConstraint launch)
{
    using namespace wing;
    if (!plan || !cursor || !position || !out || !valid_state(*cursor, *plan))
        return false;
    const OtPosition& p = *position;
    if (!ok(p.north, -5000., 10000.) || !bounded(p.east, 5000.) || !bounded(p.vn, 100.) ||
        !bounded(p.ve, 100.) || !ok(p.altitude, -5., 100.) || p.brake > 1u ||
        p.pause_braking > 2u || p.published_reference > 1u ||
        (p.published_reference && !cursor->tangent.active && !cursor->approach.active))
        return false;
    OtCursor s = *cursor;
    OtSetpoint y{};
    y.request.frame = p.frame;
    const uint32_t elapsed = s.started ? p.frame - s.frame : 0u;
    if (s.started && (!elapsed || elapsed > 200u))
        return false;
    if (s.started)
        s.clock = s.clock + elapsed > 100000u ? 100000u : s.clock + elapsed;
    else {
        Projection first{};
        if (s.leg || s.phase || s.clock || !project(plan->leg[0], p, false, first) ||
            !admitted(*plan, p, first))
            return false;
        s.phase = plan->entry == OT_FROM_HOVER ? OT_DEPART : OT_ENROUTE;
        s.started = 1;
    }
    s.frame = p.frame;
    if (s.phase < OT_BRAKE) {
        const OtLeg *leg = plan->leg + s.leg;
        Projection r{};
        if (!project(*leg, p, s.phase == OT_LOITER, r))
            return false;
        y.speed = plan->speed;
        if (s.phase == OT_DEPART && plan->launch.max_lead_mps > 0.) {
            if (!controlled_departure(*plan, p, r, elapsed, s, y, launch))
                return false;
        } else if (s.phase == OT_DEPART) {
            accelerate(plan->speed, dt * static_cast<double>(s.clock), y);
            if (y.speed >= plan->speed)
                s.phase = OT_ENROUTE;
        }
        const bool aborting = (y.launch.flags & OT_LAUNCH_ABORT) != 0u;
        // The midpoint may choose a side of a tangent, never a fictitious
        // position for guidance. The 0.35 m per-axis agreement box projects
        // to <0.50 m on a line. At |cross|<=35 m and R>=1280 m the arc
        // projection can stretch this by at most 1280/(1280-35).
        bool passed = r.along >= leg->length;
        if (crossing == ApproachCrossing::BeginLeg || crossing == ApproachCrossing::WaitForLeg) {
            if (fabs(r.along - leg->length) > .52 || fabs(r.cross) > 35. ||
                s.leg + 1u >= plan->count || s.phase != OT_ENROUTE || aborting)
                return false;
            passed = crossing == ApproachCrossing::BeginLeg;
        }
        if (!aborting && passed && s.leg + 1u < plan->count) {
            // A frame can cross one tangent point. Never silently skip
            // fixes if a position sample jumps across an entire segment.
            if (s.phase == OT_DEPART || fabs(r.cross) > 35. ||
                p.vn * cos(leg->end_course) + p.ve * sin(leg->end_course) < 5.)
                return false;
            ++s.leg;
            if (s.leg + 1u == plan->count && plan->loiter_radius != 0.)
                s.phase = OT_LOITER;
            leg = plan->leg + s.leg;
            if (!project(*leg, p, s.phase == OT_LOITER, r) ||
                (s.phase != OT_LOITER && r.along >= leg->length))
                return false;
        }
        y.progress = r.along;
        y.remaining = leg->length - r.along;
        y.cross_track = r.cross;
        y.request.path = leg->path;
        y.request.intent = s.phase == OT_DEPART ? OT_OUTBOUND : OT_CRUISE;
        if (aborting)
            y.altitude = leg->initial_h;
        else if (!height(*leg, r.along, y))
            return false;
        const bool final_line = s.leg + 1u == plan->count && plan->loiter_radius == 0.;
        const bool by_distance = final_line && plan->approach.deceleration_mps2 != 0.;
        bool planned =
            !aborting && final_line && !by_distance && y.remaining <= plan->braking_distance;
        // The voter may resolve a split at the clock-profile gate. Only
        // change the crossing decision, never the measured position or
        // the departure qualification. Two compatible local positions
        // differ by at most 0.35 m per axis, hence < 0.5 m along-track.
        if (!p.brake && !aborting && final_line && !by_distance && !y.launch.flags &&
            fabs(y.remaining - plan->braking_distance) <= .5) {
            if (crossing == ApproachCrossing::BeginBraking)
                planned = true;
            else if (crossing == ApproachCrossing::WaitForBrake)
                planned = false;
        }
        if (!aborting && by_distance && !p.brake && s.phase == OT_DEPART &&
            y.remaining <= plan->braking_distance)
            return false; // the reserved straight is already being consumed during acceleration
        if (by_distance && !p.brake && s.phase == OT_ENROUTE &&
            !final_approach(*plan, s, p, elapsed, y, crossing))
            return false;
        if (planned || p.brake || aborting) {
            s.phase = OT_BRAKE;
            s.diverted = (p.brake || aborting) ? 1u : 0u;
            s.established_orbit = 0;
            s.clock = 0;
            s.heading = r.course;
            s.height = y.altitude;
            s.entry_climb = y.climb;
            s.entry_speed = y.speed;
            s.entry_accel = y.acceleration;
            OtBrake stop{};
            if (!ot_brake(s.entry_speed, s.entry_accel, 0., &stop))
                return false;
            // The actual entry speed and acceleration can differ from
            // cruise trim at the gate. Preserve the planned endpoint.
            s.anchor_n = planned ? leg->end_n - stop.stop_distance * cos(r.course) : p.north;
            s.anchor_e = planned ? leg->end_e - stop.stop_distance * sin(r.course) : p.east;
            if (!ok(s.anchor_n + stop.stop_distance * cos(s.heading), -5000., 10000.) ||
                !bounded(s.anchor_e + stop.stop_distance * sin(s.heading), 5000.))
                return false;
            y.climb = y.climb_accel = 0.;
        } else if (!s.approach.active && !preview_turn(*plan, s, y.progress, y.request.turn))
            return false;
    }
    if (s.approach.active) {
        if (!(y.approach.flags & OT_APPROACH_ACTIVE) &&
            !final_approach(*plan, s, p, elapsed, y, crossing))
            return false;
    } else if (s.phase >= OT_BRAKE && !returning(s, p, y, elapsed, crossing))
        return false;
    y.leg = s.leg;
    y.request.min_projected_support = plan->min_projected_support;
    y.phase = s.phase;
    y.diverted = s.diverted;
    if (s.phase == OT_ENROUTE && !y.launch.flags) {
        const auto& leg = plan->leg[s.leg];
        if (leg.initial_h != leg.final_h)
            y.profile = {leg.initial_h, leg.final_h, leg.climb_start, leg.climb_end};
    }
    if (plan->corridor.half_width_m > 0. && y.request.intent == OT_CRUISE && !y.launch.flags) {
        y.request.corridor = plan->corridor;
        y.request.corridor_path = y.request.path;
    }
    if (!valid_state(s, *plan) || !ok(y.speed, 0., 80.) || !bounded(y.acceleration, 3.) ||
        !ok(y.altitude, 2., 80.) || !bounded(y.climb, 2.) || !bounded(y.climb_accel, .5))
        return false;
    *cursor = s;
    *out = y;
    return true;
}

extern "C" bool ot_capture_return(OtCursor *cursor, const OtPosition *position, double course,
                                  double speed, double acceleration, double height_m, double climb,
                                  OtSetpoint *out)
{
    using namespace wing;
    if (!cursor || !position || !out || cursor->started != 1u || cursor->clock ||
        cursor->approach.active || cursor->phase != OT_BRAKE || cursor->frame != position->frame ||
        out->phase != OT_BRAKE || cursor->leg >= OT_MAX_LEGS || out->leg != cursor->leg ||
        out->request.intent != OT_INBOUND || out->request.frame != position->frame ||
        !valid_projected_support(out->request.min_projected_support) ||
        position->published_reference || !bounded(course, pi) || !ok(height_m, 2., 80.) ||
        !bounded(climb, 2.) || !ok(position->north, -5000., 10000.) ||
        !bounded(position->east, 5000.))
        return false;
    OtBrake stop{};
    if (!ot_brake(speed, acceleration, 0., &stop) ||
        !ok(position->north + stop.stop_distance * cos(course), -5000., 10000.) ||
        !bounded(position->east + stop.stop_distance * sin(course), 5000.))
        return false;
    OtCursor next = *cursor;
    next.diverted = 1;
    next.anchor_n = position->north;
    next.anchor_e = position->east;
    next.heading = course;
    next.height = height_m;
    next.entry_speed = speed;
    next.entry_accel = acceleration;
    next.entry_climb = climb;
    // This replaces the provisional entry on the very same frame.
    // Never consume a second jerk step from a discarded candidate.
    next.tangent = {};
    OtSetpoint target{};
    target.request.frame = position->frame;
    target.request.min_projected_support = out->request.min_projected_support;
    if (!returning(next, *position, target, 0u))
        return false;
    target.leg = next.leg;
    target.phase = next.phase;
    target.diverted = 1;
    *cursor = next;
    *out = target;
    return true;
}

extern "C" const char *ot_leg_phase(unsigned phase)
{
    constexpr const char *labels[] = {"depart", "enroute", "loiter", "brake", "hold"};
    return phase <= OT_HOLD ? labels[phase] : "unknown";
}
