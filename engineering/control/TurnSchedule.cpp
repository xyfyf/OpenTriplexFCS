// SPDX-License-Identifier: GPL-3.0-or-later
// 一组圆弧共用一个可行速度区间。所有距离均沿地面航线计算。
// No trajectory integration. At most OT_MAX_LEGS primitives are visited.
#include "TurnSchedule.hpp"
#include "SpeedChange.hpp"
#include "TurnWind.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double reaction_s = .50;          // scheduling allowance, not measured actuator latency
constexpr double capture_s = 4. * wing::dt; // discrete capture allowance
constexpr double tolerance = 1.e-9;
constexpr double acceleration = speed_change_acceleration_mps2;
constexpr double jerk = speed_change_jerk_mps3;

bool valid(const OtPlan& p, const TurnObservation& x) noexcept
{
    using wing::bounded;
    using wing::ok;
    if (p.count > OT_MAX_LEGS || x.leg >= p.count || !ok(p.speed, 40., 75.) ||
        !ok(p.wind_speed_margin_mps, 0., 12.) || !ok(p.braking_distance, 0., 6000.) ||
        !bounded(x.bearing_rad, wing::pi) || !bounded(x.along_mps, 150.) ||
        !bounded(x.wind_north_mps, 30.) || !bounded(x.wind_east_mps, 30.) ||
        !bounded(x.wind_down_mps, 30.) || !bounded(x.bank_rad, .70) || !bounded(x.climb_mps, 2.) ||
        !bounded(x.climb_acceleration_mps2, .5) ||
        (!x.rejoining && (x.climb_mps != 0. || x.climb_acceleration_mps2 != 0.)) ||
        !ok(x.level_tas_floor_mps, 0., 150.) || !ok(x.previous_mps, 40., 75.) ||
        !bounded(x.previous_acceleration_mps2, acceleration) ||
        !ok(released_speed(x.previous_mps, x.previous_acceleration_mps2), 40. - tolerance,
            75. + tolerance))
        return false;
    // A completed arc can still be inside the roll-out window.
    for (unsigned i = 0; i < p.count; ++i) {
        const auto& l = p.leg[i];
        if (!ok(l.length, 2., 320000.) || !bounded(l.start_course, wing::pi) ||
            !ok(l.initial_h, 2., 80.) || !ok(l.final_h, 2., 80.))
            return false;
        if (l.path.kind == OT_LINE) {
            if (l.path.radius != 0.)
                return false;
        } else if (l.path.kind != OT_ORBIT || !ok(std::abs(l.path.radius), 50., 50000.) ||
                   l.initial_h != l.final_h ||
                   l.length > 2. * wing::pi * std::abs(l.path.radius) + tolerance)
            return false;
    }
    return ok(x.progress_m, -320000., p.leg[x.leg].length + .52);
}

// A short straight between turns cannot be spent twice on speed changes.
// Reserve enough space to traverse the entire authorized range, release
// either sign of initial acceleration and acquire the next bank.
double group_distance(const OtPlan& p, double width) noexcept
{
    const double high = std::min(75., p.speed + p.wind_speed_margin_mps);
    const double low = std::max(40., p.speed - p.wind_speed_margin_mps);
    const double time = (high - low) / acceleration + 3. * acceleration / jerk;
    return high * (time + reaction_s + capture_s) + 2. * width;
}

bool finite_arc(const OtPlan& p, unsigned i) noexcept
{
    return p.leg[i].path.kind == OT_ORBIT && (i + 1u < p.count || p.loiter_radius == 0.);
}

// 与曲率前馈使用同一空间窗口。The route cursor crosses at a tangent,
// but the previous bank contribution only vanishes one half-width later.
// This also covers a very short reverse turn entirely inside the window.
unsigned earliest_arc(const OtPlan& p, const TurnObservation& x, double width) noexcept
{
    unsigned start = x.leg;
    double behind = x.progress_m;
    for (unsigned i = x.leg; i > 0 && behind < width; --i) {
        const auto& leg = p.leg[i - 1];
        if (leg.initial_h != leg.final_h)
            break;
        if (finite_arc(p, i - 1))
            start = i - 1;
        behind += leg.length;
    }
    return start;
}

OtTurnReport window(const OtPlan& p, const TurnObservation& x) noexcept
{
    const double width = 1.5 * p.speed;
    const double horizon = group_distance(p, width);
    OtTurnReport r{};
    double straight = 0.;
    for (unsigned i = earliest_arc(p, x, width); i < p.count; ++i) {
        const auto& leg = p.leg[i];
        if (leg.initial_h != leg.final_h)
            break;
        if (leg.path.kind == OT_LINE) {
            // Before the first turn we need remaining distance. Between
            // turns the gap is a property of the two fixed tangents, even
            // if the active station has already consumed part of it.
            const double progress = !r.turns && i == x.leg ? x.progress_m : 0.;
            straight += std::max(0., leg.length - progress);
            if (i + 1u == p.count && p.loiter_radius == 0.)
                straight = std::max(0., straight - p.braking_distance);
            continue;
        }
        if (!finite_arc(p, i) || straight > horizon)
            break;
        if (!r.turns) {
            r.flags = OT_TURN_ACTIVE;
            if (i < x.leg)
                r.flags |= OT_TURN_ROLLOUT;
            r.first_leg = i;
            r.distance_to_entry_m = straight;
            r.preview_m = width;
        } else {
            r.flags |= OT_TURN_GROUP;
            if (p.leg[r.last_leg].path.radius * leg.path.radius < 0. && straight < 2. * width)
                r.flags |= OT_TURN_REVERSAL;
        }
        if (i == x.leg)
            r.flags |= OT_TURN_INSIDE;
        ++r.turns;
        r.last_leg = i;
        straight = 0.;
    }
    if (!r.turns)
        return {};
    // Leave the first half-window for roll-out. A non-level leg begins
    // its own vertical procedure and must recover the nominal plan speed.
    r.exit_room_m = std::max(0., straight - width);
    return r;
}

struct Interval {
    double low, high;
    bool possible{true};
    void narrow(double minimum, double maximum) noexcept
    {
        low = std::max(low, minimum);
        high = std::min(high, maximum);
        possible &= low <= high;
    }
};

WindRequest direction(const OtPlan& p, const TurnObservation& x) noexcept
{
    return {.bearing_rad = x.bearing_rad,
            .wind_north_mps = x.wind_north_mps,
            .wind_east_mps = x.wind_east_mps,
            .wind_down_mps = x.wind_down_mps,
            .ground_mps = p.speed,
            .min_ground_mps = std::max(40., p.speed - p.wind_speed_margin_mps),
            .max_ground_mps = std::min(75., p.speed + p.wind_speed_margin_mps),
            .min_tas_mps = x.level_tas_floor_mps,
            .max_tas_mps = wing::max_tas_target,
            .max_crab_rad = wing::max_crab};
}

bool intersect(const OtPlan& p, const TurnObservation& x, const WindRequest& base,
               OtTurnReport& r) noexcept
{
    Interval range{base.min_ground_mps, base.max_ground_mps};
    // The current bearing can include a lateral capture offset. Require it
    // in addition to the geometric tangent at entry and along the arc.
    auto now = base;
    now.climb_mps = x.climb_mps;
    const double vertical = 1. + std::max(0., x.climb_acceleration_mps2) / wing::g;
    now.min_tas_mps *= std::sqrt(vertical / std::max(.75, std::cos(x.bank_rad)));
    if (now.min_tas_mps > 150.) {
        r.constraints = static_cast<unsigned>(WindLimit::NoSpeedInterval) |
                        static_cast<unsigned>(WindLimit::LowAirspeed);
        r.flags |= OT_TURN_NO_SPEED;
        return true;
    }
    const auto current = solve_wind_triangle(now);
    if (current.status == WindStatus::Invalid)
        return false;
    r.constraints = current.flags;
    range.possible = current.feasible();
    if (range.possible)
        range.narrow(current.min_ground_mps, current.max_ground_mps);

    // For opposite turns in one raised-cosine window the curvature
    // derivative can span both signs. Twice the largest individual
    // gradient bounds the convolution, even for several short arcs.
    const double factor = (r.flags & OT_TURN_REVERSAL) ? 2. : 1.;
    double curvature = 0.;
    for (unsigned i = r.first_leg; i <= r.last_leg; ++i) {
        const auto& leg = p.leg[i];
        if (leg.path.kind != OT_ORBIT)
            continue;
        TurnWindRequest req{.wind = base,
                            .radius_m = leg.path.radius,
                            .sweep_rad = leg.length / std::abs(leg.path.radius),
                            .preview_half_width_m = r.preview_m,
                            .actual_bank_rad = x.bank_rad,
                            .max_roll_rate_rad_s = .12 / factor};
        req.wind.bearing_rad = leg.start_course;
        const auto arc = solve_turn_wind(req);
        if (arc.status == WindStatus::Invalid)
            return false;
        r.constraints |= arc.flags;
        range.possible &= arc.feasible();
        if (arc.feasible())
            range.narrow(arc.min_ground_mps, arc.max_ground_mps);
        curvature = std::max(curvature, 1. / std::abs(leg.path.radius));
    }
    if (!range.possible) {
        r.constraints |= static_cast<unsigned>(WindLimit::NoSpeedInterval);
        r.flags |= OT_TURN_NO_SPEED;
        return true;
    }
    r.min_ground_mps = range.low;
    r.max_ground_mps = range.high;
    // Inside a turn, keep a previously acceptable speed. Do not start a
    // new acceleration merely because a past headwind has dropped away.
    const bool rolling = r.distance_to_entry_m <= r.preview_m;
    const double a = x.previous_acceleration_mps2;
    const double hold = released_speed(x.previous_mps, a);
    r.goal_mps = std::clamp(rolling ? hold : p.speed, range.low, range.high);
    r.max_lateral_mps2 = curvature * r.goal_mps * r.goal_mps;
    r.max_roll_rate_rad_s = factor * r.max_lateral_mps2 * r.goal_mps / (wing::g * r.preview_m);
    return true;
}

double reserve(const SpeedChange& change) noexcept
{
    if (change.duration_s <= tolerance)
        return 0.;
    return change.peak_mps * (change.duration_s + reaction_s + capture_s);
}

bool check_room(const OtPlan& p, const TurnObservation& x, const WindRequest& base,
                OtTurnReport& r) noexcept
{
    const auto change = speed_change(x.previous_mps, x.previous_acceleration_mps2, r.goal_mps);
    const auto exit = speed_change(r.goal_mps, 0., p.speed);
    if (!change || !exit)
        return false;
    r.reference_motion_m = change->distance_m;
    if (change->minimum_mps < base.min_ground_mps - tolerance ||
        change->peak_mps > base.max_ground_mps + tolerance)
        r.flags |= OT_TURN_ENVELOPE;
    double demand = reserve(*change);

    // A reference already on speed is not evidence that the aircraft is.
    // Do not credit unobserved acceleration towards the required interval.
    const double observed = std::max(0., x.along_mps);
    const double nearest = std::clamp(observed, r.min_ground_mps, r.max_ground_mps);
    if (std::abs(observed - nearest) > tolerance) {
        const auto actual = speed_change(observed, 0., nearest);
        if (!actual)
            return false;
        r.measured_motion_m = actual->distance_m;
        if (reserve(*actual) > demand) {
            demand = reserve(*actual);
            r.flags |= OT_TURN_MEASURED;
        }
    }
    r.required_m = demand > 0. ? demand + r.preview_m : 0.;
    r.margin_m = r.distance_to_entry_m - r.required_m;
    if (r.margin_m < -tolerance)
        r.flags |= OT_TURN_ENTRY_SHORT;
    r.exit_required_m = reserve(*exit);
    if (r.exit_required_m > r.exit_room_m + tolerance)
        r.flags |= OT_TURN_EXIT_SHORT;
    return true;
}
} // namespace

std::optional<OtTurnReport> schedule_turns(const OtPlan& plan, const TurnObservation& x) noexcept
{
    if (!valid(plan, x))
        return std::nullopt;
    if (plan.wind_speed_margin_mps == 0.)
        return OtTurnReport{};
    auto r = window(plan, x);
    if (!r.flags)
        return r;
    if (x.rejoining)
        r.flags |= OT_TURN_REJOIN;
    const auto base = direction(plan, x);
    if (!intersect(plan, x, base, r))
        return std::nullopt;
    r.measured_along_mps = x.along_mps;
    r.speed_mps = x.previous_mps;
    r.acceleration_mps2 = x.previous_acceleration_mps2;
    if (!(r.flags & OT_TURN_NO_SPEED) && !check_room(plan, x, base, r))
        return std::nullopt;
    if (!x.authorized || x.along_mps < 20.)
        r.flags |= OT_TURN_NO_AUTHORITY;
    // If blocked, arrest a prior ramp. Never make a step to a sentinel
    // speed or to the first point of an infeasible interval.
    const bool hold = r.flags & (OT_TURN_NO_SPEED | OT_TURN_NO_AUTHORITY | OT_TURN_EXIT_SHORT);
    if (hold)
        wing::release_acceleration(r.speed_mps, r.acceleration_mps2);
    else
        wing::capture(r.speed_mps, r.acceleration_mps2, r.goal_mps, 0., acceleration, jerk, 40.,
                      75.);
    r.speed_mps = std::clamp(r.speed_mps, 40., 75.);
    if (r.speed_mps != plan.speed || r.acceleration_mps2 != 0.)
        r.flags |= OT_TURN_ADJUSTING;
    return r;
}

bool same_turn_report(const OtTurnReport& a, const OtTurnReport& b) noexcept
{
    return a.flags == b.flags && a.constraints == b.constraints && a.first_leg == b.first_leg &&
           a.last_leg == b.last_leg && a.turns == b.turns &&
           a.distance_to_entry_m == b.distance_to_entry_m && a.preview_m == b.preview_m &&
           a.exit_room_m == b.exit_room_m && a.min_ground_mps == b.min_ground_mps &&
           a.max_ground_mps == b.max_ground_mps && a.goal_mps == b.goal_mps &&
           a.speed_mps == b.speed_mps && a.acceleration_mps2 == b.acceleration_mps2 &&
           a.measured_along_mps == b.measured_along_mps &&
           a.reference_motion_m == b.reference_motion_m &&
           a.measured_motion_m == b.measured_motion_m && a.required_m == b.required_m &&
           a.margin_m == b.margin_m && a.exit_required_m == b.exit_required_m &&
           a.max_lateral_mps2 == b.max_lateral_mps2 &&
           a.max_roll_rate_rad_s == b.max_roll_rate_rad_s;
}
} // namespace opentriplex
