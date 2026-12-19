// SPDX-License-Identifier: GPL-3.0-or-later
// 整组保护协商 / One whole proposal must satisfy every supporting lane.
// There is no blending or clipping after the allocation check.
#include "ProtectionVote.hpp"
#include "TurnSchedule.hpp"
#include "WindResponse.hpp"
#include "wing_internal.h"
#include <cmath>

namespace wing
{
namespace
{
constexpr double climb_tolerance = .20;        // m/s
constexpr double acceleration_tolerance = .25; // m/s^2

Preference choose(bool first, bool second) noexcept
{
    if (first == second)
        return Preference::Either;
    return first ? Preference::First : Preference::Second;
}

bool compatible_energy(const OtWingCommand& a, const OtWingCommand& b) noexcept
{
    const auto& x = a.energy_guard;
    const auto& y = b.energy_guard;
    if ((a.climb_power.flags || b.climb_power.flags) && a.mode == OT_WING && b.mode == OT_WING &&
        x.history.active != y.history.active)
        return false;
    if (!x.history.held && !y.history.held &&
        !((a.climb_power.flags | b.climb_power.flags) & OT_CLIMB_POWER_LIMITED))
        return true;
    return x.history.active && y.history.active &&
           std::abs(x.permitted_mps - y.permitted_mps) <= climb_tolerance &&
           std::abs(a.vertical_accel - b.vertical_accel) <= acceleration_tolerance;
}

// Compare commanded climb and its signed feed. The vertical feedback
// acceleration also contains the measured climb error and may legitimately
// be positive while recovering from an uncommanded descent.
bool respects_climb(const OtWingCommand& proposal, const OtWingCommand& supporter) noexcept
{
    const auto& limit = supporter.climb_power;
    if (!limit.flags)
        return true;
    const double speed = proposal.energy_guard.permitted_mps;
    const double feed = proposal.climb_feed_mps2;
    if (!bounded(feed, .5))
        return false;
    return feed > 0. ? speed + dt * feed < limit.ceiling_mps : speed <= limit.ceiling_mps;
}

bool valid_boundary(const OtCorridorReport& report) noexcept
{
    if (report.boundary_side == 0)
        return !report.corrected && report.original_mps2 == report.boundary_mps2;
    return report.active && report.history.held &&
           (report.boundary_side == 1 || report.boundary_side == -1);
}

bool compatible_lateral(const OtCorridorReport& x, const OtCorridorReport& y) noexcept
{
    if (!valid_boundary(x) || !valid_boundary(y))
        return false;
    if (!x.history.held && !y.history.held)
        return true;
    const bool opposite = x.corrected && y.corrected && x.boundary_side != y.boundary_side;
    return x.active && y.active && !opposite &&
           std::abs(x.command_mps2 - y.command_mps2) <= acceleration_tolerance;
}

bool satisfies_boundary(const OtCorridorReport& limit, double command) noexcept
{
    // 贴边也有限制。A command exactly on the boundary needs no local
    // correction. Its peer must still respect the same one-sided limit.
    if (limit.boundary_side == 1)
        return command <= limit.boundary_mps2;
    if (limit.boundary_side == -1)
        return command >= limit.boundary_mps2;
    return limit.boundary_side == 0;
}

bool has_interval(const OtTurnReport& turn) noexcept
{
    return !(turn.flags & OT_TURN_NO_SPEED);
}

bool in_interval(double goal, const OtTurnReport& turn) noexcept
{
    return turn.min_ground_mps <= goal && goal <= turn.max_ground_mps;
}

bool valid_turn_reference(const OtPlan& plan, TurnReference reference) noexcept
{
    const auto& route = reference.route;
    const auto& r = reference.guidance.turn;
    // Match the group to the immutable flight plan. Geometry is checked
    // here without rebuilding any wind triangle inside the voter.
    if (!(r.flags & OT_TURN_ACTIVE) || !r.turns || r.first_leg > r.last_leg ||
        plan.count > OT_MAX_LEGS || r.last_leg >= plan.count || route.leg >= plan.count ||
        plan.leg[r.first_leg].path.kind != OT_ORBIT || plan.leg[r.last_leg].path.kind != OT_ORBIT ||
        plan.leg[route.leg].path.kind != route.request.path.kind ||
        bool(r.flags & OT_TURN_INSIDE) != (route.request.path.kind == OT_ORBIT) ||
        bool(r.flags & OT_TURN_ROLLOUT) != (r.first_leg < route.leg) ||
        bool(r.flags & OT_TURN_GROUP) != (r.turns > 1u) ||
        (r.turns == 1u) != (r.first_leg == r.last_leg) || r.turns > r.last_leg - r.first_leg + 1u ||
        !(r.preview_m > 0.) || route.phase != OT_ENROUTE || route.request.intent != OT_CRUISE ||
        route.speed != r.speed_mps || route.acceleration != r.acceleration_mps2 ||
        reference.guidance.ground_speed_mps != r.speed_mps ||
        bool(route.request.wind_blocked) != opentriplex::turn_blocked(r))
        return false;
    if (!has_interval(r))
        return r.goal_mps == 0. && r.min_ground_mps == 0. && r.max_ground_mps == 0.;
    return r.min_ground_mps >= 40. && r.max_ground_mps <= 75. &&
           r.min_ground_mps >= plan.speed - plan.wind_speed_margin_mps &&
           r.max_ground_mps <= plan.speed + plan.wind_speed_margin_mps &&
           in_interval(r.goal_mps, r);
}

// 预瞄窗边界 / A straight and a newly visible turn may agree only
// while both still issue the unchanged, authorized route reference.
bool unchanged_crossing(const OtPlan& plan, TurnReference arc, TurnReference line) noexcept
{
    const auto& turn = arc.guidance.turn;
    const auto& wind = line.guidance.wind;
    constexpr unsigned transition = OT_TURN_ADJUSTING | OT_TURN_NO_AUTHORITY | OT_TURN_REJOIN;
    return valid_turn_reference(plan, arc) && !opentriplex::turn_blocked(turn) &&
           !(turn.flags & transition) && !line.route.request.wind_blocked &&
           arc.route.request.path.kind == OT_LINE && line.route.request.path.kind == OT_LINE &&
           !(arc.guidance.selected | line.guidance.selected | arc.guidance.rejoining |
             line.guidance.rejoining) &&
           wind.status == OT_WIND_NOMINAL && wind.planned_mps == plan.speed &&
           line.guidance.ground_speed_mps == line.route.speed &&
           wind.min_ground_mps <= plan.speed && plan.speed <= wind.max_ground_mps &&
           wind.planned_mps == wind.goal_mps && wind.goal_mps == line.route.speed &&
           line.route.speed == turn.goal_mps && turn.speed_mps == turn.goal_mps &&
           turn.acceleration_mps2 == 0. && line.route.acceleration == 0.;
}

// 出弯窗口 / A completed arc can leave the shared preview between
// two measurements of the same leg. Use the actual intervening lengths
// to verify that exactly this outgoing arc crossed the window edge.
bool cleared_arc(const OtPlan& plan, TurnReference before, TurnReference after) noexcept
{
    const auto& x = before.guidance.turn;
    const auto& y = after.guidance.turn;
    const unsigned leg = before.route.leg;
    if (!(x.flags & OT_TURN_ROLLOUT) || x.first_leg >= leg || x.first_leg >= y.first_leg ||
        x.last_leg != y.last_leg || x.turns != y.turns + 1u)
        return false;
    for (unsigned i = x.first_leg + 1u; i < y.first_leg; ++i)
        if (plan.leg[i].path.kind != OT_LINE)
            return false;
    double retained = before.route.progress;
    double cleared = after.route.progress;
    for (unsigned i = leg; i > x.first_leg + 1u; --i) {
        retained += plan.leg[i - 1u].length;
        cleared += plan.leg[i - 1u].length;
    }
    return retained < x.preview_m && cleared >= x.preview_m;
}

bool same_turn_group(const OtPlan& plan, TurnReference a, TurnReference b) noexcept
{
    const auto& x = a.guidance.turn;
    const auto& y = b.guidance.turn;
    if (a.route.leg != b.route.leg || x.preview_m != y.preview_m ||
        ((x.flags ^ y.flags) & OT_TURN_INSIDE))
        return false;
    if (x.first_leg != y.first_leg)
        return x.first_leg < y.first_leg ? cleared_arc(plan, a, b) : cleared_arc(plan, b, a);
    return x.last_leg == y.last_leg && x.turns == y.turns &&
           !((x.flags ^ y.flags) & OT_TURN_REVERSAL);
}
} // namespace

bool compatible_guards(const OtWingCommand& a, const OtWingCommand& b, bool two_remaining) noexcept
{
    constexpr unsigned guard_bits = OT_ENERGY_DEFICIT | OT_CORRIDOR_HELD | OT_CORRIDOR_RESTRICTED;
    if (!two_remaining && ((a.flags ^ b.flags) & guard_bits))
        return false;
    // A pair that agrees on a signed wind correction can retain it when
    // the third source is missing. With only two lanes left, permit the
    // uncorrected command if it respects both forecast limits.
    const bool a_steers = a.wind_response.correction_rad_s != 0.;
    const bool b_steers = b.wind_response.correction_rad_s != 0.;
    if (!two_remaining && a_steers != b_steers &&
        ((a.wind_response.trend.flags ^ b.wind_response.trend.flags) & OT_WIND_TREND_ACTIVE))
        return false;
    return compatible_energy(a, b) && compatible_lateral(a.corridor, b.corridor) &&
           compatible_wind(a.wind_response, b.wind_response);
}

bool respects_guards(const OtWingCommand& proposal, const OtWingCommand& supporter) noexcept
{
    const auto& energy = supporter.energy_guard.history;
    return (!energy.held || (proposal.energy_guard.permitted_mps <= energy.ceiling_mps &&
                             proposal.climb_feed_mps2 <= 0.)) &&
           respects_climb(proposal, supporter) && respects_forecast(proposal, supporter) &&
           satisfies_boundary(supporter.corridor, proposal.corridor.command_mps2);
}

Preference compare_protection(const OtWingCommand& a, const OtWingCommand& b,
                              bool two_remaining) noexcept
{
    if (!compatible_guards(a, b, two_remaining))
        return Preference::Conflict;
    const bool first = respects_guards(a, b);
    const bool second = respects_guards(b, a);
    if (!first && !second)
        return Preference::Conflict;
    if (first != second)
        return choose(first, second);

    // Both whole proposals are admissible. A preference for reporting
    // an active latch cannot override a hard constraint on another axis.
    const auto& x = a.energy_guard;
    const auto& y = b.energy_guard;
    auto climb = choose(x.history.held, y.history.held);
    if (climb == Preference::Either && (x.limiting || y.limiting))
        climb = choose(x.permitted_mps < y.permitted_mps, y.permitted_mps < x.permitted_mps);
    auto steer = choose(a.corridor.reasons != 0, b.corridor.reasons != 0);
    if (steer == Preference::Either)
        steer = choose(a.corridor.history.held, b.corridor.history.held);
    if (climb == Preference::Either)
        return steer;
    return steer == Preference::Either || climb == steer ? climb : Preference::Either;
}

bool compatible_turns(const OtPlan& plan, TurnReference a, TurnReference b,
                      bool two_remaining) noexcept
{
    const auto& x = a.guidance.turn;
    const auto& y = b.guidance.turn;
    if (!x.flags || !y.flags) {
        if (!x.flags && !y.flags)
            return true;
        return x.flags ? unchanged_crossing(plan, a, b) : unchanged_crossing(plan, b, a);
    }
    // A missing interval, an arrested exit and a late moving reference
    // require different actions, even if all three raised a wind alert.
    constexpr unsigned stops = OT_TURN_NO_SPEED | OT_TURN_EXIT_SHORT;
    const unsigned difference = x.flags ^ y.flags;
    if (!valid_turn_reference(plan, a) || !valid_turn_reference(plan, b) ||
        !same_turn_group(plan, a, b) || (difference & stops) ||
        opentriplex::turn_blocked(x) != opentriplex::turn_blocked(y) ||
        (!two_remaining && (difference & OT_TURN_NO_AUTHORITY)))
        return false;
    return !has_interval(x) ||
           (x.min_ground_mps <= y.max_ground_mps && y.min_ground_mps <= x.max_ground_mps);
}

bool respects_turn(TurnReference proposal, TurnReference supporter) noexcept
{
    const auto& command = proposal.guidance.turn;
    const auto& limit = supporter.guidance.turn;
    // Compatibility already screened unchanged straight/turn boundaries.
    if (!command.flags || !limit.flags)
        return true;
    if ((limit.flags & OT_TURN_NO_AUTHORITY) && !(command.flags & OT_TURN_NO_AUTHORITY))
        return false;
    // 区间约束最终目标。The issued speed may still be outside the
    // interval during a jerk-limited approach. Zero denotes no solution.
    return !has_interval(limit) ? !has_interval(command) : in_interval(command.goal_mps, limit);
}
} // namespace wing
