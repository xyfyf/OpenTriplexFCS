// SPDX-License-Identifier: GPL-3.0-or-later
// 在前一段直线提前变速，到切点后保持获选速度的连续性。
#include "TurnDirector.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace wing
{
namespace
{
bool manual(const OtSelection& selection) noexcept
{
    return selection.lateral || selection.vertical || selection.speed_mode;
}

std::optional<TurnOrder> order(const OtPlan& plan, unsigned leg, double progress,
                               const OtModeState& prior, const OtTrack& path,
                               const OtTrackSample& ground, double down, double bank, double floor,
                               bool ready) noexcept
{
    TurnOrder result{.course_rad = path.bearing, .height_m = plan.leg[leg].initial_h};
    const bool selected = prior.axes && !prior.wind_active;
    const bool changing = prior.axes & OT_SPEED_AXIS;
    if (prior.axes & OT_VERTICAL_AXIS) {
        // 切点只改变路径几何，不重置上一帧的高度和爬升率。
        const double up = prior.climb_mps;
        const double room = up > 0. ? 80. - prior.height_m : prior.height_m - 2.;
        if (!ok(prior.height_m, 2., 80.) || !bounded(up, 2.) || room + 1.e-10 < up * up)
            return std::nullopt;
        double height = prior.height_m;
        double climb = up;
        const bool joined = capture(height, climb, result.height_m, 0., 2., .5, 2., 80.);
        result.height_m = std::clamp(height, 2., 80.);
        result.climb_mps = climb;
        result.climb_accel_mps2 = std::clamp((climb - up) / dt, -.5, .5);
        if (!joined)
            result.rejoining = OT_VERTICAL_AXIS;
    }
    const opentriplex::TurnObservation input{
        .leg = leg,
        .progress_m = progress,
        .bearing_rad = path.bearing,
        .along_mps = path.along,
        .wind_north_mps = ground.wind_n,
        .wind_east_mps = ground.wind_e,
        .wind_down_mps = down,
        .bank_rad = bank,
        .level_tas_floor_mps = floor,
        .previous_mps = changing ? prior.speed_mps : plan.speed,
        .previous_acceleration_mps2 = changing ? prior.acceleration_mps2 : 0.,
        .authorized = ready,
        .climb_mps = result.climb_mps,
        .climb_acceleration_mps2 = result.climb_accel_mps2,
        .rejoining = selected};
    const auto turn = opentriplex::schedule_turns(plan, input);
    if (!turn)
        return std::nullopt;
    result.turn = *turn;
    return result;
}

bool usable(const OtModeState& s, uint32_t frame) noexcept
{
    if (s.axes > 7u || s.wind_active > 1u || s.path_lock > OT_GATE_LOCK ||
        ((s.axes & OT_LATERAL) && !bounded(s.course_rad, pi)))
        return false;
    if (s.wind_active && s.axes != OT_SPEED_AXIS)
        return false;
    return !(s.axes || s.path_lock) || (frame != s.frame && frame - s.frame < 0x80000000u);
}

void apply(const OtModeInput& input, const TurnOrder& command, OtModeState& state,
           OtSetpoint& route, OtModeReport& result) noexcept
{
    const auto& solution = command.turn;
    const bool selected = manual(input.selection);
    const bool moving = solution.flags & OT_TURN_ADJUSTING;
    // A held selection cannot re-enter on the next leg. The path takes
    // over the moving tangent now. Bank and yaw retain their own slews.
    // Height slews independently, including after the first tangent.
    unsigned lock = OT_SELECTION_UNLOCKED;
    if (selected)
        lock = state.path_lock == OT_CORRIDOR_LOCK ? OT_CORRIDOR_LOCK : OT_GATE_LOCK;
    unsigned reasons = selected ? unsigned(OT_SELECTION_INHIBITED | OT_GATE_APPROACH) : 0u;
    if (solution.flags & OT_TURN_REJOIN)
        reasons |= OT_SELECTION_INTERRUPTED;
    if (command.rejoining)
        reasons |= OT_REJOINING;
    state = {.frame = route.request.frame,
             .axes = command.rejoining | (moving ? unsigned(OT_SPEED_AXIS) : 0u),
             .path_lock = lock,
             .course_rad = command.course_rad,
             .height_m = command.height_m,
             .climb_mps = command.climb_mps,
             .speed_mps = solution.speed_mps,
             .acceleration_mps2 = solution.acceleration_mps2,
             .wind_active = unsigned(moving && !command.rejoining)};
    route.altitude = command.height_m;
    route.climb = command.climb_mps;
    route.climb_accel = command.climb_accel_mps2;
    route.speed = state.speed_mps;
    route.acceleration = state.acceleration_mps2;
    route.request.wind_blocked = opentriplex::turn_blocked(solution);
    result = {.rejoining = command.rejoining,
              .flags = reasons,
              .course_rad = state.course_rad,
              .ground_speed_mps = route.speed,
              .height_m = route.altitude,
              .climb_mps = route.climb,
              .turn = solution};
}
} // namespace

bool cruise_authority(const OtWing& state, const F11Sense& m) noexcept
{
    return state.mode == OT_WING && !state.returning && !state.protection &&
           !state.energy_guard.held && !state.flow.held && !state.poor && state.blend >= .90 &&
           state.lateral_blend >= .90 && state.heading_blend >= .90 && m.wing_fraction >= .80;
}

double level_tas_floor(const F11Sense& m) noexcept
{
    const double horizontal = std::hypot(m.nav.v[0] - m.wind[0], m.nav.v[1] - m.wind[1]);
    const double speed = std::hypot(horizontal, m.nav.v[2] - m.wind[2]);
    const double projection = std::clamp(m.speed / std::max(5., speed), .70, 1.);
    const double lift = .5 * m.density * area * cl_limit;
    return speed_margin * std::sqrt(m.mass * g / lift) / projection;
}

void inherit_director_reference(const F11Pilot& pilot, OtModeState& next) noexcept
{
    if (!pilot.yaw.active || pilot.last_selected >= 3u)
        return;
    const auto& prior = pilot.lane[pilot.last_selected].director;
    // A manual TAS or heading selection also depends on the local wind.
    // Starting from a losing ramp would spend more than one tick of jerk
    // on voter change, even when automatic wind control is disabled.
    if (!prior.axes && !next.axes && !prior.wind_active && !next.wind_active)
        return;
    // Only published references cross lanes. Do not replace this lane's
    // corridor/gate latch, sensor history or control integrators.
    const auto lock = next.path_lock;
    next = prior;
    next.path_lock = lock;
}

bool route_modes(const OtPlan& plan, OtModeState& state, const OtModeInput& data, double floor,
                 OtSetpoint& route, OtModeReport& guidance) noexcept
{
    if (route.leg >= plan.count || plan.count > OT_MAX_LEGS)
        return false;
    if (data.wind_speed_margin_mps == 0. || route.phase != OT_ENROUTE ||
        route.request.intent != OT_CRUISE || route.launch.flags ||
        plan.leg[route.leg].initial_h != plan.leg[route.leg].final_h)
        return ot_select_modes(&state, &data, &route, &guidance);
    if (!usable(state, route.request.frame) || route.request.wind_blocked ||
        route.speed != plan.speed || route.acceleration != 0. || route.climb != 0. ||
        route.climb_accel != 0. || data.established > 1u ||
        data.wind_speed_margin_mps != plan.wind_speed_margin_mps)
        return false;

    OtTrack track{};
    if (!ot_track(&plan.leg[route.leg].path, &data.ground, &track))
        return false;
    const auto command = order(plan, route.leg, route.progress, state, track, data.ground,
                               data.wind_down, data.bank_rad, floor, data.established != 0u);
    if (!command)
        return false;
    if (!command->turn.flags)
        return ot_select_modes(&state, &data, &route, &guidance);
    apply(data, *command, state, route, guidance);
    return true;
}

std::optional<TurnOrder> review_turn(const OtPlan& plan, const OtModeState& prior,
                                     const F11Sense& sample, const OtWing& state, unsigned leg,
                                     double bank) noexcept
{
    if (leg >= plan.count || plan.count > OT_MAX_LEGS)
        return std::nullopt;
    const auto& l = plan.leg[leg];
    const OtTrackSample ground{sample.nav.p[0], sample.nav.p[1], sample.nav.v[0], sample.nav.v[1],
                               sample.wind[0],  sample.wind[1],  plan.speed,      1.4};
    OtTrack track{};
    if (!ot_track(&l.path, &ground, &track))
        return std::nullopt;
    const double north = ground.north - l.path.north, east = ground.east - l.path.east;
    const double progress = l.path.kind == OT_LINE
                                ? north * std::cos(l.start_course) + east * std::sin(l.start_course)
                                : l.path.radius * wrap(track.course - l.start_course);
    return order(plan, leg, progress, prior, track, ground, sample.wind[2], bank,
                 level_tas_floor(sample), cruise_authority(state, sample));
}
} // namespace wing
