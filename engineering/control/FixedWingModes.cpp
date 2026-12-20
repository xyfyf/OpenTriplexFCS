// SPDX-License-Identifier: GPL-3.0-or-later
// Selected modes are a temporary overlay on a route. The route keeps
// sequencing from measured position while the director shapes references.
// The pilot still applies the same energy limits, allocation and vote.
#include "modes.h"
#include "wing_internal.h"
#include "WindDirector.hpp"
#include "WindTriangle.hpp"
#include "CorridorProtection.hpp"
#include "RollBudget.hpp"
#include "PathRetiming.hpp"
#include "SpeedChange.hpp"

namespace wing
{
namespace
{
constexpr double max_climb = 2.0;        // m/s
constexpr double vertical_limit = 0.5;   // m/s^2
constexpr double horizontal_limit = opentriplex::speed_change_acceleration_mps2;
constexpr double jerk_limit = opentriplex::speed_change_jerk_mps3;
constexpr double lateral_budget = 1.0;   // reserve 0.4 m/s^2 for tracking

unsigned requested(const OtSelection& s)
{
    unsigned axes = 0;
    if (s.lateral != OT_LNAV)
        axes |= OT_LATERAL;
    if (s.vertical != OT_VNAV)
        axes |= OT_VERTICAL_AXIS;
    if (s.speed_mode != OT_PLAN_SPEED)
        axes |= OT_SPEED_AXIS;
    return axes;
}

bool valid_selection(const OtSelection& s)
{
    if (s.lateral > OT_HEADING_SELECT || s.vertical > OT_VERTICAL_SPEED ||
        s.speed_mode > OT_TRUE_AIRSPEED)
        return false;
    if (s.lateral && !bounded(s.angle_rad, pi))
        return false;
    if (s.vertical && !ok(s.height_m, 2., 80.))
        return false;
    if (s.vertical == OT_VERTICAL_SPEED && !ok(fabs(s.vertical_mps), .05, max_climb))
        return false;
    return !s.speed_mode || ok(s.speed_mps, 40., 75.);
}

bool stoppable_height(double height, double climb)
{
    if (!ok(height, 2., 80.) || !bounded(climb, max_climb))
        return false;
    // The last accepted output can become the first braking frame.
    // Match the available stopping distance and tolerance in returning().
    const double room = climb > 0. ? 80. - height : height - 2.;
    return room + 1.e-10 >= climb * climb / (2. * vertical_limit);
}

bool valid_state(const OtModeState& s)
{
    if (s.axes > 7u || s.path_lock > OT_GATE_LOCK || s.wind_active > 1u ||
        (s.wind_active && (s.axes != OT_SPEED_AXIS || !ok(s.speed_mps, 40., 75.))))
        return false;
    if ((s.axes & OT_LATERAL) && !bounded(s.course_rad, pi))
        return false;
    if ((s.axes & OT_VERTICAL_AXIS) && !stoppable_height(s.height_m, s.climb_mps))
        return false;
    if (s.axes & OT_SPEED_AXIS) {
        const double low = s.wind_active ? 40. : 38.;
        const double high = s.wind_active ? 75. : 77.;
        const double release = opentriplex::released_speed(s.speed_mps, s.acceleration_mps2);
        if (!ok(s.speed_mps, low, high) || !bounded(s.acceleration_mps2, horizontal_limit) ||
            !ok(release, low - 1.e-9, high + 1.e-9))
            return false;
    }
    return true;
}

bool valid_inputs(const OtModeInput& x, const OtSetpoint& route)
{
    const auto& t = x.ground;
    return x.established <= 1u && x.corridor_held <= 1u && bounded(x.bank_rad, .70) &&
           valid_corridor_limits(route.request.corridor) && ok(x.min_tas_mps, 0., 150.) &&
           ok(x.wind_speed_margin_mps, 0., 12.) && route.request.wind_blocked <= 1u &&
           ok(x.distance_to_gate, -320000., 320000.) && bounded(x.wind_down, 30.) &&
           bounded(t.wind_n, 30.) && bounded(t.wind_e, 30.) && bounded(t.north, 50000.) &&
           bounded(t.east, 50000.) && bounded(t.vn, 100.) && bounded(t.ve, 100.) &&
           route.phase <= OT_HOLD && route.request.intent <= OT_INHIBIT &&
           bounded(route.cross_track, 150.) && stoppable_height(route.altitude, route.climb) &&
           bounded(route.climb_accel, vertical_limit) && ok(route.speed, 0., 80.) &&
           bounded(route.acceleration, 3.);
}

struct WindSolution {
    double course;
    double ground_speed;
};

// A selected heading points the nose into the air mass. A selected track
// specifies the direction of the ground vector. Applying the same wind
// correction to both would count drift twice.
bool resolve_wind(const OtSelection& s, const OtModeInput& x, const OtSetpoint& route,
                  double route_bearing, WindSolution& goal)
{
    const bool heading = s.lateral == OT_HEADING_SELECT;
    const bool tas = s.speed_mode == OT_TRUE_AIRSPEED;
    const double direction = s.lateral == OT_LNAV ? route_bearing : s.angle_rad;
    const double n = cos(direction), e = sin(direction);
    const double along = x.ground.wind_n * n + x.ground.wind_e * e;
    const double across = x.ground.wind_e * n - x.ground.wind_n * e;
    const double vertical = route.climb + x.wind_down;
    const double speed = s.speed_mode == OT_PLAN_SPEED ? route.speed : s.speed_mps;
    goal = {direction, speed};
    if (heading) {
        const double square = speed * speed - (tas ? vertical * vertical : across * across);
        if (square <= 0.)
            return false;
        const double air = sqrt(square) - (tas ? 0. : along);
        if (air < 5. || air + along < 5.)
            return false;
        goal.course = wrap(direction + atan2(across, air + along));
        goal.ground_speed = hypot(air + along, across);
        if (fabs(wrap(goal.course - direction)) > max_crab)
            return false;
    } else {
        if (tas) {
            const double square = speed * speed - vertical * vertical - across * across;
            if (square <= 0.)
                return false;
            goal.ground_speed = along + sqrt(square);
        }
        const double forward = goal.ground_speed - along;
        if (forward < 5. || fabs(atan2(across, forward)) > max_crab)
            return false;
    }
    return ok(goal.ground_speed, 40. - 1.e-9, 75. + 1.e-9);
}

void height_reference(OtModeState& state, unsigned selected, const OtSelection& s,
                      OtSetpoint& route, OtModeReport& result)
{
    const bool engaged = (selected & OT_VERTICAL_AXIS) != 0u;
    if (!(state.axes & OT_VERTICAL_AXIS)) {
        state.height_m = route.altitude;
        state.climb_mps = route.climb;
        if (!engaged)
            return;
    }
    const double target = engaged ? s.height_m : route.altitude;
    const double peak =
        engaged && s.vertical == OT_VERTICAL_SPEED ? fabs(s.vertical_mps) : max_climb;
    const double previous = state.climb_mps;
    const bool captured = capture(state.height_m, state.climb_mps, target,
                                  engaged ? 0. : route.climb, peak, vertical_limit, 2., 80.);
    // Round-off at the physical edge must not turn a valid capture into
    // a path rejection. A reference moving toward the edge still needs
    // room for a subsequent brake request.
    state.height_m = clamp(state.height_m, 2., 80.);
    if (!engaged && !captured)
        result.rejoining |= OT_VERTICAL_AXIS;
    if (engaged && captured)
        result.flags |= OT_HEIGHT_CAPTURED;
    route.altitude = state.height_m;
    route.climb = state.climb_mps;
    route.climb_accel = clamp((state.climb_mps - previous) / dt, -vertical_limit, vertical_limit);
}

void speed_reference(OtModeState& state, unsigned selected, const WindSolution& goal,
                     OtSetpoint& route, OtModeReport& result)
{
    const bool engaged = (selected & OT_SPEED_AXIS) != 0u;
    if (!(state.axes & OT_SPEED_AXIS)) {
        state.speed_mps = route.speed;
        state.acceleration_mps2 = route.acceleration;
        if (!engaged)
            return;
    }
    const double target = engaged ? clamp(goal.ground_speed, 40., 75.) : route.speed;
    bool captured = false;
    if (!engaged && (result.flags & OT_SELECTION_RELEASE_LIMIT) &&
        state.acceleration_mps2 != 0.) {
        // A rejected selection must not spend a second jerk increment or
        // accelerate further towards a nominal speed beyond the wind limit.
        release_acceleration(state.speed_mps, state.acceleration_mps2);
    } else {
        captured = capture(state.speed_mps, state.acceleration_mps2, target,
                           engaged ? 0. : route.acceleration, horizontal_limit, jerk_limit, 38.,
                           77.);
    }
    if (!engaged && !captured)
        result.rejoining |= OT_SPEED_AXIS;
    if (fabs(target - state.speed_mps) > .001)
        result.flags |= OT_SPEED_LIMITED;
    route.speed = state.speed_mps;
    route.acceleration = state.acceleration_mps2;
}

void course_reference(OtModeState& state, unsigned selected, const OtTrack& nominal,
                      const OtTrackSample& sample, const WindSolution& goal, OtSetpoint& route,
                      OtModeReport& result)
{
    const bool engaged = (selected & OT_LATERAL) != 0u;
    result.course_rad = nominal.bearing;
    // Drop an outward moving tangent immediately after a corridor veto.
    // Bank and yaw still have their own slew limits. Keep shaping height
    // and speed independently of this lateral decision.
    if (!engaged && (state.path_lock == OT_CORRIDOR_LOCK || (result.flags & OT_PATH_GUARD))) {
        state.course_rad = nominal.bearing;
        return;
    }
    if (!(state.axes & OT_LATERAL)) {
        state.course_rad = nominal.bearing;
        if (!engaged)
            return;
    }
    const double target = engaged ? goal.course : nominal.bearing;
    // The TAS conversion needs the course that will actually be sent.
    // Bound the pending speed update before solving that wind triangle.
    const bool shaping_speed = ((selected | state.axes) & OT_SPEED_AXIS) != 0u;
    const double max_speed = shaping_speed ? state.speed_mps + horizontal_limit * dt : route.speed;
    const double speed = fmax(max_speed, hypot(sample.vn, sample.ve));
    const double step = lateral_budget * dt / speed;
    const double error = wrap(target - state.course_rad);
    if (!engaged && fabs(error) <= step) {
        state.course_rad = target;
        return;
    }
    if (!engaged)
        result.rejoining |= OT_LATERAL;
    if (fabs(error) > step)
        result.flags |= OT_COURSE_LIMITED;
    state.course_rad = wrap(state.course_rad + clamp(error, -step, step));
    // Use a moving tangent through this lane's measured position. Cross
    // track for the underlying route remains available for corridor checks.
    route.request.path = {OT_TANGENT, sample.north, sample.east, state.course_rad, 0., 0.};
    route.request.turn = {};
    result.course_rad = state.course_rad;
}

unsigned speed_restriction(const OtModeInput& x, double course, double ground, double climb)
{
    // A reachable destination does not guarantee that the intermediate
    // ground vector respects the permitted drift and forward component.
    const auto fit = opentriplex::solve_wind_triangle({.bearing_rad = course,
                                                       .wind_north_mps = x.ground.wind_n,
                                                       .wind_east_mps = x.ground.wind_e,
                                                       .wind_down_mps = x.wind_down,
                                                       .climb_mps = climb,
                                                       .ground_mps = ground,
                                                       .min_ground_mps = 38.,
                                                       .max_ground_mps = 77.,
                                                       .min_tas_mps = x.min_tas_mps});
    if (fit.status == opentriplex::WindStatus::Invalid ||
        fit.has(opentriplex::WindLimit::Forward) || fit.has(opentriplex::WindLimit::Drift))
        return OT_WIND_UNREACHABLE;
    if (fit.requested_tas_mps < x.min_tas_mps - 1.e-9)
        return OT_SELECTION_LOW_AIRSPEED;
    if (fit.requested_tas_mps > max_tas_target + 1.e-9)
        return OT_SELECTION_HIGH_AIRSPEED;
    return 0u;
}

// Hold the current tangent and wind fixed. The minimum speed excursion
// before acceleration reaches zero is a*abs(a)/(2*jerk). On a geometric
// climb use the slope at this station, not a second advance of the route.
unsigned release_limit(const OtModeInput& input, const OtSetpoint& route, double course,
                       bool geometric, double speed, double acceleration)
{
    if (acceleration == 0.)
        return 0u;
    const double released = opentriplex::released_speed(speed, acceleration);
    double climb = route.climb;
    if (geometric && has_profile(route)) {
        opentriplex::VerticalPathReport path{};
        if (!profile_at(route, released, 0., path) || !path.within_limits())
            return OT_SELECTION_RELEASE_LIMIT | OT_VERTICAL_PATH_LIMIT;
        climb = path.climb_mps;
    }
    const unsigned reason = speed_restriction(input, course, released, climb);
    return reason ? reason | OT_SELECTION_RELEASE_LIMIT : 0u;
}

// Selecting TAS on a slope couples horizontal speed and climb. Rebuild
// the triangle at the prospective vertical rate. The bounded iteration
// also covers selected heading, where the ground bearing is not given.
unsigned wind_goal(const OtSelection& choice, const OtModeInput& input, const OtSetpoint& route,
                   double bearing, bool geometric, WindSolution& solution)
{
    OtSetpoint next = route;
    const bool coupled = geometric && has_profile(route);
    for (unsigned pass = 0; pass < 10u; ++pass) {
        if (!resolve_wind(choice, input, next, bearing, solution))
            return OT_WIND_UNREACHABLE;
        if (choice.speed_mode != OT_PLAN_SPEED &&
            !speed_admissible(route, solution.ground_speed, horizontal_limit))
            return OT_VERTICAL_PATH_LIMIT;
        if (!coupled)
            return 0u;
        opentriplex::VerticalPathReport path{};
        if (!profile_at(route, solution.ground_speed, 0., path) || !path.within_limits())
            return OT_VERTICAL_PATH_LIMIT;
        if (choice.speed_mode != OT_TRUE_AIRSPEED || fabs(path.climb_mps - next.climb) < 1.e-10)
            return 0u;
        next.climb = path.climb_mps;
    }
    return OT_WIND_UNREACHABLE;
}

// A cancelled, expired or inhibited selection can still be flying a
// moving tangent while it rejoins. Check that tangent on the original
// route even when admission has already rejected the new selection.
unsigned corridor_guard(const OtModeInput& x, const OtSetpoint& route, const OtTrack& nominal)
{
    const auto& guard = route.request.corridor;
    const double width = guard.half_width_m > 0. ? fmin(40., .8 * guard.half_width_m) : 40.;
    const auto roll =
        opentriplex::roll_observation(nominal.course, x.bank_rad, g + fmax(0., route.climb_accel),
                                      x.ground.wind_n, x.ground.wind_e);
    const auto budget = opentriplex::assess_roll_budget(
        {.error_m = nominal.error,
         .along_mps = nominal.along,
         .across_mps = nominal.across,
         .curvature_per_m = nominal.curvature,
         .lateral_limit_mps2 = fmin(x.ground.lateral_budget, lateral_budget),
         .half_width_m = width,
         .response_s = fmax(1.5, guard.response_s)},
        roll);
    const auto& capture = budget.capture;
    if (!x.corridor_held && !capture.restricted() && capture.margin_m > 0. &&
        fabs(route.cross_track) < width)
        return 0u;
    unsigned reasons = OT_PATH_GUARD;
    if (budget.wind_projection == 0. && capture.has(opentriplex::CaptureLimit::NoAuthority))
        reasons |= OT_WIND_UNREACHABLE;
    return reasons;
}

unsigned shape_references(OtModeState& state, unsigned axes, const OtModeInput& input,
                          const OtTrack& nominal, OtSetpoint& route, OtModeReport& result)
{
    const auto& selection = input.selection;
    const auto previous = state;
    const bool geometric = !((axes | state.axes) & OT_VERTICAL_AXIS);
    height_reference(state, axes, selection, route, result);
    const double initial_climb_accel = route.climb_accel;
    if ((axes | state.axes) & OT_LATERAL) {
        // Include the acceleration of this height selection or rejoin.
        // A new lateral request is rejected as a unit. A stale tangent
        // alone must not cancel a valid speed or altitude selection.
        unsigned guard = corridor_guard(input, route, nominal);
        if (state.path_lock == OT_CORRIDOR_LOCK)
            guard |= OT_PATH_GUARD;
        if (guard && (axes & OT_LATERAL))
            return guard;
        result.flags |= guard;
    }
    WindSolution wind{};
    if (axes) {
        const auto reason = wind_goal(selection, input, route, nominal.bearing, geometric, wind);
        if (reason)
            return reason;
        auto destination = route;
        destination.speed = wind.ground_speed;
        destination.acceleration = 0.;
        if (geometric && !retime(destination))
            return OT_VERTICAL_PATH_LIMIT;
        const unsigned limit =
            speed_restriction(input, wind.course, wind.ground_speed, destination.climb);
        if (limit)
            return limit;
    }
    course_reference(state, axes, nominal, input.ground, wind, route, result);
    // Validate the destination first, then use the current ground track
    // for TAS during a turn or a lateral rejoin. A heading selection has
    // already been converted to a ground track by the first triangle.
    if ((axes & OT_SPEED_AXIS) && selection.speed_mode == OT_TRUE_AIRSPEED &&
        wind.course != result.course_rad) {
        auto tangent = selection;
        tangent.lateral = OT_TRACK_SELECT;
        tangent.angle_rad = result.course_rad;
        const auto reason = wind_goal(tangent, input, route, nominal.bearing, geometric, wind);
        if (reason)
            return reason;
    }
    speed_reference(state, axes, wind, route, result);
    if (has_profile(route) && !(axes & OT_VERTICAL_AXIS)) {
        if (!retime(route))
            return OT_VERTICAL_PATH_LIMIT;
        // Rejoin a moving target from the original history. Do not
        // spend the vertical acceleration allowance twice in one tick.
        state.height_m = previous.height_m;
        state.climb_mps = previous.climb_mps;
        result.rejoining &= ~unsigned(OT_VERTICAL_AXIS);
        height_reference(state, axes, selection, route, result);
        if (!(result.rejoining & OT_VERTICAL_AXIS) && !retime(route))
            return OT_VERTICAL_PATH_LIMIT;
        // Changing speed on a slope also changes the upward acceleration
        // and hence the drift while the bank reverses. Recheck the final
        // candidate against the mission line, never the moving tangent.
        if (route.request.path.kind == OT_TANGENT && route.climb_accel != initial_climb_accel) {
            if (const auto guard = corridor_guard(input, route, nominal))
                return guard;
        }
    }
    if (axes) {
        // An admissible destination can still require an inadmissible
        // intermediate state while course, speed and height are slewing.
        const unsigned limit =
            speed_restriction(input, result.course_rad, route.speed, route.climb);
        if (limit)
            return limit;
        if ((axes | previous.axes) & OT_SPEED_AXIS) {
            // A sign change within this tick can hide the extremum at
            // both endpoints. Check both sides of the reference update.
            if (previous.axes & OT_SPEED_AXIS)
                if (const auto reason = release_limit(input, route, result.course_rad, geometric,
                                                      previous.speed_mps, previous.acceleration_mps2))
                    return reason;
            if (const auto reason = release_limit(input, route, result.course_rad, geometric,
                                                  route.speed, route.acceleration))
                return reason;
        }
    }
    result.selected = axes;
    return 0u;
}

unsigned admission(OtModeState& state, const OtModeInput& x, const OtSetpoint& route,
                   const OtTrack& nominal, OtModeReport& result)
{
    const OtSelection& s = x.selection;
    const unsigned axes = requested(s);
    if (!axes) {
        state.path_lock = OT_SELECTION_UNLOCKED;
        return 0;
    }
    if (!(axes & OT_LATERAL) && state.path_lock == OT_CORRIDOR_LOCK)
        state.path_lock = OT_SELECTION_UNLOCKED;
    if (!valid_selection(s)) {
        result.flags |= OT_SELECTION_INVALID;
        return 0;
    }
    if (route.request.frame - s.issued_frame > OT_SELECTION_MAX_AGE) {
        result.flags |= OT_SELECTION_EXPIRED;
        return 0;
    }
    if (!x.established || route.request.intent != OT_CRUISE || nominal.along < 20.) {
        result.flags |= OT_SELECTION_INHIBITED;
        return 0;
    }
    // Keep space for rejoining before a turn or the scheduled brake gate.
    // The watchdog is deliberately conservative. It is not a reachability
    // proof for off-route flight or an authorization to skip a fix.
    const double speed = fmax(route.speed, state.speed_mps);
    const double recovery = fmax(fabs(state.height_m - route.altitude) / max_climb + 9.,
                                 fabs(state.speed_mps - route.speed) / horizontal_limit + 5.);
    if (state.path_lock == OT_GATE_LOCK || x.distance_to_gate <= speed * fmax(16., recovery)) {
        // A decelerating rejoin can shrink the computed recovery distance
        // faster than the distance to the gate. Do not re-engage a held
        // selection as a result of that change.
        if (state.axes)
            state.path_lock = OT_GATE_LOCK;
        result.flags |= OT_GATE_APPROACH;
        return 0;
    }
    if (s.vertical == OT_VERTICAL_SPEED &&
        (s.height_m - state.height_m) * s.vertical_mps < -1.e-5) {
        result.flags |= OT_SELECTION_INVALID;
        return 0;
    }
    return axes;
}
} // namespace
} // namespace wing

extern "C" bool ot_select_modes(OtModeState *state, const OtModeInput *input, OtSetpoint *target,
                                OtModeReport *report)
{
    using namespace wing;
    if (!state || !input || !target || !report || target->request.wind_blocked ||
        !valid_state(*state) || !valid_inputs(*input, *target) || !matches_profile(*target))
        return false;
    OtModeState next = *state;
    OtSetpoint route = *target;
    OtModeReport result{};
    const auto& x = *input;
    const auto frame = route.request.frame;
    if ((next.axes || next.path_lock) &&
        (frame - next.frame == 0 || frame - next.frame >= UINT32_C(0x80000000)))
        return false;
    OtTrack nominal{};
    if (!valid_preview(route.request) ||
        !guided_track(route.request.path, x.ground, route.request.turn, nominal))
        return false;
    result.course_rad = nominal.bearing;
    const bool loiter = route.phase == OT_LOITER && route.request.path.kind == OT_ORBIT;
    const bool straight = route.phase == OT_ENROUTE && route.request.path.kind == OT_LINE;
    const bool automatic = (straight || loiter) && (loiter || !requested(x.selection)) &&
                           x.wind_speed_margin_mps > 0. && (!next.axes || next.wind_active) &&
                           route.climb == 0. && route.climb_accel == 0.;
    if (automatic) {
        if (loiter && requested(x.selection))
            result.flags |= OT_SELECTION_INHIBITED;
        else
            next.path_lock = OT_SELECTION_UNLOCKED;
        if (!wind_reference(next, x, nominal, route, result))
            return false;
    } else if (!straight && (loiter || route.phase == OT_ENROUTE) &&
               route.request.path.kind == OT_ORBIT && route.request.intent == OT_CRUISE &&
               next.axes) {
        // No managed speed authority on this arc. The last selected
        // speed and height cannot jump to trim at a tangent. The route
        // regains lateral ownership, with normal bank and heading limits.
        if (!ok(route.speed, 40., 75.) || route.acceleration != 0. || route.climb != 0. ||
            route.climb_accel != 0.)
            return false;
        result.flags |= OT_SELECTION_INTERRUPTED;
        if (requested(x.selection))
            result.flags |= OT_SELECTION_INHIBITED;
        next.path_lock = requested(x.selection) ? OT_GATE_LOCK : OT_SELECTION_UNLOCKED;
        next.wind_active = 0;
        next.course_rad = nominal.bearing;
        height_reference(next, 0u, x.selection, route, result);
        speed_reference(next, 0u, {}, route, result);
        next.axes = result.rejoining;
        if (result.rejoining)
            result.flags |= OT_REJOINING;
    } else if (!straight) {
        if (requested(x.selection))
            result.flags |= OT_SELECTION_INHIBITED;
        if (next.axes)
            result.flags |= OT_SELECTION_INTERRUPTED;
        // A still-held selection must not re-enter on the next straight
        // leg merely because an intervening arc cleared its shaping state.
        const bool corridor_lock =
            (requested(x.selection) & OT_LATERAL) && next.path_lock == OT_CORRIDOR_LOCK;
        const bool keep_lock =
            requested(x.selection) && (next.axes || next.path_lock == OT_GATE_LOCK);
        next = {};
        if (keep_lock)
            next.path_lock = OT_GATE_LOCK;
        else if (corridor_lock)
            next.path_lock = OT_CORRIDOR_LOCK;
    } else {
        if (!ok(route.speed, 40., 75.) || route.request.intent != OT_CRUISE)
            return false;
        next.wind_active = 0; // retain the speed axis for a bumpless manual transfer
        if (!(next.axes & OT_VERTICAL_AXIS))
            next.height_m = route.altitude;
        if (!(next.axes & OT_SPEED_AXIS))
            next.speed_mps = route.speed;
        unsigned axes = admission(next, x, route, nominal, result);
        auto baseline = next;
        unsigned reasons = result.flags;
        // At most two distinct vetoes: a new selection and an unsafe
        // lateral rejoin. Each is removed once. Always restart from the
        // last publication so neither rate limit advances twice.
        for (unsigned trial = 0; trial < 3u; ++trial) {
            const unsigned veto = shape_references(next, axes, x, nominal, route, result);
            if (!veto)
                break;
            if (trial == 2u)
                return false;
            if ((veto & OT_PATH_GUARD) && !(axes & OT_LATERAL)) {
                // A veto on the rejoin alone keeps allowed independent
                // axes and preserves a gate lock or an operator release.
                if (reasons & OT_PATH_GUARD)
                    return false;
            } else {
                if (!axes)
                    return false;
                if (veto & OT_PATH_GUARD)
                    baseline.path_lock = OT_CORRIDOR_LOCK;
                axes = 0u;
            }
            reasons |= veto;
            route = *target;
            next = baseline;
            result = {.flags = reasons};
        }
        if (result.rejoining)
            result.flags |= OT_REJOINING;
        next.axes = result.selected | result.rejoining;
    }
    next.frame = frame;
    result.ground_speed_mps = route.speed;
    result.height_m = route.altitude;
    result.climb_mps = route.climb;
    if (!valid_state(next) || !valid_inputs(x, route) ||
        (!((result.selected | result.rejoining) & OT_VERTICAL_AXIS) && !matches_profile(route)))
        return false;
    *state = next;
    *target = route;
    *report = result;
    return true;
}
