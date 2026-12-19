// SPDX-License-Identifier: GPL-3.0-or-later
// Selected modes are a temporary overlay on a route. The route keeps
// sequencing from measured position while the director shapes references.
// The pilot still applies the same energy limits, allocation and vote.
#include "modes.h"
#include "wing_internal.h"

namespace wing
{
namespace
{
constexpr double max_climb = 2.0;        // m/s
constexpr double vertical_limit = 0.5;   // m/s^2
constexpr double horizontal_limit = 1.2; // m/s^2
constexpr double jerk_limit = 0.6;       // m/s^3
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

bool valid_state(const OtModeState& s)
{
    if (s.axes > 7u || s.path_lock > 1u)
        return false;
    if ((s.axes & OT_LATERAL) && !bounded(s.course_rad, pi))
        return false;
    if ((s.axes & OT_VERTICAL_AXIS) &&
        (!ok(s.height_m, 2., 80.) || !bounded(s.climb_mps, max_climb)))
        return false;
    if ((s.axes & OT_SPEED_AXIS) &&
        (!ok(s.speed_mps, 38., 77.) || !bounded(s.acceleration_mps2, horizontal_limit)))
        return false;
    return true;
}

bool valid_inputs(const OtModeInput& x, const OtSetpoint& route)
{
    const auto& t = x.ground;
    return x.established <= 1u && ok(x.distance_to_gate, -320000., 320000.) &&
           bounded(x.wind_down, 30.) && bounded(t.wind_n, 30.) && bounded(t.wind_e, 30.) &&
           bounded(t.north, 50000.) && bounded(t.east, 50000.) && bounded(t.vn, 100.) &&
           bounded(t.ve, 100.) && route.phase <= OT_HOLD && route.request.intent <= OT_INHIBIT &&
           bounded(route.cross_track, 150.) && ok(route.altitude, 2., 80.) &&
           bounded(route.climb, max_climb) && bounded(route.climb_accel, vertical_limit) &&
           ok(route.speed, 0., 80.) && bounded(route.acceleration, 3.);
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
        if (fabs(wrap(goal.course - direction)) > .34)
            return false;
    } else {
        if (tas) {
            const double square = speed * speed - vertical * vertical - across * across;
            if (square <= 0.)
                return false;
            goal.ground_speed = along + sqrt(square);
        }
        const double forward = goal.ground_speed - along;
        if (forward < 5. || fabs(atan2(across, forward)) > .34)
            return false;
    }
    return ok(goal.ground_speed, 40. - 1.e-9, 75. + 1.e-9);
}

// Advance a position and its derivative under a hard derivative-rate
// bound. The same calculation shapes height / climb and speed / acceleration.
// Reserve the stopping distance after this trapezoidal integration step.
void capture(double& value, double& rate, double target, double peak, double limit)
{
    const double error = target - value;
    const double direction = error < 0. ? -1. : 1.;
    const double half = .5 * limit * dt;
    const double room = fmax(0., fabs(error) - .5 * direction * rate * dt);
    const double allowable = sqrt(half * half + 2. * limit * room) - half;
    const double demand = direction * fmin(peak, allowable);
    const double next = rate + clamp(demand - rate, -limit * dt, limit * dt);
    value += .5 * (rate + next) * dt;
    rate = next;
    if (fabs(value - target) <= limit * dt * dt && fabs(rate) < 1.e-9) {
        value = target;
        rate = 0.;
    }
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
    capture(state.height_m, state.climb_mps, target, peak, vertical_limit);
    // Round-off at the physical edge must not turn a valid capture into
    // a path rejection. A reference moving toward the edge still needs
    // room for a subsequent brake request.
    state.height_m = clamp(state.height_m, 2., 80.);
    if (!engaged && fabs(state.height_m - route.altitude) < .015 &&
        fabs(state.climb_mps - route.climb) <= vertical_limit * dt)
        return;
    if (!engaged)
        result.rejoining |= OT_VERTICAL_AXIS;
    if (engaged && state.height_m == target && state.climb_mps == 0.)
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
    capture(state.speed_mps, state.acceleration_mps2, target, horizontal_limit, jerk_limit);
    if (!engaged && fabs(state.speed_mps - route.speed) < .001 &&
        fabs(state.acceleration_mps2 - route.acceleration) <= jerk_limit * dt)
        return;
    if (!engaged)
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
    if (!(state.axes & OT_LATERAL)) {
        state.course_rad = nominal.bearing;
        if (!engaged)
            return;
    }
    const double target = engaged ? goal.course : nominal.bearing;
    const double speed = fmax(route.speed, hypot(sample.vn, sample.ve));
    const double step = lateral_budget * dt / speed;
    const double error = wrap(target - state.course_rad);
    if (!engaged && fabs(error) <= step)
        return;
    if (!engaged)
        result.rejoining |= OT_LATERAL;
    if (fabs(error) > step)
        result.flags |= OT_COURSE_LIMITED;
    state.course_rad = wrap(state.course_rad + clamp(error, -step, step));
    // Use a moving tangent through this lane's measured position. Cross
    // track for the underlying route remains available for corridor checks.
    route.request.path = {OT_TANGENT, sample.north, sample.east, state.course_rad, 0., 0.};
    result.course_rad = state.course_rad;
}

unsigned admission(OtModeState& state, const OtModeInput& x, const OtSetpoint& route,
                   const OtTrack& nominal, OtModeReport& result)
{
    const OtSelection& s = x.selection;
    const unsigned axes = requested(s);
    if (!(axes & OT_LATERAL))
        state.path_lock = 0;
    if (!axes)
        return 0;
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
    if (x.distance_to_gate <= speed * fmax(16., recovery)) {
        result.flags |= OT_GATE_APPROACH;
        return 0;
    }
    if (s.vertical == OT_VERTICAL_SPEED &&
        (s.height_m - state.height_m) * s.vertical_mps < -1.e-5) {
        result.flags |= OT_SELECTION_INVALID;
        return 0;
    }
    // Stop turning away before using the full route corridor. Latch until
    // the operator releases the lateral selection to prevent chatter.
    const double drift = nominal.across;
    const double projected =
        route.cross_track + drift * 1.5 + drift * fabs(drift) / (2. * lateral_budget);
    if ((axes & OT_LATERAL) && (fabs(projected) >= 40. || fabs(route.cross_track) >= 50.))
        state.path_lock = 1;
    if (state.path_lock) {
        result.flags |= OT_PATH_GUARD;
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
    if (!state || !input || !target || !report || !valid_state(*state) ||
        !valid_inputs(*input, *target))
        return false;
    OtModeState next = *state;
    OtSetpoint route = *target;
    OtModeReport result{};
    const auto& x = *input;
    const auto frame = route.request.frame;
    if (next.axes && (frame - next.frame == 0 || frame - next.frame >= UINT32_C(0x80000000)))
        return false;
    OtTrack nominal{};
    if (!ot_track(&route.request.path, &x.ground, &nominal))
        return false;
    result.course_rad = nominal.bearing;
    if (route.phase != OT_ENROUTE || route.request.path.kind != OT_LINE) {
        if (requested(x.selection))
            result.flags |= OT_SELECTION_INHIBITED;
        if (next.axes)
            result.flags |= OT_SELECTION_INTERRUPTED;
        next = {};
    } else {
        if (!ok(route.speed, 40., 75.) || route.request.intent != OT_CRUISE)
            return false;
        if (!(next.axes & OT_VERTICAL_AXIS))
            next.height_m = route.altitude;
        if (!(next.axes & OT_SPEED_AXIS))
            next.speed_mps = route.speed;
        unsigned axes = admission(next, x, route, nominal, result);
        // Compute the vertical reference before the wind triangle. If the
        // combination fails, roll back this tentative axis as well.
        const auto before_height = next;
        height_reference(next, axes, x.selection, route, result);
        WindSolution wind{};
        if ((axes & (OT_LATERAL | OT_SPEED_AXIS)) &&
            !resolve_wind(x.selection, x, route, nominal.bearing, wind)) {
            route = *target;
            next = before_height;
            result.rejoining = 0;
            result.flags &= ~static_cast<unsigned>(OT_HEIGHT_CAPTURED);
            result.flags |= OT_WIND_UNREACHABLE;
            axes = 0;
            height_reference(next, axes, x.selection, route, result);
        }
        result.selected = axes;
        speed_reference(next, axes, wind, route, result);
        course_reference(next, axes, nominal, x.ground, wind, route, result);
        if (result.rejoining)
            result.flags |= OT_REJOINING;
        next.axes = result.selected | result.rejoining;
    }
    next.frame = frame;
    result.ground_speed_mps = route.speed;
    result.height_m = route.altitude;
    result.climb_mps = route.climb;
    if (!valid_state(next) || !valid_inputs(x, route))
        return false;
    *state = next;
    *target = route;
    *report = result;
    return true;
}
