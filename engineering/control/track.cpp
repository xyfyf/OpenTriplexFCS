// SPDX-License-Identifier: GPL-3.0-or-later
// Geometric course guidance. Course, ground velocity and body heading
// remain separate even in a constant-radius turn with crosswind.
#include "wing_internal.h"

namespace wing
{
namespace
{
bool geometry(const OtPath& p, const OtTrackSample& s, OtTrack& r)
{
    if (p.kind > OT_ORBIT || !bounded(p.north, 50000.) || !bounded(p.east, 50000.) ||
        !bounded(p.course, pi) || !bounded(p.radius, 50000.) || !bounded(p.curvature, .02))
        return false;
    const double n = s.north - p.north, e = s.east - p.east;
    if (p.kind == OT_ORBIT) {
        if (fabs(p.radius) < 50. || p.curvature != 0.)
            return false;
        const double d = hypot(n, e);
        if (d < 1.)
            return false; // No tangent at the center.
        const double hand = p.radius > 0. ? 1. : -1.;
        r.course = wrap(atan2(e, n) + hand * half_pi);
        r.error = hand * (fabs(p.radius) - d);
        r.curvature = 1. / p.radius;
    } else {
        if (p.radius != 0. || (p.kind == OT_LINE && p.curvature != 0.))
            return false;
        r.course = p.course;
        r.error = e * cos(r.course) - n * sin(r.course);
        r.curvature = p.curvature;
    }
    r.along = s.vn * cos(r.course) + s.ve * sin(r.course);
    r.across = s.ve * cos(r.course) - s.vn * sin(r.course);
    return true;
}
} // namespace

// 恒定风场下由空速矢量求航向角速度。正侧风沿地速右侧吹，增加地速
// 会减小向左的偏流修正，因而纵向加速项的符号为正。
// In the measured track frame Va = (Vg - W_along, -W_right).
// d(heading)/dt = cross(Va, acceleration) / |Va|^2 for steady wind.
// Both accelerations are in the ground frame. Use the final bank budget
// before saturating this sum, including after a corridor intervention.
double coordinated_yaw_rate(const OtTrackSample& s, double lateral, double longitudinal)
{
    const double speed = hypot(s.vn, s.ve);
    if (speed <= 1.)
        return 0.; // No usable ground-track direction in hover.
    const double north = s.vn / speed, east = s.ve / speed;
    const double forward = speed - (north * s.wind_n + east * s.wind_e);
    const double crosswind = north * s.wind_e - east * s.wind_n;
    if (forward <= 0.)
        return 0.; // The air vector is at or beyond the forward half-plane.
    const double air_squared = forward * forward + crosswind * crosswind;
    const double rate = (forward * lateral + crosswind * longitudinal) / fmax(225., air_squared);
    const double confidence = ramp(speed, 1., 5.) * ramp(forward, 0., 5.);
    return clamp(confidence * rate, -.09, .09);
}
bool guided_track(const OtPath& path, const OtTrackSample& s, const OtTurnPreview& turn,
                  OtTrack& out)
{
    if (!bounded(s.north, 50000.) || !bounded(s.east, 50000.) || !bounded(s.vn, 120.) ||
        !bounded(s.ve, 120.) || !bounded(s.wind_n, 30.) || !bounded(s.wind_e, 30.) ||
        !ok(s.ground_speed, 0., 80.) || !ok(s.lateral_budget, .1, 5.))
        return false;
    OtTrack r{};
    if (!geometry(path, s, r))
        return false;
    r.turn_curvature = turn.half_width_m > 0. ? turn.curvature_per_m : r.curvature;
    r.turn_gradient = turn.gradient_per_m2;

    // Bound the intercept at large deviations and avoid integrating
    // heading error on reverse or nearly stationary ground tracks.
    const double vg = hypot(s.vn, s.ve);
    r.lookahead = clamp(vg * 2.2, 35., 180.);
    r.intercept = clamp(-atan2(r.error, r.lookahead), -.60, .60);
    r.bearing = wrap(r.course + r.intercept);
    const double track_error = atan2(r.across, fmax(1., r.along));
    const double eta = clamp(r.intercept - track_error, -half_pi, half_pi);
    const double correction = 2.4 * vg * vg / r.lookahead * sin(eta);
    r.capture_weight = 1. - ramp(fabs(r.error) / r.lookahead, .35, 1.);
    const double curvature =
        r.capture_weight * r.turn_curvature * fmax(0., r.along) * fmax(0., r.along);
    const double lateral = curvature + correction;
    r.lateral = clamp(lateral, -s.lateral_budget, s.lateral_budget);
    if (r.lateral != lateral)
        r.flags |= OT_BANK_LIMIT;
    if (r.along < 0. || fabs(r.error) > r.lookahead)
        r.flags |= OT_OUTSIDE_PATH;
    r.bank = atan2(r.lateral, g);

    // The commanded ground vector minus wind is the air vector. Do not
    // turn 180 degrees to chase an infeasible ground-speed command.
    const double wa = s.wind_n * cos(r.bearing) + s.wind_e * sin(r.bearing);
    const double wc = s.wind_e * cos(r.bearing) - s.wind_n * sin(r.bearing);
    const double va = s.ground_speed - wa;
    r.speed_air = hypot(va, wc);
    const double crab = atan2(-wc, fmax(1., va));
    r.crab = clamp(crab, -max_crab, max_crab);
    if (va < 5. || r.crab != crab)
        r.flags |= OT_WIND_LIMIT;
    r.yaw = wrap(r.bearing + r.crab);
    r.yaw_rate = coordinated_yaw_rate(s, r.lateral);
    out = r;
    return true;
}
} // namespace wing

extern "C" bool ot_track(const OtPath *path, const OtTrackSample *sample, OtTrack *out)
{
    return path && sample && out && wing::guided_track(*path, *sample, {}, *out);
}
