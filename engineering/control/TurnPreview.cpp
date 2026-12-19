// SPDX-License-Identifier: GPL-3.0-or-later
// 转弯预瞄 / Smooth curvature feed-forward across tangent points.
// This is an analytic integral in along-route distance. No future vehicle
// state is sampled. The route cursor and path error stay geometric.
#include "wing_internal.h"

namespace wing
{
namespace
{
// One side spans 1.5 s at the plan speed, fixed for the entire route.
// Changing a selected speed must not move a tangent's blend window.
constexpr double preview_seconds = 1.5;
constexpr double max_curvature = planned_turn_limit / (40. * 40.);
constexpr double max_gradient = 2. * max_curvature / (40. * preview_seconds);

struct RaisedCosine {
    double width;

    // Integral from -width to offset of the unit-area kernel.
    double area(double offset) const
    {
        if (offset <= -width)
            return 0.;
        if (offset >= width)
            return 1.;
        const double u = offset / width;
        return .5 * (1. + u + sin(pi * u) / pi);
    }
    double weight(double offset) const
    {
        if (fabs(offset) >= width)
            return 0.;
        return .5 * (1. + cos(pi * offset / width)) / width;
    }
};

bool add_leg(const OtLeg& leg, double begin, double end, const RaisedCosine& window,
             OtTurnPreview& turn)
{
    if (!ok(leg.length, 2., 320000.) || !(begin <= end))
        return false;
    if (leg.path.kind == OT_LINE)
        return leg.path.radius == 0.;
    if (leg.path.kind != OT_ORBIT || !ok(fabs(leg.path.radius), 50., 50000.))
        return false;
    const double curvature = 1. / leg.path.radius;
    if (!bounded(curvature, max_curvature + 1.e-12))
        return false;
    // Both ends of a short arc can be inside the window. Integrating
    // the interval once avoids commanding a full turn at both ends.
    turn.curvature_per_m += curvature * (window.area(end) - window.area(begin));
    turn.gradient_per_m2 += curvature * (window.weight(begin) - window.weight(end));
    return true;
}

bool plausible(const OtTurnPreview& turn)
{
    return ok(turn.half_width_m, 40. * preview_seconds, 75. * preview_seconds) &&
           bounded(turn.curvature_per_m, max_curvature + 1.e-12) &&
           bounded(turn.gradient_per_m2, max_gradient + 1.e-12);
}
} // namespace

bool valid_preview(const OtFlightRequest& request)
{
    const auto& turn = request.turn;
    if (turn.half_width_m == 0.)
        return turn.curvature_per_m == 0. && turn.gradient_per_m2 == 0.;
    return plausible(turn) && request.path.kind != OT_TANGENT &&
           (request.intent == OT_OUTBOUND || request.intent == OT_CRUISE);
}

bool preview_turn(const OtPlan& plan, OtCursor& cursor, double progress, OtTurnPreview& turn)
{
    const RaisedCosine window{preview_seconds * plan.speed};
    const unsigned index = cursor.leg;
    const auto& active = plan.leg[index];
    const bool orbit = cursor.phase == OT_LOITER;
    const bool indefinite = plan.loiter_radius != 0.;
    turn = {.half_width_m = window.width};
    if (orbit) {
        if (!indefinite || index + 1u != plan.count || active.path.kind != OT_ORBIT ||
            active.path.radius != plan.loiter_radius)
            return false;
        // Across the first tangent measurement noise can put the sample
        // just before zero. A later lap must never repeat the roll-in.
        if (cursor.established_orbit ||
            (progress >= window.width && progress <= active.length - window.width)) {
            cursor.established_orbit = 1;
            turn.curvature_per_m = 1. / active.path.radius;
            return plausible(turn);
        }
        if (progress > active.length - window.width)
            progress -= active.length;
    }

    // Accumulate curvature on both sides of the current station. The
    // terminal orbit continues indefinitely. The route may contain several
    // short or opposite turns inside a window, bounded by OT_MAX_LEGS.
    double start = -progress;
    for (unsigned i = index; i < plan.count && start < window.width; ++i) {
        const auto& leg = plan.leg[i];
        const double end = start + leg.length;
        const bool terminal = indefinite && i + 1u == plan.count;
        if (!add_leg(leg, start, terminal ? window.width : end, window, turn))
            return false;
        start = end;
    }
    double end = -progress;
    for (unsigned i = index; i > 0u && end > -window.width; --i) {
        const auto& leg = plan.leg[i - 1u];
        const double begin = end - leg.length;
        if (!add_leg(leg, begin, end, window, turn))
            return false;
        end = begin;
    }
    return plausible(turn);
}
} // namespace wing
