// SPDX-License-Identifier: GPL-3.0-or-later
// Shared bounded reference capture for vertical and fixed-wing guidance.
#include "wing_internal.h"
#include <limits>

namespace wing
{
namespace
{
// 按整帧梯形积分预留刹停余量，最后一帧无需跳变到目标。
// Let d = limit*dt. From candidate rate q, release d each frame and
// finish with the smaller remainder. Including the half-step into q,
// the required room is dt*n*(q - (n-1)*d/2), n = ceil(q/d).
// Invert the triangular numbers at q = n*d, then the linear segment.
double stoppable_rate(double room, double limit)
{
    if (room <= 0.)
        return 0.;
    const double step = limit * dt;
    const double frames = fmax(1., ceil(sqrt(.25 + 2. * room / (step * dt)) - .5));
    return room / (frames * dt) + .5 * (frames - 1.) * step;
}

// A linear rate ramp can reverse within a frame. Checking only its two
// endpoints would miss an excursion at the zero crossing.
bool crosses_edge(double value, double rate, double next, double lower, double upper)
{
    if (rate * next >= 0.)
        return false;
    const double extremum = value + .5 * dt * rate * rate / (rate - next);
    return extremum < lower || extremum > upper;
}

bool can_join(double value, double rate, double target, double target_rate, double error,
              double peak, double limit, double lower, double upper)
{
    const double step = limit * dt;
    const double change = fabs(target_rate - rate);
    const double eps = 16. * std::numeric_limits<double>::epsilon() * fmax(1., fabs(target));
    const double stop = target + .5 * target_rate * fabs(target_rate) / limit;
    if (!ok(target, lower, upper) || !bounded(target_rate, peak) || change > step ||
        !ok(stop, lower - eps, upper + eps))
        return false;
    if (fabs(error) <= eps)
        return !crosses_edge(value, rate, target_rate, lower, upper);

    // Stationary targets finish on an exact trapezoid. A moving route
    // can have curvature within the frame. The largest attainable area
    // above/below the trapezoid uses two opposite saturated ramps.
    // Subtract the tip clipped by the allowed peak rate. Stay with the
    // ordinary bounded step if such a pulse might touch a physical edge.
    if (target_rate == 0. || !bounded(rate, peak))
        return false;
    const double reach = dt * (fabs(rate) + step);
    if (fabs(rate) < step && fmin(value - lower, upper - value) < reach)
        return false;
    const double direction = copysign(1., error);
    const double tip = .5 * (direction * (rate + target_rate) + step);
    const double excess = fmax(0., tip - peak);
    const double area = .25 * (step - change) * (step + change) - excess * excess;
    return fabs(error) * limit <= area;
}
} // namespace

// The route supplies its position and rate at the end of this frame.
// Capture in its moving frame while respecting the absolute rate limits.
// Apply a single change from the last published rate, including handoff.
bool capture(double& value, double& rate, double target, double target_rate, double peak,
             double limit, double lower, double upper)
{
    const double midpoint = value + .5 * rate * dt;
    const double error = (target - value) - .5 * (rate + target_rate) * dt;
    if (can_join(value, rate, target, target_rate, error, peak, limit, lower, upper)) {
        value = target;
        rate = target_rate;
        return true;
    }
    const double closing = copysign(stoppable_rate(fabs(error), limit), error);
    const double rise = fmin(peak, stoppable_rate(upper - midpoint, limit));
    const double fall = fmin(peak, stoppable_rate(midpoint - lower, limit));
    const double demand = clamp(target_rate + closing, -fall, rise);
    const double next = clamp(demand, rate - limit * dt, rate + limit * dt);
    // A gentle reversal within a frame could exceed the speed extremum
    // budgeted by speed_change(). Release first, then coast. The same
    // treatment handles inherited states with only continuous stopping
    // room left at a hard edge. A full-rate reversal already respects
    // the continuous bound and can keep the ordinary trapezoid.
    const double step = limit * dt;
    const bool reversal = target_rate == 0. && ((rate > 0. && next < 0. && next > rate - step) ||
                                                (rate < 0. && next > 0. && next < rate + step));
    if (reversal || crosses_edge(value, rate, next, lower, upper) ||
        (next == 0. && !ok(midpoint, lower, upper))) {
        const double stop = value + .5 * rate * fabs(rate) / limit;
        const bool reachable = target_rate == 0. && ok(target, lower, upper) &&
                               ok(target, fmin(stop, midpoint), fmax(stop, midpoint));
        value = reachable ? target : stop;
        rate = 0.;
        return reachable;
    }
    value += .5 * (rate + next) * dt;
    rate = next;
    return false;
}
} // namespace wing
