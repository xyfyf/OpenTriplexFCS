// SPDX-License-Identifier: GPL-3.0-or-later
// Shared bounded reference capture for vertical and fixed-wing guidance.
#include "wing_internal.h"

namespace wing
{
// Reserve half a trapezoidal step plus the stopping distance after it.
// Solve 0.5 * dt * v + v^2 / (2 * limit) <= room for v >= 0.
double stoppable_rate(double room, double limit)
{
    const double half = .5 * limit * dt;
    return sqrt(half * half + 2. * limit * fmax(0., room)) - half;
}

// The route supplies its position and rate at the end of this frame.
// Capture in its moving frame while respecting the absolute rate limits.
// Apply a single change from the last published rate, including handoff.
bool capture(double& value, double& rate, double target, double target_rate, double peak,
             double limit, double lower, double upper)
{
    const double midpoint = value + .5 * rate * dt;
    const double error = target - midpoint - .5 * target_rate * dt;
    if (fabs(error) <= limit * dt * dt && fabs(target_rate - rate) <= limit * dt) {
        value = target;
        rate = target_rate;
        return true;
    }
    const double closing = copysign(stoppable_rate(fabs(error), limit), error);
    const double rise = fmin(peak, stoppable_rate(upper - midpoint, limit));
    const double fall = fmin(peak, stoppable_rate(midpoint - lower, limit));
    const double demand = clamp(target_rate + closing, -fall, rise);
    const double next = rate + clamp(demand - rate, -limit * dt, limit * dt);
    value += .5 * (rate + next) * dt;
    rate = next;
    return false;
}
} // namespace wing
