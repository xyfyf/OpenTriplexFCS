// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef OT_WING_INTERNAL_H
#define OT_WING_INTERNAL_H
#include "wing.h"
#include <math.h>

namespace wing
{
constexpr double dt = .005, g = 9.80665, pi = 3.14159265358979323846;
constexpr double half_pi = pi / 2., area = 14., cl_limit = 1.08;
inline double clamp(double x, double lo, double hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}
inline bool ok(double x, double lo, double hi)
{
    return x >= lo && x <= hi;
}
inline bool bounded(double x, double limit)
{
    return ok(x, -limit, limit);
}
inline double ramp(double x, double low, double high)
{
    const double a = clamp((x - low) / (high - low), 0., 1.);
    return a * a * (3. - 2. * a);
}
inline double mix(double a, double b, double w)
{
    return a + w * (b - a);
}
inline double wrap(double x)
{
    return atan2(sin(x), cos(x));
}
inline unsigned increment(unsigned n, unsigned limit)
{
    return n < limit ? n + 1u : limit;
}

void schedule(OtWing& s, const OtWingInput& x, OtWingCommand& y);
void energy(OtWing& s, const OtWingInput& x, OtWingCommand& y, bool fresh);
} // namespace wing
#endif
