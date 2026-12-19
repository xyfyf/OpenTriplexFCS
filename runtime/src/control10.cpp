/* Original offline control experiment for a synthetic 2400 kg plant. */
#include "control10.h"
#include <math.h>

#define C10_TAG UINT32_C(0x5436430A)
static const double dt = .005;
static const double gravity = 9.80665;
static const double mass = 2400.0;
static const double pi = 3.14159265358979323846;
static const double cos_limit = .90630778703664996; /* cos(25 deg) */
static const double lower[4] = {20000., -10000., -10000., -720.};
static const double upper[4] = {30000.,  10000.,  10000.,  720.};
static const double slew[4] = {100., 650., 650., 40.}; /* per 5 ms */

static double limit(double x, double lo, double hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

static bool within(double x, double bound)
{
    return isfinite(x) && fabs(x) <= bound;
}

/* The caller bounds both arguments before calling. Resolve the exact
 * half-turn tie in the positive direction, independent of quaternion sign. */
static double wrap(double a)
{
    double z = fmod(a, 2. * pi);
    if (z <= -pi) return z + 2. * pi;
    if (z > pi) return z - 2. * pi;
    return z;
}

/* Clip a 2-D vector without rotating it. */
static bool disk(double a[2], double radius)
{
    double n = hypot(a[0], a[1]);
    if (n <= radius) return false;
    a[0] *= radius / n;
    a[1] *= radius / n;
    return true;
}

void c10_reset(C10State *s)
{
    if (s) *s = C10State{.previous = {mass * gravity, 0., 0., 0.}, .tag = C10_TAG};
}

static bool valid_state(const C10State *s)
{
    if (s->tag != C10_TAG || s->started > 1u || !within(s->heading, pi))
        return false;
    if (!within(s->integral[0], .28) || !within(s->integral[1], .28) ||
        !within(s->integral[2], .40)) return false;
    for (unsigned i = 0; i < 4u; ++i) {
        double x = s->previous[i];
        if (!isfinite(x) || x < lower[i] || x > upper[i]) return false;
    }
    return true;
}

static bool read_estimate(const C10Estimate *e, const C10Target *t,
                          double q[4], double *cos_tilt)
{
    if (!within(t->yaw, 2. * pi)) return false;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!within(t->p[i], 5.) || !within(e->p[i], i == 2u ? 8. : 12.) ||
            !within(e->v[i], i == 2u ? 4. : 5.) || !within(e->omega[i], 2.))
            return false;
    }
    if (hypot(e->p[0], e->p[1]) > 12. || hypot(e->v[0], e->v[1]) > 5.)
        return false;
    double n2 = 0.;
    for (unsigned i = 0; i < 4u; ++i) {
        if (!within(e->q[i], 1.01)) return false;
        n2 += e->q[i] * e->q[i];
    }
    if (n2 < .99 * .99 || n2 > 1.01 * 1.01) return false;
    double n = sqrt(n2);
    for (unsigned i = 0; i < 4u; ++i) q[i] = e->q[i] / n;
    *cos_tilt = 1. - 2. * (q[1]*q[1] + q[2]*q[2]);
    return *cos_tilt >= cos_limit;
}

/* NED target acceleration. Integrate only in the local tracking region.
 * Limit XY jointly. Reduce permitted tilt as measured tilt approaches 25 deg. */
static void translation(C10State *c, const C10Estimate *e, const C10Target *t,
                        double cos_tilt, bool freeze, double a[3])
{
    double err[3], v[3];
    for (unsigned i = 0; i < 3u; ++i) {
        err[i] = t->p[i] - e->p[i];
        v[i] = (i == 2u ? .78 : .55) * err[i];
    }
    bool xy_limited = disk(v, 1.6);
    v[2] = limit(v[2], -.9, .9);
    for (unsigned i = 0; i < 3u; ++i)
        a[i] = (i == 2u ? 2. : 1.45) * (v[i] - e->v[i]) + c->integral[i];
    double down = a[2];
    a[2] = limit(down, -1.35, 1.35);
    double scale = limit((cos_tilt - cos_limit) / (.9781476007338057 - cos_limit), 0., 1.);
    double cap = (gravity - a[2]) * .10510423526567647 * scale; /* tan(6 deg) */
    if (disk(a, cap)) xy_limited = true;
    if (freeze) return;
    if (!xy_limited && scale == 1. && hypot(err[0], err[1]) <= .7) {
        for (unsigned i = 0; i < 2u; ++i)
            c->integral[i] = limit(c->integral[i] + dt * .075 * err[i], -.28, .28);
    }
    if (down == a[2] && fabs(err[2]) <= .7)
        c->integral[2] = limit(c->integral[2] + dt * .20 * err[2], -.40, .40);
}

/* Align -body Z with [a_N, a_E, a_D - g]. Heading is an absolute
 * target. The reference can lead measured yaw by at most 0.5 rad. */
static void attitude(C10State *c, const C10Target *t, const double q[4],
                     const double a[3], double rate[3])
{
    double yaw = atan2(2.*(q[0]*q[3]+q[1]*q[2]), 1.-2.*(q[2]*q[2]+q[3]*q[3]));
    if (!c->started) c->heading = yaw;
    double step = limit(wrap(t->yaw - c->heading), -.22*dt, .22*dt);
    double lead = limit(wrap(c->heading + step - yaw), -.5, .5);
    c->heading = wrap(yaw + lead);
    double sn = sin(c->heading), cs = cos(c->heading);
    double fwd = cs*a[0] + sn*a[1], side = cs*a[1] - sn*a[0];
    double up = gravity - a[2];
    double roll = atan2(side, hypot(up, fwd)), pitch = atan2(-fwd, up);
    double cr = cos(.5*roll), sr = sin(.5*roll);
    double cp = cos(.5*pitch), sp = sin(.5*pitch);
    double cy = cos(.5*c->heading), sy = sin(.5*c->heading);
    double w = cr*cp*cy + sr*sp*sy, x = sr*cp*cy - cr*sp*sy;
    double y = cr*sp*cy + sr*cp*sy, z = cr*cp*sy - sr*sp*cy;
    /* Shortest-arc body error = conjugate(q) times desired quaternion. */
    double sign = q[0]*w + q[1]*x + q[2]*y + q[3]*z < 0. ? -2. : 2.;
    rate[0] = 2.7 * sign * (q[0]*x - q[1]*w - q[2]*z + q[3]*y);
    rate[1] = 2.7 * sign * (q[0]*y + q[1]*z - q[2]*w - q[3]*x);
    rate[2] = .60 * sign * (q[0]*z - q[1]*y + q[2]*x - q[3]*w);
    (void)disk(rate, .60);
    rate[2] = limit(rate[2], -.24, .24);
}

bool c10_step(C10State *s, const C10Estimate *e, const C10Target *t,
              bool saturated, double demand[4])
{
    double q[4], cos_tilt, a[3], rate[3];
    if (!s || !e || !t || !demand || !valid_state(s) ||
        !read_estimate(e, t, q, &cos_tilt)) return false;
    C10State next = *s;
    translation(&next, e, t, cos_tilt, saturated, a);
    attitude(&next, t, q, a, rate);
    /* M = J * angular acceleration + omega cross (J * omega). */
    double p = e->omega[0], b = e->omega[1], r = e->omega[2];
#if defined(OT_RATE_PID) && OT_RATE_PID
    const double kp[3]={8.,8.,1.8}, inertia[3]={4800.,6200.,8700.};
    double alpha[3];
    if(!ot_rate_step(&next.rate,OT_HOVER_RATE,rate,e->omega,kp,alpha))return false;
    const double raw[4] = {
        mass * (gravity - a[2]) / cos_tilt,
        inertia[0]*alpha[0]+(inertia[2]-inertia[1])*b*r,
        inertia[1]*alpha[1]+(inertia[0]-inertia[2])*p*r,
        inertia[2]*alpha[2]+(inertia[1]-inertia[0])*p*b
    };
#else
    const double raw[4] = {
        mass * (gravity - a[2]) / cos_tilt,
        4800. * 8. * (rate[0] - p) + (8700. - 6200.) * b * r,
        6200. * 8. * (rate[1] - b) + (4800. - 8700.) * p * r,
        8700. * 1.8 * (rate[2] - r) + (6200. - 4800.) * p * b
    };
#endif
    bool limited = false;
    for (unsigned i = 0; i < 4u; ++i) {
        if (!isfinite(raw[i])) return false;
        double last = s->previous[i];
        double y = limit(raw[i], lower[i], upper[i]);
        next.previous[i] = limit(y, last - slew[i], last + slew[i]);
        if (next.previous[i] != raw[i]) limited = true;
    }
#if defined(OT_RATE_PID) && OT_RATE_PID
    double shortfall[3];
    for(unsigned i=0;i<3;++i)shortfall[i]=(raw[i+1]-next.previous[i+1])/inertia[i];
    if(!ot_rate_feedback(&next.rate,shortfall))return false;
#endif
    /* Hold translational integrators during output clipping. No implied touchdown,
     * reallocation or fallback command exists on any rejection path. */
    if (limited)
        for (unsigned i = 0; i < 3u; ++i) next.integral[i] = s->integral[i];
    next.started = 1u;
    if (!valid_state(&next)) return false;
    *s = next;
    for (unsigned i = 0; i < 4u; ++i) demand[i] = next.previous[i];
    return true;
}
