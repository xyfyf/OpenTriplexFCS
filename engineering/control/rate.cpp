// SPDX-License-Identifier: GPL-3.0-or-later
// Synthetic rate loop, FRD axes. The gains below are SIL hypotheses.
#include "rate.h"
#include <algorithm>

namespace
{
constexpr double dt = .005;
double retention(unsigned mode, unsigned axis)
{
    const double seconds = mode == OT_CONVERSION_RATE ? 4. : axis == 2 ? 2. : 1.;
    return 1. - dt / seconds;
}
// Gain scheduling cannot increase the command, slew or trim limits.
struct AxisLimits {
    double imax, fade, rate, slew, deadband;
};
constexpr AxisLimits limits[3] = {
    {.18, .60, .90, 6., .0001}, {.18, .60, .90, 6., .0001}, {.04, .24, .40, 2., .00001}};
double clip(double x, double bound)
{
    return x < -bound ? -bound : x > bound ? bound : x;
}
bool within(double x, double bound)
{
    return x >= -bound && x <= bound;
}

bool valid(const OtRate& s)
{
    if (s.primed > 1 || s.blocked > 7 || s.reseed > 1 || s.mode > OT_CONVERSION_RATE)
        return false;
    for (unsigned i = 0; i < 3; ++i) {
        const auto& a = limits[i];
        if (!within(s.integral[i], a.imax) || !within(s.prior_i[i], a.imax) ||
            !within(s.free_i[i], a.imax) || !within(s.target[i], a.rate) ||
            !within(s.omega[i], 2.) || !within(s.filtered_accel[i], 800.) || !within(s.p[i], 60.) ||
            !within(s.d[i], 60.) || !within(s.ff[i], .05) || !within(s.shortfall[i], 500.))
            return false;
    }
    return true;
}
} // namespace

extern "C" bool ot_rate_gains_valid(const OtRateGains *axis)
{
    return axis && axis->kp > 0. && axis->kp <= 20. && axis->ki >= 0. && axis->ki <= 10. &&
           axis->kd >= 0. && axis->kd <= .075 && axis->kff >= 0. && axis->kff <= .05 &&
           axis->cutoff_hz >= 2. && axis->cutoff_hz <= 35.;
}

extern "C" bool ot_rate_default_gains(const double kp[3], OtRateGains gains[3])
{
    if (!kp || !gains)
        return false;
    const OtRateGains defaults[3] = {
        {kp[0], 3.2, .075, .045, 12.}, {kp[1], 3.2, .075, .045, 12.}, {kp[2], .32, .030, .008, 8.}};
    for (const auto& axis : defaults)
        if (!ot_rate_gains_valid(&axis))
            return false;
    std::copy_n(defaults, 3, gains);
    return true;
}

extern "C" void ot_rate_frame(OtRate *s, uint32_t frame)
{
    if (!s)
        return;
    // A repeated or stale stamp must not age the integral by 2^32 ticks.
    // The caller still owns admission of the actual measurement.
    const uint32_t elapsed = frame - s->frame;
    if (s->primed && (!elapsed || elapsed >= UINT32_C(0x80000000)))
        return;
    if (s->primed == 1 && frame != s->frame + 1u && valid(*s)) {
        s->reseed = 1;
        // No new error samples in the gap. Keep the target slew reference,
        // but age the integral. After >40 time constants discard the tail.
        for (unsigned i = 0; i < 3; ++i) {
            uint32_t skipped = frame - s->frame - 1u;
            double factor = skipped > 32000u ? 0. : 1., power = retention(s->mode, i);
            while (skipped && factor > 0.) {
                if (skipped & 1u)
                    factor *= power;
                skipped >>= 1;
                power *= power;
            }
            s->integral[i] *= factor;
        }
    }
    s->frame = frame;
}

extern "C" bool ot_rate_step(OtRate *s, unsigned mode, const double command[3],
                             const double omega[3], const double kp[3], double accel[3])
{
    OtRateGains gains[3];
    return ot_rate_default_gains(kp, gains) &&
           ot_rate_step_tuned(s, mode, command, omega, gains, accel);
}

extern "C" bool ot_rate_step_tuned(OtRate *s, unsigned mode, const double command[3],
                                   const double omega[3], const OtRateGains gains[3],
                                   double accel[3])
{
    if (!s || mode > OT_CONVERSION_RATE || !command || !omega || !gains || !accel || !valid(*s))
        return false;
    if (s->primed && s->mode != mode)
        return false;
    OtRate n = *s;
    n.mode = mode;
    double output[3];
    for (unsigned i = 0; i < 3; ++i) {
        const auto& g = gains[i];
        if (!within(command[i], 4.) || !within(omega[i], 2.) || !ot_rate_gains_valid(&g))
            return false;
        const auto& a = limits[i];
        const double bounded = clip(command[i], a.rate);
        // The hover plant has a 45 ms thrust lag. Suppress command and
        // gyro noise before applying the rate gain and differentiating.
        // Conversion retains its independently tested rate bandwidth.
        const bool smooth = mode == OT_HOVER_RATE && s->primed && !s->reseed;
        constexpr double gyro = 6.283185307179586 * 12. * dt, goal = 6.283185307179586 * 20. * dt;
        const double change =
            smooth ? goal / (1. + goal) * (bounded - s->target[i]) : bounded - s->target[i];
        n.target[i] = s->primed ? clip(s->target[i] + clip(change, a.slew * dt), a.rate) : bounded;
        const double sampled =
            smooth ? s->omega[i] + gyro / (1. + gyro) * (omega[i] - s->omega[i]) : omega[i];
        const double error = n.target[i] - sampled;
        // D acts only on the measured rate. A new setpoint cannot kick D.
        const double wt = 6.283185307179586 * g.cutoff_hz * dt;
        const double deriv = (sampled - s->omega[i]) / dt;
        n.filtered_accel[i] =
            s->primed && !s->reseed
                ? s->filtered_accel[i] + wt / (1. + wt) * (deriv - s->filtered_accel[i])
                : 0.;
        n.omega[i] = sampled;
        n.p[i] = g.kp * error;
        n.d[i] = -g.kd * n.filtered_accel[i];
        n.ff[i] = g.kff * n.target[i];
        // Three independent estimates drive one selected plant. Without
        // forgetting, small persistent sensor offsets can walk non-selected
        // lanes away from the voting set even with zero allocation deficit.
        // Leaky integration trades DC rejection for bounded memory.
        n.prior_i[i] = s->integral[i] * retention(mode, i);
        output[i] = n.p[i] + n.prior_i[i] + n.d[i] + n.ff[i];
        const double fraction = clip(error / a.fade, 1.);
        // In hover only 720 N m of yaw moment is requested. Above roughly
        // half a second of braking at 720/8700 rad/s^2, a decelerating
        // yaw transient is poor evidence for a persistent trim offset.
        const double brake = mode == OT_HOVER_RATE && i == 2 && omega[i] * error < 0.
                                 ? clip(omega[i] / .04, 1.)
                                 : 0.;
        // 积分已经是角加速度。切换 ki 只影响本次增量，保留原有记忆与衰减。
        n.free_i[i] = clip(n.prior_i[i] + g.ki * dt * error * (1. - brake * brake) *
                                              (1. - fraction * fraction),
                           a.imax);
        n.integral[i] = n.free_i[i];
        n.shortfall[i] = 0.;
    }
    n.primed = 1;
    n.reseed = 0;
    n.blocked = 0;
    if (!valid(n))
        return false;
    *s = n;
    for (unsigned i = 0; i < 3; ++i)
        accel[i] = output[i];
    return true;
}

extern "C" bool ot_rate_feedback(OtRate *s, const double shortfall[3])
{
    return ot_rate_feedback_limited(s, shortfall, 0u, 0u);
}

extern "C" bool ot_rate_feedback_limited(OtRate *s, const double shortfall[3],
                                         unsigned negative_mask, unsigned positive_mask)
{
    if (!s || !shortfall || !s->primed || s->reseed || !valid(*s) ||
        ((negative_mask | positive_mask) & ~7u))
        return false;
    OtRate n = *s;
    n.blocked = 0;
    for (unsigned i = 0; i < 3; ++i) {
        if (!within(shortfall[i], 500.))
            return false;
        n.shortfall[i] = shortfall[i];
        const double current = s->prior_i[i], candidate = s->free_i[i];
        const bool further =
            !within(shortfall[i], limits[i].deadband) && shortfall[i] * (candidate - current) > 0.;
        // Permit recovery towards zero even if the command remains clipped.
        // Never let an unwinding integrator cross zero into a blocked direction.
        n.integral[i] = candidate;
        if (further) {
            if (shortfall[i] * current >= 0.)
                n.integral[i] = current;
            else if (shortfall[i] * candidate > 0.)
                n.integral[i] = 0.;
        }
        // 余量限制只收紧积分范围，不改写本帧的实际力矩残差。
        // With both directions closed only the segment between the
        // retained trim and zero remains available, regardless of sign.
        const unsigned bit = 1u << i;
        if (negative_mask & bit)
            n.integral[i] = std::max(n.integral[i], std::min(current, 0.));
        if (positive_mask & bit)
            n.integral[i] = std::min(n.integral[i], std::max(current, 0.));
        if (n.integral[i] != candidate)
            n.blocked |= bit;
    }
    *s = n;
    return true;
}
