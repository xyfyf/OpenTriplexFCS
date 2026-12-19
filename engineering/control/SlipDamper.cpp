// SPDX-License-Identifier: GPL-3.0-or-later
// Research gains for the six-tilt model. No wind-triangle or bank-to-turn law here.
#include "SlipDamper.hpp"
#include "YawReference.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace wing
{
namespace
{
constexpr double beta_limit = .22; // same withdrawal boundary as wing heading guidance
constexpr double turn_limit = .09, correction_limit = .025;
constexpr double heading_limit = opentriplex::maximum_yaw_rate_rad_s;
constexpr double step = .10 * dt; // correction slew in one 5 ms frame
constexpr double error_limit = .4, trim_limit = .006, yaw_deadband_nm = 50.;
constexpr double beta_gain = .18, rate_gain = .12, integral_gain = .055;
constexpr double beta_filter = dt / (.12 + dt), rate_filter = dt / (.045 + dt);
constexpr unsigned reset_flags = OT_SLIP_DISABLED | OT_SLIP_LOW_AIR | OT_SLIP_GAP;
constexpr unsigned control_flags = OT_SLIP_HELD | OT_SLIP_LIMIT | OT_SLIP_SLEW;
constexpr unsigned all_flags =
    reset_flags | control_flags | OT_SLIP_ACTIVE | OT_SLIP_REPEAT | OT_SLIP_RESIDUAL;

bool valid_sample(const SlipInput& x) noexcept
{
    return bounded(x.beta_rad, half_pi) && bounded(x.bank_rad, .70) && bounded(x.pitch_rad, .70) &&
           bounded(x.body_q_rad_s, 2.) && bounded(x.body_r_rad_s, 2.) &&
           ok(x.airspeed_mps, 0., 100.) && ok(x.density_kg_m3, .7, 1.5) &&
           ok(x.heading_blend, 0., 1.) && bounded(x.turn_rate_rad_s, turn_limit) &&
           bounded(x.previous_yaw_residual_nm, 1.e6);
}

void observe(const SlipInput& x, bool gap, OtSlipReport& y) noexcept
{
    y.history = {.frame = x.frame, .started = 1u};
    y.base_rad_s = y.output_rad_s = x.turn_rate_rad_s;
    y.pressure_pa = .5 * x.density_kg_m3 * x.airspeed_mps * x.airspeed_mps;
    y.previous_yaw_residual_nm = x.previous_yaw_residual_nm;
    y.measured_r_rad_s = x.body_r_rad_s;
    // FRD 机体系 r 与航向角速度不同。带坡度俯仰时，即使航向不变，
    // 机体 z 轴陀螺也有读数。稳态下沉本身不是俯仰角速度。
    const double c = std::cos(x.bank_rad), s = std::sin(x.bank_rad);
    y.pitch_rate_rad_s = c * x.body_q_rad_s - s * x.body_r_rad_s;
    y.coordinated_r_rad_s = c * std::cos(x.pitch_rad) * x.turn_rate_rad_s - s * y.pitch_rate_rad_s;

    if (!x.enabled || x.heading_blend == 0. || std::abs(x.beta_rad) >= beta_limit)
        y.flags |= OT_SLIP_DISABLED;
    if (gap)
        y.flags |= OT_SLIP_GAP;
    if (x.repeated_feedback)
        y.flags |= OT_SLIP_REPEAT;
    if (std::abs(x.previous_yaw_residual_nm) > yaw_deadband_nm)
        y.flags |= OT_SLIP_RESIDUAL;
    const double air = std::min(ramp(x.airspeed_mps, 25., 40.), ramp(y.pressure_pa, 350., 950.));
    if (air == 0.)
        y.flags |= OT_SLIP_LOW_AIR;
    if (y.flags & reset_flags)
        return;

    // A short engagement ramp avoids acquiring full trim at first contact.
    // yaw_reference owns the full rotor/wing blend. Do not apply it twice.
    y.weight = std::min(air, ramp(x.heading_blend, 0., .20));
    if (y.weight == 0.) {
        y.flags |= OT_SLIP_DISABLED;
        return;
    }
    y.flags |= OT_SLIP_ACTIVE;
    y.history.active = 1u;
}

void filter(const OtSlipHistory& last, const SlipInput& x, OtSlipReport& y) noexcept
{
    // Allow the measured turn to build from zero to the planned rate.
    // Damping only the excess avoids adding a second turn feed-forward
    // when a new path requests a turn and the measured yaw rate is zero.
    const double pitch_only = -std::sin(x.bank_rad) * y.pitch_rate_rad_s;
    const double low = std::min(pitch_only, y.coordinated_r_rad_s);
    const double high = std::max(pitch_only, y.coordinated_r_rad_s);
    const double error = clamp(y.measured_r_rad_s, low, high) - y.measured_r_rad_s;
    const double sample = std::abs(error) < 1.e-12 ? 0. : clamp(error, -error_limit, error_limit);
    auto& h = y.history;
    h.beta_rad = last.active ? mix(last.beta_rad, x.beta_rad, beta_filter) : x.beta_rad;
    h.rate_error_rad_s = last.active ? mix(last.rate_error_rad_s, sample, rate_filter) : sample;
}

struct Bounds {
    double low, high; // current hard bounds
    double reachable_low, reachable_high;
};

Bounds bounds(double base, double authority, double previous) noexcept
{
    const double room = correction_limit * authority;
    const double low = std::max(-room, -heading_limit - base);
    const double high = std::min(room, heading_limit - base);
    // A newly tighter hard stop wins immediately. Slew starts from the
    // closest allowed correction and never earns credit for missing frames.
    const double start = clamp(previous, low, high);
    return {low, high, std::max(low, start - step), std::min(high, start + step)};
}

double integrate(const OtSlipHistory& last, const Bounds& b, double feedback,
                 OtSlipReport& y) noexcept
{
    if (!last.active)
        return 0.; // the first observation closes no measured interval
    const double cap = trim_limit * y.weight;
    const double aged = last.integral_rad_s * (1. - dt / 5.);
    const double prior = clamp(aged, -cap, cap);
    const double update = integral_gain * y.weight * y.history.beta_rad * dt;
    const double free = prior + update;
    double next = clamp(free, -cap, cap);
    if (y.flags & OT_SLIP_REPEAT)
        next = prior;

    // 正残差表示上次正偏航力矩不足。只阻止同向加深饱和，
    // 允许反向退积分，但一次更新不能越过零进入受阻方向。
    const double proposed = feedback + next;
    const bool allocation =
        (y.flags & OT_SLIP_RESIDUAL) && y.previous_yaw_residual_nm * update > 0.;
    const double allowed = clamp(proposed, b.reachable_low, b.reachable_high);
    const bool local = (proposed - allowed) * update > 0.;
    if (allocation || local) {
        if (prior * update >= 0.)
            next = prior;
        else if (next * update > 0.)
            next = 0.;
    }
    if (next != free || prior != aged)
        y.flags |= OT_SLIP_HELD;
    return next;
}

double proportional_feedback(const OtSlipReport& y) noexcept
{
    // Positive beta means velocity toward body right. Yaw right to align
    // the nose with that air vector. A rightward excess r opposes this.
    const auto& h = y.history;
    return y.weight * (beta_gain * h.beta_rad + rate_gain * h.rate_error_rad_s);
}

void correct(const OtSlipHistory& last, OtSlipReport& y) noexcept
{
    auto& h = y.history;
    const auto b = bounds(y.base_rad_s, y.weight, last.correction_rad_s);
    const double feedback = proportional_feedback(y);
    h.integral_rad_s = integrate(last, b, feedback, y);
    const double request = feedback + h.integral_rad_s;
    const double limited = clamp(request, b.low, b.high);
    if (limited != request || !ok(last.correction_rad_s, b.low, b.high))
        y.flags |= OT_SLIP_LIMIT;
    h.correction_rad_s = clamp(limited, b.reachable_low, b.reachable_high);
    if (h.correction_rad_s != limited)
        y.flags |= OT_SLIP_SLEW;
    y.output_rad_s = y.base_rad_s + h.correction_rad_s;
}
} // namespace

bool valid_slip_history(const OtSlipHistory& h) noexcept
{
    if (h.started > 1u || h.active > h.started || (!h.started && h.frame))
        return false;
    if (!h.active)
        return h.beta_rad == 0. && h.rate_error_rad_s == 0. && h.integral_rad_s == 0. &&
               h.correction_rad_s == 0.;
    return bounded(h.beta_rad, beta_limit) && bounded(h.rate_error_rad_s, error_limit) &&
           bounded(h.integral_rad_s, trim_limit) && bounded(h.correction_rad_s, correction_limit);
}

bool valid_slip_report(const OtSlipReport& y) noexcept
{
    const auto& h = y.history;
    const bool deficit = std::abs(y.previous_yaw_residual_nm) > yaw_deadband_nm;
    if (!valid_slip_history(h) || (y.flags & ~all_flags) ||
        bool(y.flags & OT_SLIP_ACTIVE) != bool(h.active) ||
        bool(y.flags & OT_SLIP_RESIDUAL) != deficit || !ok(y.pressure_pa, 0., 7500.) ||
        !ok(y.weight, 0., 1.) || !bounded(y.pitch_rate_rad_s, 3.) ||
        !bounded(y.coordinated_r_rad_s, 2.) || !bounded(y.measured_r_rad_s, 2.) ||
        !bounded(y.previous_yaw_residual_nm, 1.e6) || !bounded(y.base_rad_s, turn_limit) ||
        !bounded(y.output_rad_s, heading_limit) ||
        y.output_rad_s != y.base_rad_s + h.correction_rad_s)
        return false;
    if (!h.started)
        return y.flags == 0u && y.pressure_pa == 0. && y.weight == 0. && y.pitch_rate_rad_s == 0. &&
               y.coordinated_r_rad_s == 0. && y.measured_r_rad_s == 0. &&
               y.previous_yaw_residual_nm == 0. && y.base_rad_s == 0.;
    // At 25 m/s even the highest allowed density produces only 468.75 Pa.
    if ((y.pressure_pa <= 350. && !(y.flags & OT_SLIP_LOW_AIR)) ||
        (y.pressure_pa > 468.75 && (y.flags & OT_SLIP_LOW_AIR)))
        return false;
    if (!h.active)
        return (y.flags & reset_flags) && !(y.flags & control_flags) && y.weight == 0.;
    // The prior correction can cause an additional hard-stop indication,
    // but only slew can separate this frame's limited request and output.
    const auto b = bounds(y.base_rad_s, y.weight, 0.);
    const double request = proportional_feedback(y) + h.integral_rad_s;
    const double limited = clamp(request, b.low, b.high);
    return (limited == request || (y.flags & OT_SLIP_LIMIT)) &&
           bool(y.flags & OT_SLIP_SLEW) == (limited != h.correction_rad_s) &&
           !(y.flags & reset_flags) && y.weight > 0. &&
           y.weight <= ramp(y.pressure_pa, 350., 950.) &&
           bounded(h.integral_rad_s, trim_limit * y.weight) &&
           ok(h.correction_rad_s, b.low, b.high);
}

bool slip_damper(OtSlipHistory& history, const SlipInput& x, OtSlipReport& report) noexcept
{
    if (!valid_slip_history(history) || !valid_sample(x))
        return false;
    const uint32_t elapsed = x.frame - history.frame;
    if (history.started && (elapsed == 0u || elapsed >= UINT32_C(0x80000000)))
        return false;
    OtSlipReport y{};
    observe(x, x.frame_gap || (history.started && elapsed != 1u), y);
    if (y.history.active) {
        filter(history, x, y);
        correct(history, y);
    }
    if (!valid_slip_report(y))
        return false;
    history = y.history;
    report = y;
    return true;
}
} // namespace wing
