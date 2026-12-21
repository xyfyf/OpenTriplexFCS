// SPDX-License-Identifier: GPL-3.0-or-later
// 速率环复核 / Verify control terms, inertia coupling and the accepted integral.
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "RateReview.hpp"
#include "BodyRateControl.hpp"
#include "FlightController.hpp"
#include "RateFeedback.hpp"
#include "tilt_internal.h"
#include "wing_internal.h"
#include <cmath>

namespace opentriplex
{
namespace
{
bool same_coefficients(const OtRateGains& a, const OtRateGains& b) noexcept
{
    return a.kp == b.kp && a.ki == b.ki && a.kd == b.kd && a.kff == b.kff &&
           a.cutoff_hz == b.cutoff_hz;
}

bool same_axis(const F11RateAxis& a, const F11RateAxis& b) noexcept
{
    return same_coefficients(a.gains, b.gains) && a.command_rad_s == b.command_rad_s &&
           a.target_rad_s == b.target_rad_s && a.measured_rad_s == b.measured_rad_s &&
           a.filtered_rad_s2 == b.filtered_rad_s2 &&
           a.proportional_rad_s2 == b.proportional_rad_s2 &&
           a.retained_rad_s2 == b.retained_rad_s2 && a.derivative_rad_s2 == b.derivative_rad_s2 &&
           a.feedforward_rad_s2 == b.feedforward_rad_s2 &&
           a.candidate_rad_s2 == b.candidate_rad_s2 &&
           a.acceleration_rad_s2 == b.acceleration_rad_s2 && a.gyroscopic_nm == b.gyroscopic_nm &&
           a.demand_nm == b.demand_nm;
}

bool same_report(const F11RateReport& a, const F11RateReport& b) noexcept
{
    if (a.active != b.active || a.frame != b.frame ||
        !same_rate_schedule_report(a.schedule, b.schedule))
        return false;
    for (unsigned i = 0; i < 3u; ++i)
        if (!same_axis(a.axis[i], b.axis[i]))
            return false;
    return true;
}

bool measured_terms(const F11Sense& sample, const F11Action& action, const OtRateTable& gains,
                    const OtAttitude& command) noexcept
{
    const auto& omega = sample.nav.omega;
    for (unsigned i = 0; i < 3u; ++i) {
        const auto& r = action.rates.axis[i];
        const auto& c = gains.axis[i];
        const double imax = i == 2u ? .04 : .18;
        const double peak = i == 2u ? .40 : .90;
        if (!same_coefficients(r.gains, c) || command.body_rate[i] != r.command_rad_s ||
            r.measured_rad_s != omega[i] || !wing::bounded(r.target_rad_s, peak) ||
            !wing::bounded(r.filtered_rad_s2, 800.) || !wing::bounded(r.retained_rad_s2, imax) ||
            !wing::bounded(r.candidate_rad_s2, imax))
            return false;
        // Independent scalar identity. P uses the slew-limited target,
        // D differentiates gyro measurements, and I changes on the next tick.
        const double p = c.kp * (r.target_rad_s - omega[i]);
        const double d = -c.kd * r.filtered_rad_s2;
        const double ff = c.kff * r.target_rad_s;
        const double accel = p + r.retained_rad_s2 + d + ff;
        const unsigned j = (i + 1u) % 3u, k = (i + 2u) % 3u;
        const double gyro = (inertia[k] - inertia[j]) * omega[j] * omega[k];
        if (r.proportional_rad_s2 != p || r.derivative_rad_s2 != d || r.feedforward_rad_s2 != ff ||
            r.acceleration_rad_s2 != accel || r.gyroscopic_nm != gyro ||
            r.demand_nm != inertia[i] * accel + gyro || r.demand_nm != action.demand[i + 1u])
            return false;
    }
    return true;
}

RateReference reference(const FlightOutput& out, bool repeated_readback) noexcept
{
    const auto& p = out.attitude_profile;
    return {.frame = out.frame,
            .flags = out.protection_flags,
            .hold_moments = out.moment_hold || out.envelope.hold(),
            .repeated_readback = repeated_readback,
            .roll_weight = out.bank_weight,
            .pitch_weight = out.energy_weight,
            .yaw_weight = out.heading_weight,
            .roll_rad = out.roll_rad,
            .pitch_rad = out.pitch_rad,
            .yaw_rad = out.yaw_rad,
            .roll_feed_rad_s = p.flags ? p.roll_feed_rad_s : out.wing.roll_feedforward_rad_s,
            .pitch_feed_rad_s = p.pitch_feed_rad_s,
            .yaw_feed_rad_s = out.wing.yaw_rate_rad_s};
}
} // namespace

bool matches_rates(const F11Sense& sample, const F11Flight& flight,
                   const F11Action& action) noexcept
{
    const auto& r = action.rates;
    if (action.wing.mode == OT_FALLBACK)
        return valid_rate_schedule(flight.rate_schedule) && same_report(r, {});
    if (r.active != 1u || r.frame != flight.request.frame)
        return false;
    const auto ref = rate_reference(flight.request, action);
    OtRateScheduleReport scheduled{};
    OtRateTable gains{};
    OtAttitude target{};
    return schedule_rates(flight.rate_schedule, r.schedule.origin,
                          rate_operating_point(sample, ref), scheduled) &&
           same_rate_schedule_report(scheduled, r.schedule) &&
           rate_setpoint(sample, ref, scheduled, gains, target) &&
           measured_terms(sample, action, gains, target);
}

bool review_rate_history(const F11Sense& sample, const OtRateSchedule& schedule,
                         const OtRateHistory& previous, uint32_t frame, bool hold,
                         bool repeated_readback,
                         const F11LaneFeedback& feedback) noexcept
{
    // The individual tilt angles, pressure and wing fraction come from
    // this lane. Only the previous issued weights are common.
    const auto& w = feedback.wind;
    if (w.valid != 1u)
        return false;
    const RateReference ref{.frame = frame,
                            .flags = w.flags,
                            .hold_moments = hold,
                            .repeated_readback = repeated_readback,
                            .roll_weight = w.lateral_blend,
                            .pitch_weight = w.blend,
                            .yaw_weight = w.heading_blend};
    OtRateScheduleReport expected{};
    return schedule_rates(schedule, previous, rate_operating_point(sample, ref), expected) &&
           expected.flags == feedback.rate_schedule_flags &&
           same_rate_history(expected.issued, feedback.rate_history);
}

bool review_rate_demand(const F11Sense& sample, const OtRateSchedule& schedule,
                        const OtRateHistory& previous, const OtRate& prior,
                        const FlightOutput& out, bool repeated_readback) noexcept
{
    if (out.selected_lane >= lane_count || out.mode >= OT_FALLBACK || !out.rates.active)
        return false;
    const auto& issued = out.feedback.lane[out.selected_lane];
    const auto& residual = out.residual_torque_nm;
    if (issued.residual[1] != residual.forward || issued.residual[2] != residual.right ||
        issued.residual[3] != residual.down)
        return false;
    const uint32_t elapsed = out.frame - prior.frame;
    if (prior.primed && (!elapsed || elapsed >= UINT32_C(0x80000000)))
        return false;

    // Rebuild the actual path from the prior state, including a skipped
    // derivative sample, the previous leak and the candidate integral.
    auto state = prior;
    ot_rate_frame(&state, out.frame);
    F11RateReport expected{};
    if (!body_rate_control(sample, reference(out, repeated_readback), schedule, previous, state,
                           expected) ||
        !same_report(expected, out.rates) ||
        expected.schedule.flags != issued.rate_schedule_flags ||
        !same_rate_history(issued.rate_history, expected.schedule.issued))
        return false;
    F11RateBudget allowed{};
    if (!close_rate_integral(state, issued.residual, issued.moments, allowed) ||
        !same_rate_budget(allowed, issued.rate_budget) || state.blocked != issued.blocked_rate_axes)
        return false;
    for (unsigned i = 0; i < 3u; ++i)
        if (state.integral[i] != issued.integral_rad_s2[i] ||
            expected.axis[i].demand_nm != issued.demand[i + 1u])
            return false;
    return true;
}
} // namespace opentriplex
#endif
