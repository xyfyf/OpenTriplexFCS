// SPDX-License-Identifier: GPL-3.0-or-later
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "BodyRateControl.hpp"
#include "tilt_internal.h"
#include "wing_internal.h"
#include <algorithm>

namespace opentriplex
{
RateReference rate_reference(const OtFlightRequest& request, const F11Action& action) noexcept
{
    const auto& profile = action.attitude_profile;
    const auto& w = action.wing;
    return {.frame = request.frame,
            .flags = w.flags,
            .hold_moments = action.moment_hold || request.envelope.hold,
            .repeated_readback = bool(request.repeated_feedback),
            .roll_weight = w.lateral_blend,
            .pitch_weight = w.blend,
            .yaw_weight = w.heading_blend,
            .roll_rad = action.roll_ref,
            .pitch_rad = action.pitch_ref,
            .yaw_rad = action.yaw_ref,
            .roll_feed_rad_s = profile.flags ? profile.roll_feed_rad_s : w.roll_rate_ff,
            .pitch_feed_rad_s = profile.pitch_feed_rad_s,
            .yaw_feed_rad_s = action.yaw_rate_rad_s};
}

RateOperatingPoint rate_operating_point(const F11Sense& m, const RateReference& ref) noexcept
{
    // Do not substitute the requested common tilt for six measurements.
    double minimum = F11_HALF_PI;
    for (const double tilt : m.feedback.tilt) {
        if (!wing::ok(tilt, 0., F11_HALF_PI))
            return {.frame = ref.frame}; // invalid density stops an active schedule
        minimum = std::min(minimum, tilt);
    }
    constexpr unsigned hold = OT_TILT_LAG | OT_LIFT_FORECAST | OT_ROTOR_SHORTFALL |
                              OT_ALLOCATION_LIMIT | OT_TRANSFER_PAUSED | OT_READBACK_HOLD |
                              OT_FLOW_LIMIT | OT_FLOW_CAUTION | OT_RETURN_LATCH |
                              OT_ENERGY_DEFICIT | OT_CORRIDOR_HELD | OT_HIGH_ALPHA |
                              OT_NO_AUTHORITY;
    return {.frame = ref.frame,
            .density_kg_m3 = m.density,
            .axial_mps = m.speed,
            .minimum_tilt_rad = minimum,
            .wing_support = m.wing_fraction,
            .roll_weight = ref.roll_weight,
            .pitch_weight = ref.pitch_weight,
            .yaw_weight = ref.yaw_weight,
            .hold = ref.hold_moments || (ref.flags & hold),
            .gap = bool(ref.flags & OT_FRAME_GAP),
            .repeated_readback = ref.repeated_readback};
}

bool rate_setpoint(const F11Sense& sample, const RateReference& ref,
                   const OtRateScheduleReport& schedule, OtRateTable& gains,
                   OtAttitude& attitude) noexcept
{
    // Keep the geometric heading loop independent of the inner-loop
    // tuning. Changing Kp must not also move the desired body-rate target.
    const double directional = smooth(sample.speed, 12., 32.);
    const double nominal[3] = {10., 10., 1.8 + 1.4 * directional};
    if (schedule.flags)
        gains = schedule.gains;
    else if (!ot_rate_default_gains(nominal, gains.axis))
        return false;
    OtAttitudeInput desired{.roll = ref.roll_rad,
                            .pitch = ref.pitch_rad,
                            .yaw = ref.yaw_rad,
                            .yaw_rate = ref.yaw_feed_rad_s,
                            .heading_gain = (1.08 + 2.72 * directional) / nominal[2],
                            .roll_rate = ref.roll_feed_rad_s,
                            .pitch_rate = ref.pitch_feed_rad_s};
    std::copy_n(sample.nav.q, 4, desired.q);
    return ot_attitude(&desired, &attitude);
}

bool body_rate_control(const F11Sense& sample, const RateReference& ref,
                       const OtRateSchedule& schedule, const OtRateHistory& last, OtRate& rate,
                       F11RateReport& report) noexcept
{
    if (rate.frame != ref.frame)
        return false;
    F11RateReport r{.active = 1u, .frame = ref.frame};
    if (!schedule_rates(schedule, last, rate_operating_point(sample, ref), r.schedule))
        return false;
    OtAttitude attitude{};
    OtRateTable gains{};
    if (!rate_setpoint(sample, ref, r.schedule, gains, attitude))
        return false;
    const auto& omega = sample.nav.omega;
    double acceleration[3]{};
    auto trial = rate;
    if (!ot_rate_step_tuned(&trial, OT_CONVERSION_RATE, attitude.body_rate, omega, gains.axis,
                            acceleration))
        return false;
    // I is stored as angular acceleration. A new Ki changes only future
    // accumulation. Torque demand uses the retained integral on this frame.
    for (unsigned i = 0; i < 3u; ++i) {
        const unsigned j = (i + 1u) % 3u, k = (i + 2u) % 3u;
        const double gyro = (inertia[k] - inertia[j]) * omega[j] * omega[k];
        r.axis[i] = {.gains = gains.axis[i],
                     .command_rad_s = attitude.body_rate[i],
                     .target_rad_s = trial.target[i],
                     .measured_rad_s = trial.omega[i],
                     .filtered_rad_s2 = trial.filtered_accel[i],
                     .proportional_rad_s2 = trial.p[i],
                     .retained_rad_s2 = trial.prior_i[i],
                     .derivative_rad_s2 = trial.d[i],
                     .feedforward_rad_s2 = trial.ff[i],
                     .candidate_rad_s2 = trial.free_i[i],
                     .acceleration_rad_s2 = acceleration[i],
                     .gyroscopic_nm = gyro,
                     .demand_nm = inertia[i] * acceleration[i] + gyro};
    }
    rate = trial;
    report = r;
    return true;
}
} // namespace opentriplex
#endif
