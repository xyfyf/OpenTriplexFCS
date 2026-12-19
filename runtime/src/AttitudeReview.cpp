// SPDX-License-Identifier: GPL-3.0-or-later
#if defined(OT_RATE_PID) && OT_RATE_PID
#include "AttitudeReview.hpp"
#include "FlightController.hpp"
#include "tilt_internal.h"
#include "wing_internal.h"
#include <cmath>

namespace opentriplex
{
namespace
{
// In addition to re-evaluating the capture, independently check its
// published rate and integral. A recovery may interrupt acceleration
// continuity, but never the angle travel limit or the feed inhibit.
bool axis_step(const OtAttitudeProfile& from, const OtAttitudeProfile& to, double target,
               double feed, double peak, double acceleration, bool recovery) noexcept
{
    constexpr double epsilon = 1.e-12;
    const double travel = to.angle_rad - from.angle_rad;
    if (!wing::bounded(travel, peak * F11_DT + epsilon) || !wing::bounded(to.rate_rad_s, peak))
        return false;
    if (recovery)
        return feed == 0. && travel * (target - from.angle_rad) >= 0. &&
               std::abs(travel) <= std::abs(target - from.angle_rad) + epsilon;
    const double integral = .5 * F11_DT * (from.rate_rad_s + to.rate_rad_s);
    return feed == to.rate_rad_s && std::abs(integral - travel) <= epsilon &&
           std::abs(to.rate_rad_s - from.rate_rad_s) <= acceleration * F11_DT + epsilon;
}

bool verify(const F11Sense& sample, const OtAttitudeHistory& prior, const OtAttitudeLimits& limits,
            uint32_t frame, const F11Action& action, TrimTargets targets) noexcept
{
    const auto& y = action.attitude_profile;
    const auto& w = action.wing;
    if (!wing::valid_attitude_limits(limits))
        return false;
    if (w.mode == OT_FALLBACK || limits.roll_accel_rad_s2 == 0.)
        return same_attitude_report(y, {});
    double angles[3]{};
    euler11(sample.nav.q, angles);
    const AttitudeTarget input{.frame = frame,
                               .mode = w.mode,
                               .protection = w.flags,
                               .measured_protection = w.measured_protection,
                               .observed_roll_rad = angles[0],
                               .observed_pitch_rad = angles[1],
                               .roll_rad = targets.roll_rad,
                               .pitch_rad = targets.pitch_rad,
                               .roll_rate_rad_s = w.roll_rate_ff};
    OtAttitudeReport expected{};
    if (!attitude_command(limits, prior, input, expected) || !same_attitude_report(y, expected) ||
        y.issued.roll.angle_rad != action.roll_ref ||
        y.issued.pitch.angle_rad != action.pitch_ref ||
        (w.blend > 0. && y.pitch_target_rad > w.pitch_upper) ||
        (w.flow.history.active &&
         !wing::ok(y.pitch_target_rad, w.flow.pitch_floor_rad, w.flow.pitch_ceiling_rad)))
        return false;
    return axis_step(y.origin.roll, y.issued.roll, y.roll_target_rad, y.roll_feed_rad_s, .30,
                     limits.roll_accel_rad_s2, y.flags & OT_PROFILE_ROLL_RECOVERY) &&
           axis_step(y.origin.pitch, y.issued.pitch, y.pitch_target_rad, y.pitch_feed_rad_s, .32,
                     limits.pitch_accel_rad_s2, y.flags & OT_PROFILE_PITCH_RECOVERY);
}

F11Target target_from_track(const F11Sense& m, const FlightOutput& out) noexcept
{
    // This tangent is the one used by the low-speed attitude law too.
    const double course = out.wing.path_course_rad;
    const double error = out.wing.path_error_m;
    const double speed = out.target_ground_speed_mps;
    return {.speed = speed,
            .acceleration = out.target_acceleration_mps2,
            .altitude = out.target_height_m,
            .climb = out.target_climb_mps,
            .course = course,
            .course_rate = bound(speed * out.wing.turn_curvature_per_m, -.09, .09),
            .path_n = m.nav.p[0] + error * rm11_sin(course),
            .path_e = m.nav.p[1] - error * rm11_cos(course)};
}
} // namespace

bool matches_attitude(const F11Sense& sample, const F11Flight& flight,
                      const F11Action& action) noexcept
{
    const auto& profile = action.attitude_profile;
    const auto prior = (profile.flags & OT_PROFILE_RESET) ? OtAttitudeHistory{} : profile.origin;
    return verify(sample, prior, flight.attitude_limits, flight.request.frame, action,
                  {profile.roll_target_rad, profile.pitch_target_rad});
}

bool review_attitude(const F11Sense& sample, const F11Law& before, const OtAttitudeHistory& issued,
                     const OtAttitudeLimits& limits, const FlightOutput& out) noexcept
{
    if (!wing::valid_attitude_limits(limits) || out.mode >= OT_FALLBACK)
        return false;
    if (limits.roll_accel_rad_s2 == 0.)
        return same_attitude_history(issued, {}) && same_attitude_report(out.attitude_profile, {});
    const auto& m = out.wing;
    if (!m.within_limits() || !wing::ok(out.target_ground_speed_mps, 0., 80.) ||
        !wing::ok(out.target_height_m, 0., 80.) || !wing::bounded(out.target_climb_mps, 4.) ||
        !wing::bounded(out.target_climb_accel_mps2, .5) ||
        !wing::bounded(out.target_acceleration_mps2, 3.) || !wing::ok(out.energy_weight, 0., 1.) ||
        !wing::ok(out.bank_weight, 0., out.energy_weight))
        return false;

    // 复原获选通道的升力、侧力和俯仰配平目标。即使两个不同目标
    // 在限速下恰好走出同一步，也不能相互替代。
    // Recover the target even when two different errors saturate to
    // exactly the same first step. The original integral bank is read only.
    F11Action action{};
    action.roll_ref = out.roll_rad;
    action.pitch_ref = out.pitch_rad;
    action.attitude_profile = out.attitude_profile;
    auto& w = action.wing;
    w.mode = out.mode;
    w.flags = out.protection_flags;
    w.measured_protection = m.measured_protection;
    w.blend = out.energy_weight;
    w.lateral_blend = out.bank_weight;
    w.roll_rate_ff = m.roll_feedforward_rad_s;
    w.track.lateral = m.lateral_mps2;
    w.lateral_limit = m.lateral_limit_mps2;
    w.flow = m.flow;
    w.corridor = m.corridor;
    w.energy_guard = m.energy_guard;
    w.climb_power = m.climb_power;
    w.thrust_accel = m.thrust_accel_mps2;
    w.vertical_accel = m.vertical_accel_mps2;
    w.load.vertical_mps2 = F11_G + std::fmax(0., w.vertical_accel);
    w.pitch_upper = m.pitch_upper_rad;
    const auto goals = attitude_targets(sample, before, target_from_track(sample, out),
                                        out.target_climb_accel_mps2, action);
    return verify(sample, issued, limits, out.frame, action, goals);
}
} // namespace opentriplex
#endif
