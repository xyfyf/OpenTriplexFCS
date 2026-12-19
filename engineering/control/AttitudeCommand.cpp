// SPDX-License-Identifier: GPL-3.0-or-later
// 姿态指令 / Schedule both axes before evaluating the quaternion error.
#include "AttitudeCommand.hpp"
#include "AttitudeProfile.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double angle_limit = .24;
constexpr double roll_peak = .30, pitch_peak = .32;
constexpr unsigned common_recovery =
    OT_FLOW_LIMIT | OT_FLOW_CAUTION | OT_LIFT_FORECAST | OT_ROTOR_SHORTFALL | OT_FRAME_GAP;
constexpr unsigned bank_recovery = common_recovery | OT_CORRIDOR_HELD | OT_BANK_LIMIT;
constexpr unsigned pitch_recovery = common_recovery | OT_CLIMB_LIMIT | OT_ENERGY_DEFICIT;

bool same_axis(const OtAttitudeProfile& a, const OtAttitudeProfile& b) noexcept
{
    return a.angle_rad == b.angle_rad && a.rate_rad_s == b.rate_rad_s;
}

bool step(OtAttitudeProfile& axis, double target, double slope, double peak, double accel,
          bool recovery) noexcept
{
    const AttitudeProfileRequest input{.target_rad = target,
                                       .target_rate_rad_s = slope,
                                       .lower_rad = -angle_limit,
                                       .upper_rad = angle_limit,
                                       .positive_rate_rad_s = peak,
                                       .negative_rate_rad_s = peak,
                                       .acceleration_rad_s2 = accel,
                                       .protect = recovery};
    return step_attitude_profile(axis, input);
}

bool aligned_origin(const OtAttitudeHistory& last, const AttitudeTarget& x,
                    OtAttitudeReport& y) noexcept
{
    // Never re-align a healthy shared reference just because one local
    // lane was missing. A genuine release gap does require a new origin.
    const uint32_t elapsed = x.frame - last.frame;
    if (last.active && elapsed == 1u) {
        y.origin = last;
        return true;
    }
    if (last.active &&
        (!elapsed || elapsed >= UINT32_C(0x80000000) || !(x.protection & OT_FRAME_GAP)))
        return false;
    y.flags |= OT_PROFILE_RESET;
    y.origin.roll.angle_rad = std::clamp(x.observed_roll_rad, -angle_limit, angle_limit);
    y.origin.pitch.angle_rad = std::clamp(x.observed_pitch_rad, -angle_limit, angle_limit);
    return true;
}
} // namespace

bool valid_attitude_history(const OtAttitudeHistory& h) noexcept
{
    if (!h.active)
        return same_attitude_history(h, {});
    return h.active == 1u && wing::bounded(h.roll.angle_rad, angle_limit) &&
           wing::bounded(h.pitch.angle_rad, angle_limit) &&
           wing::bounded(h.roll.rate_rad_s, roll_peak) &&
           wing::bounded(h.pitch.rate_rad_s, pitch_peak);
}

bool same_attitude_history(const OtAttitudeHistory& a, const OtAttitudeHistory& b) noexcept
{
    return a.active == b.active && a.frame == b.frame && same_axis(a.roll, b.roll) &&
           same_axis(a.pitch, b.pitch);
}

bool same_attitude_report(const OtAttitudeReport& a, const OtAttitudeReport& b) noexcept
{
    return a.flags == b.flags && same_attitude_history(a.origin, b.origin) &&
           same_attitude_history(a.issued, b.issued) && a.roll_target_rad == b.roll_target_rad &&
           a.pitch_target_rad == b.pitch_target_rad &&
           a.roll_target_rate_rad_s == b.roll_target_rate_rad_s &&
           a.roll_feed_rad_s == b.roll_feed_rad_s && a.pitch_feed_rad_s == b.pitch_feed_rad_s;
}

bool attitude_command(const OtAttitudeLimits& limits, const OtAttitudeHistory& last,
                      const AttitudeTarget& x, OtAttitudeReport& result) noexcept
{
    if (!wing::valid_attitude_limits(limits) || !valid_attitude_history(last) ||
        x.mode > OT_FALLBACK)
        return false;
    if (x.mode == OT_FALLBACK || limits.roll_accel_rad_s2 == 0.) {
        if (last.active && x.mode != OT_FALLBACK)
            return false;
        result = {};
        return true;
    }
    if (!wing::bounded(x.observed_roll_rad, .44) || !wing::bounded(x.observed_pitch_rad, .44) ||
        !wing::bounded(x.roll_rad, angle_limit) || !wing::ok(x.pitch_rad, -.18, .21) ||
        !wing::bounded(x.roll_rate_rad_s, .12) || (x.measured_protection & ~x.protection))
        return false;
    OtAttitudeReport y{.flags = OT_PROFILE_ACTIVE};
    if (!aligned_origin(last, x, y))
        return false;
    const bool recover_roll = (x.protection & bank_recovery) || x.measured_protection;
    const bool recover_pitch = (x.protection & pitch_recovery) || x.measured_protection;
    if (recover_roll)
        y.flags |= OT_PROFILE_ROLL_RECOVERY;
    if (recover_pitch)
        y.flags |= OT_PROFILE_PITCH_RECOVERY;
    y.roll_target_rad = x.roll_rad;
    y.pitch_target_rad = x.pitch_rad;
    y.roll_target_rate_rad_s = recover_roll ? 0. : x.roll_rate_rad_s;
    y.issued = {1u, x.frame, y.origin.roll, y.origin.pitch};
    if (!step(y.issued.roll, x.roll_rad, y.roll_target_rate_rad_s, roll_peak,
              limits.roll_accel_rad_s2, recover_roll) ||
        !step(y.issued.pitch, x.pitch_rad, 0., pitch_peak, limits.pitch_accel_rad_s2,
              recover_pitch))
        return false;
    // 曲率导数已经进入滚转目标。不得在四元数环再次相加。
    // Recovery may cancel a trend abruptly. Do not send that discontinuity
    // as feed-forward to the body-rate controller.
    y.roll_feed_rad_s = recover_roll ? 0. : y.issued.roll.rate_rad_s;
    y.pitch_feed_rad_s = recover_pitch ? 0. : y.issued.pitch.rate_rad_s;
    result = y;
    return true;
}
} // namespace opentriplex
