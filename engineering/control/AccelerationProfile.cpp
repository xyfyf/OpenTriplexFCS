// SPDX-License-Identifier: GPL-3.0-or-later
// 限加加速度前转 / Bounded acceleration toward a moving speed limit.
#include "DepartureInternal.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex::departure
{
bool valid_reference(const OtLaunchState& s, double speed) noexcept
{
    if (s.initialized > 1u || s.paused > 1u || s.clear_samples >= clear_dwell ||
        s.slow_samples > warning_limit || s.stalled_samples > stalled_limit ||
        s.stable_samples > release_dwell || s.finished || (!s.paused && s.clear_samples) ||
        !(s.progress_speed_mps >= 0. && s.progress_speed_mps <= 150.))
        return false;
    if (!s.initialized && (s.frame || s.total_frames || s.paused || s.slow_samples ||
                           s.stalled_samples || s.stable_samples || s.progress_speed_mps != 0. ||
                           s.speed_mps != 0. || s.acceleration_mps2 != 0.))
        return false;

    const double a = s.acceleration_mps2;
    return s.speed_mps >= 0. && s.speed_mps <= speed && a >= 0. && a <= peak &&
           s.speed_mps + a * a / (2. * jerk) <= speed + 1.e-10;
}

bool step_reference(OtLaunchState& state, double plan_speed, double lead_target, double seconds,
                    OtLaunchReport& report) noexcept
{
    if (seconds == 0.)
        return true;
    const double a = state.acceleration_mps2;
    const double room = std::min(plan_speed, lead_target) - state.speed_mps;
    const double lower = std::max(0., a - jerk * seconds);
    const double upper = std::min(peak, a + jerk * seconds);

    // To finish the next frame at acceleration b, reserve the speed
    // acquired during that frame and during the subsequent release:
    // dt*(a+b)/2 + b²/(2J) <= room. Use the positive, stable root.
    // A shrinking measured limit never forces a discontinuity in a.
    const double remaining = 2. * jerk * std::max(0., room - .5 * seconds * a);
    const double half = .5 * jerk * seconds;
    const double sustainable = remaining / (std::sqrt(half * half + remaining) + half);
    const double desired = (report.flags & OT_LAUNCH_PAUSE) ? 0. : sustainable;
    const double next = std::clamp(desired, lower, upper);

    // A last partial frame can finish its release before the epoch.
    // Integrating a full step in that case would exceed plan speed.
    const double interval = next == 0. && a > 0. ? std::min(seconds, a / jerk) : seconds;
    state.speed_mps += .5 * (a + next) * interval;
    if (state.speed_mps > plan_speed + 1.e-9)
        return false;
    state.speed_mps = std::min(plan_speed, state.speed_mps);
    state.acceleration_mps2 = next;
    // Even a sub-nanometre residual cannot buy more than one frame
    // of jerk. Keep the last tiny acceleration if release needs a tick.
    if (a <= jerk * seconds && state.acceleration_mps2 < 1.e-10 &&
        plan_speed - state.speed_mps < 1.e-10) {
        state.acceleration_mps2 = 0.;
        state.speed_mps = plan_speed;
    }
    report.jerk_mps3 = (state.acceleration_mps2 - a) / seconds;
    return valid_reference(state, plan_speed);
}

bool stop_demand(const OtLaunchState& state, double measured, double& distance) noexcept
{
    // Reserve the larger of the reference and measured forward demand.
    // No credit is taken for deceleration or negative ground motion.
    const double speed = std::max(measured, state.speed_mps);
    const double acceleration = state.acceleration_mps2;
    if (speed + .5 * acceleration * acceleration / jerk > 80.) {
        // Outside the speed domain of the tangent-return estimate.
        // A negative sentinel is never a usable stopping allowance.
        distance = -1.;
        return true;
    }
    OtBrake stop{};
    if (!ot_brake(speed, acceleration, 0., &stop))
        return false;
    distance = stop.stop_distance + .5 * speed;
    return true;
}
} // namespace opentriplex::departure
