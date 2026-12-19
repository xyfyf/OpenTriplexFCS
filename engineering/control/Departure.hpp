// SPDX-License-Identifier: GPL-3.0-or-later
// 从空中悬停前转 / Measured departure on the first, level straight.
// No runway, weight-on-wheels, liftoff detection or aircraft rating.
#pragma once
#include "flight11.h"
#include "route.h"

namespace opentriplex
{
inline constexpr OtLaunchLimits example_launch{
    .max_lead_mps = 4., .extra_straight_s = 4., .height_loss_m = 1., .sink_mps = .8};

// A voting decision may delay or cancel a transfer. It cannot promote
// a lane without its own evidence, or remove a local protection.
enum class LaunchConstraint { Local, Wait, Pause, Abort, Guard };

struct LaunchPoint {
    uint32_t frame{}, elapsed_frames{}, total_frames{};
    double plan_speed_mps{}, along_mps{}, cross_track_m{};
    double height_loss_m{};        // planned minus measured, up positive
    double straight_remaining_m{}; // before the first turn or endpoint
    double reserve_m{};            // before height change or final braking, whichever is first
    bool request_return{};
    LaunchConstraint constraint{};
};

[[nodiscard]] bool valid_launch_limits(const OtLaunchLimits& limits, unsigned entry) noexcept;
// Build from one lane's measurements and the previous committed control
// history. Other lanes never donate attitude, speed or support evidence.
[[nodiscard]] bool departure_evidence(const F11Sense& sample, const F11Actuators& previous,
                                      const F11Law& lane, const F11ThrustLimits& limits,
                                      uint32_t frame, OtLaunchEvidence& out) noexcept;

// During OT_LAUNCH_CAPTURE the signed along-track hold correction fades
// to zero at 0.60 m/s³. Supply the last accepted correction as evidence,
// even after a voter change. Speed and ramp acceleration stay at zero.
// On abort only the forward ramp feeds the tangent stop. On failure
// both the state and report are unchanged.
[[nodiscard]] bool update_departure(const OtLaunchLimits& limits, const LaunchPoint& point,
                                    const OtLaunchEvidence& evidence, OtLaunchState& state,
                                    OtLaunchReport& report) noexcept;
[[nodiscard]] bool valid_launch_report(const OtLaunchReport& report) noexcept;
// Check the *current* wing command as well as the committed history.
[[nodiscard]] bool wing_ready(unsigned mode, unsigned flags, double energy, double bank,
                              double heading) noexcept;
} // namespace opentriplex
