// SPDX-License-Identifier: GPL-3.0-or-later
// 返转接载 / Rotor support during conversion back to hover.
#pragma once
#include "flight11.h"

namespace opentriplex
{
inline constexpr unsigned rotor_takeover_samples = 80;
inline constexpr double maximum_return_tilt_rate = .30;
inline constexpr double hover_entry_speed_mps = 1.25;

struct ReloadSample {
    OtRotorSupport rotor{};
    double mass_kg{}, density_kg_m3{}, bank_rad{};
    double axial_mps{}, horizontal_mps{}, climb_mps{}, wing_fraction{};
    double min_tilt_rad{}, max_tilt_rad{}, previous_tilt_rad{};
    double thrust_residual_n{}, pitch_residual_nm{};
    bool repeated{};
};

// Braking may consume wing lift faster than the rotors pick it up.
// A positive result is a local force check, not a landing clearance.
[[nodiscard]] bool assess_reload(const ReloadSample& sample, OtReloadReport& report) noexcept;
[[nodiscard]] bool reload_blocks_braking(const OtReloadReport& report) noexcept;
[[nodiscard]] bool valid_reload_report(const OtReloadReport& report) noexcept;
[[nodiscard]] bool same_reload_observation(const OtReloadReport& report,
                                           const OtReloadReport& measured) noexcept;

// Build the same observation before route sequencing and inside the
// wing controller. The first call takes only *committed* residuals.
[[nodiscard]] bool observe_reload(const F11Sense& sample, const F11Actuators& previous,
                                  const F11Law& lane, const F11ThrustLimits& limits,
                                  double bank_rad, bool repeated, OtReloadReport& report) noexcept;
[[nodiscard]] bool observe_reload(const OtWingInput& input, OtReloadReport& report) noexcept;

// High-level route phase and actual rotor-borne control are separate.
// Holding the release never fabricates evidence or increments it twice.
[[nodiscard]] bool update_rotor_release(const OtWingInput& input, OtWing& state,
                                        OtWingCommand& output) noexcept;
// The same tilt ceiling is used through the release frame. A shortfall
// in this allocation can still veto the discrete handoff, without
// clipping the command or changing the solved forces.
void confirm_rotor_release(const OtWing& previous, OtWing& next, F11Action& action) noexcept;
} // namespace opentriplex
