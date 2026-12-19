// SPDX-License-Identifier: GPL-3.0-or-later
// 固定翼侧滑抑制 / One per-lane step upstream of yaw_reference.
#pragma once
#include "slip.h"

namespace wing
{
struct SlipInput {
    uint32_t frame{};
    double beta_rad{}, bank_rad{}, pitch_rad{}; // beta from body air velocity, positive right
    double body_q_rad_s{}, body_r_rad_s{};      // FRD pitch and yaw gyros
    double airspeed_mps{}, density_kg_m3{};     // axial airspeed
    double heading_blend{};                     // current wing heading authority
    double turn_rate_rad_s{};                   // already constrained coordinated_yaw_rate
    double previous_yaw_residual_nm{};          // accepted demand minus allocation
    bool enabled{}, frame_gap{}, repeated_feedback{};
};

[[nodiscard]] bool valid_slip_history(const OtSlipHistory& history) noexcept;
[[nodiscard]] bool valid_slip_report(const OtSlipReport& report) noexcept;

// Pass the final turn rate once, without any separate beta correction.
// Output is the wing branch only. The downstream heading blend, sector
// stops and fixed-heading override remain authoritative. Clear enabled
// when measurements or the protected flight mode no longer permit damping.
// A gap or withdrawal resets all dynamic state and preserves the base rate.
// A duplicate, stale frame or malformed input leaves both arguments intact.
[[nodiscard]] bool slip_damper(OtSlipHistory& history, const SlipInput& input,
                               OtSlipReport& report) noexcept;
} // namespace wing
