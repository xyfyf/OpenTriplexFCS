// SPDX-License-Identifier: GPL-3.0-or-later
// 三轴联动的力矩储备 / Simultaneous roll, pitch and yaw corrections.
#pragma once
#include "MomentRay.hpp"

namespace opentriplex
{
struct CombinedMoments {
    F11MomentBox report{};
    std::array<MomentRay, 8> corners{};
};

// The bits of a corner index select positive roll (1), pitch (2), yaw (4).
// Floor entries are unsigned magnitudes in [0.01, 100000] N m.
[[nodiscard]] MomentVector signed_corner(const MomentVector& floor_nm, unsigned index) noexcept;

// Largest multiple of the symmetric box contained in the frozen
// moment set at fixed collective, support floor and actuator bounds.
[[nodiscard]] std::optional<CombinedMoments>
combined_moments(const F11Problem& problem, const EffectorValues& allocated,
                 const StationValues& up, double minimum_up_n,
                 const MomentVector& floor_nm) noexcept;

// Construct one complete alternative for a request within the verified
// box. Recheck against the caller's original physical problem. An outside
// request may still be feasible under a direct moment_ray solve.
[[nodiscard]] std::optional<EffectorValues>
mix_moments(const F11Problem& problem, const EffectorValues& allocated, const StationValues& up,
            double minimum_up_n, const CombinedMoments& capability,
            const MomentVector& change_nm) noexcept;
} // namespace opentriplex
