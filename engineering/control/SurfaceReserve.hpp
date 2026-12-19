// SPDX-License-Identifier: GPL-3.0-or-later
// 舵面补偿 / Preserve the four achieved efforts while shifting motor load.
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
// Stations 0..5 in N. The four surface positions 6..9 are in radians.
using EffectorValues = std::array<double, F11_EFFECTORS>;

struct SurfaceReserve {
    EffectorValues peak{};
    double baseline_up_n{}, peak_up_n{}, upper_bound_n{};
    unsigned pivots{};
};

// Keep the original collective and moments, including any signed residual.
// Accepts the six-tilt surface matrix [roll pair, pitch/yaw pair] from the
// nominal allocator. A zero gain requires a separate motor-only solve.
// Returns nullopt for bad data, an unsupported matrix or a numerical
// failure. The returned vector is a capability witness, not a command.
[[nodiscard]] std::optional<SurfaceReserve>
surface_reserve(const F11Problem& problem, const EffectorValues& allocated,
                const StationValues& projection) noexcept;
} // namespace opentriplex
