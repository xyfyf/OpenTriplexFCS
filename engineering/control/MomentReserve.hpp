// SPDX-License-Identifier: GPL-3.0-or-later
// 固定舵面、总推力和三轴力矩下的单轴分力极值。
#pragma once
#include "FlightInputs.hpp"

namespace opentriplex
{
struct MomentReserve {
    StationValues peak_n{};
    double baseline_up_n{}, peak_up_n{};
    unsigned rank{}, evaluations{}; // movable-column rank and tested vertices
};

// Preserve the achieved four motor rows, not the allocator's target.
// Only the first six columns are used. Projection is signed in [-1,1].
// The returned split remains inside the supplied station bounds. Invalid
// input, ambiguous rank or an unverified optimum returns nullopt.
[[nodiscard]] std::optional<MomentReserve> moment_reserve(const F11Problem& problem,
                                                          const StationValues& allocated_n,
                                                          const StationValues& projection) noexcept;
} // namespace opentriplex
