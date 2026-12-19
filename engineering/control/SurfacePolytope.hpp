// SPDX-License-Identifier: GPL-3.0-or-later
// Private linear problem after eliminating collective and the surface pairs.
#pragma once
#include "BoundedPolytope.hpp"
#include "SurfaceReserve.hpp"

namespace opentriplex::balance
{
constexpr unsigned variables = F11_STATIONS - 1;
constexpr unsigned bands = F11_STATIONS + 3;
using MotorRegion = BoundedPolytope<variables, bands>;
using Direction = MotorRegion::Direction;
using Band = MotorRegion::Band;
using Region = MotorRegion::Region;

struct Optimum {
    Direction shift{};
    double upper_gain_n{};
    unsigned pivots{};
};

// Starts from the existing feasible allocation. A finite iteration cap
// and independent upper bound prevent an unfinished solve being accepted.
[[nodiscard]] std::optional<Optimum> maximize(const Region& region) noexcept;
} // namespace opentriplex::balance
