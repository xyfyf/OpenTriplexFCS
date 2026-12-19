// SPDX-License-Identifier: GPL-3.0-or-later
// Private linear problem after eliminating collective and the surface pairs.
#pragma once
#include "SurfaceReserve.hpp"

namespace opentriplex::balance
{
constexpr unsigned variables = F11_STATIONS - 1;
constexpr unsigned bands = F11_STATIONS + 3;
using Direction = std::array<double, variables>;

// A signed displacement in N for each of the first five motors. The
// last motor absorbs the opposite sum. Each band contains the origin.
struct Band {
    Direction a{};
    double lower{}, upper{};
};

struct Region {
    std::array<Band, bands> constraint{};
    Direction gain{};
};

struct Optimum {
    Direction shift{};
    double upper_gain_n{};
    unsigned pivots{};
};

// Starts from the existing feasible allocation. A finite iteration cap
// and independent upper bound prevent an unfinished solve being accepted.
[[nodiscard]] std::optional<Optimum> maximize(const Region& region) noexcept;
} // namespace opentriplex::balance
