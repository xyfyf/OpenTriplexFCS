// SPDX-License-Identifier: GPL-3.0-or-later
// 三轴双向力矩余量 / Independent signed moment margins at one allocation.
#pragma once
#include "SurfaceReserve.hpp"

namespace opentriplex
{
struct AxisEndpoint {
    EffectorValues command{};          // absolute station thrusts [N] and surface positions [rad]
    double available_nm{}, upper_nm{}; // nonnegative gain and checked upper bound [N m]
    unsigned pivots{};
};

struct AxisReserve {
    std::array<AxisEndpoint, 3> negative{}, positive{}; // roll, pitch, yaw
};

// Keep the achieved collective and both other moments. The six signed
// up projections refer to the same frozen station axes throughout.
// The starting command must meet the upward floor within 1e-8 N.
// Each endpoint has its own witness. The six gains are not simultaneous.
// Invalid data or an unverified optimum returns nullopt.
[[nodiscard]] std::optional<AxisReserve> axis_reserve(const F11Problem& problem,
                                                      const EffectorValues& allocated,
                                                      const StationValues& up,
                                                      double minimum_up_n) noexcept;
} // namespace opentriplex
