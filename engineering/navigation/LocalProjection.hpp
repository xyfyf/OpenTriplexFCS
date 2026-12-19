// SPDX-License-Identifier: GPL-3.0-or-later
// Local linear chart shared by the GNSS observation model and route imports.
// Heights are MSL millimetres on input, positive-down metres locally.
#pragma once
#include "nav15.h"
#include <cstdint>

namespace opentriplex
{
struct GeodeticPoint {
    std::int32_t latitude_e7{}, longitude_e7{}, altitude_msl_mm{};
};

struct LocalPoint {
    double north_m{}, east_m{}, down_m{};
};

class LocalProjection final
{
  public:
    static constexpr double position_limit_m = 5000.;
    static constexpr double metres_per_e7 = .011131949;
    // Keep a small acceptance band for a noisy GNSS measurement near the
    // map boundary. It never enlarges the allowed filter-state domain.
    static constexpr double observation_limit_m = 500000. * metres_per_e7;

    [[nodiscard]] static bool valid(const NavOrigin& origin) noexcept;
    [[nodiscard]] static bool same_frame(const NavOrigin& first, const NavOrigin& second) noexcept;
    [[nodiscard]] static bool contains(const LocalPoint& position) noexcept;
    [[nodiscard]] static bool project(const NavOrigin& origin, const GeodeticPoint& fix,
                                      LocalPoint& position) noexcept;
    [[nodiscard]] static bool unproject(const NavOrigin& origin, const LocalPoint& position,
                                        GeodeticPoint& fix) noexcept;
};
} // namespace opentriplex
