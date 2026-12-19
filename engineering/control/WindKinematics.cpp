// SPDX-License-Identifier: GPL-3.0-or-later
#include "WindKinematics.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr double correction_limit = .015; // rad/s
constexpr double yaw_limit = .09;         // rad/s

bool valid(const WindMotion& x) noexcept
{
    using wing::bounded;
    return bounded(x.bank_rad, .70) && bounded(x.wind_n_mps, 30.) && bounded(x.wind_e_mps, 30.) &&
           bounded(x.ground_n_mps, 120.) && bounded(x.ground_e_mps, 120.) &&
           bounded(x.lateral_mps2, 5.) && bounded(x.longitudinal_mps2, 3.);
}
} // namespace

std::optional<double> axial_wind_rate(const std::array<double, 3>& rate_mps2, double pitch_rad,
                                      double heading_rad) noexcept
{
    if (!wing::bounded(pitch_rad, .70) || !wing::bounded(heading_rad, wing::pi))
        return std::nullopt;
    for (double rate : rate_mps2)
        if (!wing::bounded(rate, 10.))
            return std::nullopt;
    const auto& [dn, de, dd] = rate_mps2;
    // The forward body axis in NED is (cos pitch cos heading,
    // cos pitch sin heading, -sin pitch). Roll is about that same axis.
    // A growing downdraft therefore adds axial airspeed when nose-up.
    const double horizontal = dn * std::cos(heading_rad) + de * std::sin(heading_rad);
    return dd * std::sin(pitch_rad) - horizontal * std::cos(pitch_rad);
}

std::optional<WindKinematics> wind_kinematics(const WindMotion& x) noexcept
{
    const auto axial = axial_wind_rate(x.wind_rate_mps2, x.pitch_rad, x.heading_rad);
    if (!axial || !valid(x))
        return std::nullopt;
    const double dn = x.wind_rate_mps2[0], de = x.wind_rate_mps2[1];
    WindKinematics result{};
    result.axial_rate_mps2 = *axial;

    const OtTrackSample track{
        .vn = x.ground_n_mps, .ve = x.ground_e_mps, .wind_n = x.wind_n_mps, .wind_e = x.wind_e_mps};
    const double base = wing::coordinated_yaw_rate(track, x.lateral_mps2, x.longitudinal_mps2);
    result.base_yaw_rad_s = result.yaw_rate_rad_s = base;
    const double speed = std::hypot(track.vn, track.ve);
    if (speed <= 1. || (dn == 0. && de == 0.))
        return result;

    // Project the inertial derivative onto the instantaneous track.
    // Differentiating wind components in the rotating track frame would
    // add an extra turn term. Here dVa/dt = a_ground - dW/dt.
    const double north = track.vn / speed, east = track.ve / speed;
    const double forward = north * dn + east * de;
    const double right = north * de - east * dn;
    // Rebuild before subtracting the base so opposing terms can cancel
    // inside the shared saturation, low-speed fade and reverse-flow gate.
    const double changed =
        wing::coordinated_yaw_rate(track, x.lateral_mps2 - right, x.longitudinal_mps2 - forward);
    result.yaw_correction_rad_s = std::clamp(changed - base, -correction_limit, correction_limit);
    result.yaw_rate_rad_s = std::clamp(base + result.yaw_correction_rad_s, -yaw_limit, yaw_limit);
    return result;
}
} // namespace opentriplex
