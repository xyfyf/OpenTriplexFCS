// SPDX-License-Identifier: GPL-3.0-or-later
// 空气功率投影 / Ground track and air path differ in both yaw and slope.
#include "AirPathPower.hpp"
#include "ThrustBounds.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
bool valid_velocity(const NorthEastDown& v, double maximum) noexcept
{
    return std::abs(v.north) <= maximum && std::abs(v.east) <= maximum &&
           std::abs(v.down) <= maximum;
}

StationValues stations(const double (&source)[F11_STATIONS]) noexcept
{
    StationValues result{};
    std::copy_n(source, F11_STATIONS, result.begin());
    return result;
}

double forward_axis(const Attitude& q, double north, double east, double up) noexcept
{
    const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    const double a = 1. - 2. * (q.y * q.y + q.z * q.z) / norm;
    const double b = 2. * (q.x * q.y + q.w * q.z) / norm;
    const double c = 2. * (q.w * q.y - q.x * q.z) / norm;
    return a * north + b * east + c * up;
}
} // namespace

bool same_power_path(const OtPowerPath& a, const OtPowerPath& b) noexcept
{
    return a.status == b.status && a.tas_mps == b.tas_mps && a.axial_fraction == b.axial_fraction &&
           a.minimum_up_n == b.minimum_up_n && a.minimum_air_force_n == b.minimum_air_force_n &&
           a.maximum_air_force_n == b.maximum_air_force_n;
}

bool valid_power_path(const OtPowerPath& path) noexcept
{
    if (path.status == OT_PATH_POWER_OFF)
        return same_power_path(path, {});
    if (!wing::ok(path.minimum_up_n, 0., 100000.))
        return false;
    const bool empty = path.minimum_air_force_n == 0. && path.maximum_air_force_n == 0.;
    if (path.status == OT_PATH_POWER_NO_AXIS)
        return empty && path.tas_mps == 0. && path.axial_fraction == 0.;
    if (!wing::ok(path.tas_mps, 1., 180.) || !wing::ok(path.axial_fraction, .70, 1.))
        return false;
    if (path.status == OT_PATH_POWER_NO_SUPPORT)
        return empty;
    return path.status == OT_PATH_POWER_USABLE &&
           wing::ok(path.minimum_air_force_n, -42000., path.maximum_air_force_n) &&
           path.maximum_air_force_n <= 42000.;
}

std::optional<AirPathAuthority> air_path_authority(const AirPathSample& x) noexcept
{
    if (!valid_velocity(x.velocity_mps, 100.) || !valid_velocity(x.wind_mps, 30.) ||
        !wing::ok(x.mass_kg, 1600., 3000.) || !wing::ok(x.axial_mps, 0., 100.) ||
        !wing::ok(x.wing_fraction, -1., 2.) || !wing::ok(x.support_fraction, .90, 1.))
        return std::nullopt;
    const double n = x.velocity_mps.north - x.wind_mps.north;
    const double e = x.velocity_mps.east - x.wind_mps.east;
    const double u = x.wind_mps.down - x.velocity_mps.down;
    const double horizontal = std::hypot(n, e);
    const double speed = std::hypot(horizontal, u);
    const auto axes =
        propulsion_axes(x.attitude, x.tilt_rad, horizontal > 0. ? std::atan2(e, n) : 0.);
    const auto travel = thrust_travel(x.previous_n, x.limits);
    if (!axes || !travel)
        return std::nullopt;

    AirPathAuthority result{};
    auto& path = result.path;
    path.status = OT_PATH_POWER_NO_AXIS;
    path.minimum_up_n = std::max(0., x.support_fraction - x.wing_fraction) * x.mass_kg * F11_G;
    // Do not turn a hover, reverse flow or a pressure disagreement into a
    // plausible estimate of the excess power available in wing flight.
    if (speed < 1. || horizontal < 1. || x.axial_mps < 1.)
        return result;
    const double axial = forward_axis(x.attitude, n, e, u);
    const double fraction = std::min(1., axial / speed);
    if (fraction < .70 || std::abs(x.axial_mps - axial) > 2.5 + .035 * axial)
        return result;

    // Dynamic pressure follows the pressure channel. Kinematic velocity
    // supplies the direction only. The TAS used for F dot V is unfiltered.
    path.axial_fraction = fraction;
    path.tas_mps = x.axial_mps / fraction;
    double peak = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double cosine = (axes->along[i] * horizontal + axes->up[i] * u) / speed;
        result.direction[i] = std::clamp(cosine, -1., 1.);
        peak += axes->up[i] * (axes->up[i] > 0. ? travel->upper[i] : travel->lower[i]);
    }
    if (peak < path.minimum_up_n) {
        path.status = OT_PATH_POWER_NO_SUPPORT;
        return result;
    }
    const auto range =
        force_window(result.direction, axes->up, x.previous_n, x.limits, path.minimum_up_n);
    if (!range || range->lower_n > range->upper_n + 1.e-7)
        return std::nullopt;
    result.window = *range;
    path.status = OT_PATH_POWER_USABLE;
    path.minimum_air_force_n = std::clamp(range->lower_n, -42000., 42000.);
    path.maximum_air_force_n = std::clamp(range->upper_n, path.minimum_air_force_n, 42000.);
    if (!valid_power_path(path))
        return std::nullopt;
    return result;
}

std::optional<OtPowerPath> power_path(const F11Sense& sample, const F11Actuators& previous,
                                      const F11ThrustLimits& limits, double floor_fraction) noexcept
{
    if (floor_fraction == 0.)
        return OtPowerPath{};
    if (!valid_thrust_bounds(previous, limits))
        return std::nullopt;
    const auto& n = sample.nav;
    AirPathSample input{.attitude = {n.q[0], n.q[1], n.q[2], n.q[3]},
                        .velocity_mps = {n.v[0], n.v[1], n.v[2]},
                        .wind_mps = {sample.wind[0], sample.wind[1], sample.wind[2]},
                        .tilt_rad = stations(sample.feedback.tilt),
                        .previous_n = stations(previous.thrust),
                        .axial_mps = sample.speed,
                        .mass_kg = sample.mass,
                        .wing_fraction = sample.wing_fraction,
                        .support_fraction = floor_fraction};
    if (limits.active)
        input.limits = ThrustLimits{stations(limits.upper_n)};
    const auto authority = air_path_authority(input);
    if (!authority)
        return std::nullopt;
    return authority->path;
}
} // namespace opentriplex
