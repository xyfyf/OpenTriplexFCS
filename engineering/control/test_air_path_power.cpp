// SPDX-License-Identifier: GPL-3.0-or-later
// 固定空气速度和六站角度，检查三维功率投影及倾转约束。
#include "AirPathPower.hpp"
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr double weight = 2400. * F11_G;
void near(double actual, double expected)
{
    assert(std::abs(actual - expected) < 1.e-8);
}

AirPathSample level()
{
    AirPathSample sample{.velocity_mps = {60., 0., 0.},
                         .axial_mps = 60.,
                         .mass_kg = 2400.,
                         .wing_fraction = 1.,
                         .support_fraction = .95};
    sample.previous_n.fill(1000.);
    sample.tilt_rad.fill(F11_HALF_PI);
    return sample;
}

void air_velocity()
{
    auto x = level();
    // Velocity and wind have horizontal and vertical components. Only
    // their difference is relevant. The aircraft points along north.
    x.velocity_mps = {66., 7., -3.};
    x.wind_mps = {6., -5., 2.};
    x.tilt_rad = {0., .2, .5, .9, 1.2, F11_HALF_PI};
    x.limits = ThrustLimits::uniform(1200.);
    x.limits->upper_n[1] = 930.;
    const auto y = air_path_authority(x);
    assert(y && y->path.status == OT_PATH_POWER_USABLE);
    const double tas = std::sqrt(60. * 60. + 12. * 12. + 5. * 5.);
    near(y->path.tas_mps, tas);
    near(y->path.axial_fraction, 60. / tas);
    double low = 0., high = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        // Direct F dot (V - W) in the body frame.
        const double speed = 60. * std::sin(x.tilt_rad[i]) + 5. * std::cos(x.tilt_rad[i]);
        near(y->direction[i] * tas, speed);
        low += speed * 800.;
        high += speed * x.limits->upper_n[i];
    }
    near(y->path.minimum_air_force_n * tas, low);
    near(y->path.maximum_air_force_n * tas, high);
    // Rotate aircraft, wind and ground speed together.
    const double q = std::sqrt(.5);
    x.attitude = {q, 0., 0., q};
    x.velocity_mps = {-7., 66., -3.};
    x.wind_mps = {5., 6., 2.};
    const auto rotated = air_path_authority(x);
    assert(rotated);
    near(rotated->path.maximum_air_force_n, y->path.maximum_air_force_n);
}

void force_floor()
{
    auto x = level();
    x.tilt_rad = {0., 0., 0., F11_HALF_PI, F11_HALF_PI, F11_HALF_PI};
    x.wing_fraction = x.support_fraction - 3300. / weight;
    x.velocity_mps.down = 6.;
    const auto h = air_path_authority(x);
    assert(h && h->path.status == OT_PATH_POWER_USABLE);
    near(h->path.minimum_up_n, 3300.);
    // Upward propulsive force absorbs power in this descent. Maximizing
    // air-path power uses exactly the required support, never less.
    near(h->path.maximum_air_force_n * h->path.tas_mps, 3600. * 60. - 3300. * 6.);
    near(h->path.minimum_air_force_n * h->path.tas_mps, 2400. * 60. - 3600. * 6.);
    x.limits = ThrustLimits::uniform(1050.);
    const auto off = air_path_authority(x);
    assert(off && off->path.status == OT_PATH_POWER_NO_SUPPORT);
    assert(valid_power_path(off->path));
    auto changed = off->path;
    changed.maximum_air_force_n = 1.;
    assert(!valid_power_path(changed));
}

void invalid()
{
    auto x = level();
    x.axial_mps = 20.;
    auto y = air_path_authority(x);
    assert(y && y->path.status == OT_PATH_POWER_NO_AXIS);
    x.velocity_mps.north = -20.;
    y = air_path_authority(x);
    assert(y && y->path.status == OT_PATH_POWER_NO_AXIS);
    x = level();
    x.wind_mps.down = std::numeric_limits<double>::infinity();
    assert(!air_path_authority(x));
    x = level();
    x.attitude = {0., 0., 0., 0.};
    assert(!air_path_authority(x));
    x = level();
    x.mass_kg = 0.;
    assert(!air_path_authority(x));
    x = level();
    x.support_fraction = .89;
    assert(!air_path_authority(x));
    x = level();
    x.limits = ThrustLimits::uniform(799.);
    assert(!air_path_authority(x));
}
} // namespace

int main()
{
    air_velocity();
    force_floor();
    invalid();
}
