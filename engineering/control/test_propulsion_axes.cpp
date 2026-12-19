// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed geometry checks. The expected vectors use Euler rotations
// independent of the quaternion implementation under test.
#include "PropulsionAxes.hpp"
#include "RotorSupport.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <numbers>

namespace
{
using namespace opentriplex;
constexpr double pi = std::numbers::pi;

void near(double a, double b, double tolerance = 1.e-12)
{
    assert(std::abs(a - b) < tolerance);
}

Attitude orientation(double roll, double pitch, double heading, double scale = 1.)
{
    const double sr = std::sin(.5 * roll), cr = std::cos(.5 * roll);
    const double sp = std::sin(.5 * pitch), cp = std::cos(.5 * pitch);
    const double sy = std::sin(.5 * heading), cy = std::cos(.5 * heading);
    return {scale * (cr * cp * cy + sr * sp * sy), scale * (sr * cp * cy - cr * sp * sy),
            scale * (cr * sp * cy + sr * cp * sy), scale * (cr * cp * sy - sr * sp * cy)};
}

ResolvedForce checked(const Attitude& q, const StationValues& tilt, double course,
                      const StationValues& thrust)
{
    const auto axes = propulsion_axes(q, tilt, course);
    assert(axes);
    const auto force = resolve_thrust(*axes, thrust);
    assert(force);
    LaneSample lane{};
    lane.navigation.attitude = q;
    lane.measured.tilt_radians = tilt;
    lane.measured.thrust_newtons = thrust;
    constexpr double mass = 2400.;
    const auto fraction = measured_rotor_fraction(lane, mass);
    assert(fraction);
    near(*fraction, force->up_n / (mass * F11_G));
    return *force;
}

void tilt_and_course()
{
    StationValues thrust{};
    thrust.fill(7000.);
    const auto hover = checked({}, {}, pi, thrust);
    near(hover.up_n, 42000.);
    near(hover.along_n, 0.);
    near(hover.right_n, 0.);

    // At a northbound heading on an eastbound track, forward thrust is
    // to the left. A separate vertical station retains its whole lift.
    const StationValues tilt{F11_HALF_PI, 0., F11_HALF_PI, 0., F11_HALF_PI, 0.};
    const auto split = checked({}, tilt, F11_HALF_PI, {1200., 3400., 600., 0., 7000., 80.});
    near(split.along_n, 0., 1.e-9);
    near(split.right_n, -8800., 1.e-9);
    near(split.up_n, 3480., 1.e-9);

    for (double sign : {-1., 1.}) {
        const double angle = sign * .2;
        const StationValues first{2000.};
        const auto banked = checked(orientation(angle, 0., 0.), {}, 0., first);
        near(banked.right_n, 2000. * std::sin(angle), 1.e-9);
        near(banked.up_n, 2000. * std::cos(angle), 1.e-9);
        const auto pitched = orientation(0., angle, 0.);
        const auto up = checked(pitched, {}, 0., first);
        near(up.along_n, -2000. * std::sin(angle), 1.e-9);
        const auto forward = checked(pitched, tilt, 0., first);
        near(forward.along_n, 2000. * std::cos(angle), 1.e-9);
        near(forward.up_n, 2000. * std::sin(angle), 1.e-9);
        assert(forward.up_n * sign > 0.); // Nose down: a downward force is valid.
    }
}

void unequal_stations()
{
    constexpr double roll = -.26, pitch = .18;
    const StationValues tilt{0., .12, .48, .91, 1.37, F11_HALF_PI};
    const StationValues thrust{6000., 0., 3278., 11., 7000., 934.};
    for (double sign : {-1., 1.}) {
        const double heading = sign * (pi - .17);
        const double course = -sign * (pi - .09);
        const double crab = heading - course;
        const double c = std::cos(crab), s = std::sin(crab);
        // Both encodings and both sides of the permitted norm error
        // must yield the same thrust vectors after normalization.
        for (double scale : {1., -1., .99996, -1.00004}) {
            const auto attitude = orientation(roll, pitch, heading, scale);
            const auto axes = propulsion_axes(attitude, tilt, course);
            assert(axes);
            ResolvedForce expected{};
            for (unsigned i = 0; i < F11_STATIONS; ++i) {
                const double f = std::sin(tilt[i]), u = std::cos(tilt[i]);
                const double nose = f * std::cos(pitch) - u * std::cos(roll) * std::sin(pitch);
                const double side = u * std::sin(roll);
                const double up = f * std::sin(pitch) + u * std::cos(roll) * std::cos(pitch);
                const double along = nose * c - side * s;
                const double right = nose * s + side * c;
                near(axes->along[i], along);
                near(axes->right[i], right);
                near(axes->up[i], up);
                near(std::hypot(axes->along[i], axes->right[i], axes->up[i]), 1.);
                expected.along_n += thrust[i] * along;
                expected.right_n += thrust[i] * right;
                expected.up_n += thrust[i] * up;
            }
            const auto force = checked(attitude, tilt, course, thrust);
            near(force.along_n, expected.along_n, 1.e-8);
            near(force.right_n, expected.right_n, 1.e-8);
            near(force.up_n, expected.up_n, 1.e-8);
        }
    }
}

void rejection()
{
    assert(!propulsion_axes({.w = 0.}, {}, 0.));
    assert(!propulsion_axes({.w = .99994}, {}, 0.));
    assert(!propulsion_axes({.w = 1.00006}, {}, 0.));
    assert(!propulsion_axes({.x = NAN}, {}, 0.));
    assert(!propulsion_axes({.z = INFINITY}, {}, 0.));
    assert(!propulsion_axes({.w = 0., .x = 1.}, {}, 0.));
    const double half = std::sqrt(.5);
    assert(!propulsion_axes({.w = half, .y = half}, {}, 0.)); // Body up is horizontal.
    assert(!propulsion_axes({}, {}, NAN));
    assert(!propulsion_axes({}, {}, pi + .001));
    assert(!propulsion_axes({}, {}, -pi - .001));
    const auto axes = propulsion_axes({}, {}, -pi);
    assert(axes && resolve_thrust(*axes, {}));
    assert(!resolve_thrust({}, {})); // Invalid axes, even with all stations off.
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        StationValues tilt{}, thrust{};
        tilt[i] = -.001;
        assert(!propulsion_axes({}, tilt, 0.));
        tilt[i] = F11_HALF_PI + .001;
        assert(!propulsion_axes({}, tilt, 0.));
        tilt[i] = NAN;
        assert(!propulsion_axes({}, tilt, 0.));
        thrust[i] = -.001;
        assert(!resolve_thrust(*axes, thrust));
        thrust[i] = 7000.01;
        assert(!resolve_thrust(*axes, thrust));
        thrust[i] = INFINITY;
        assert(!resolve_thrust(*axes, thrust));
        auto invalid = *axes;
        invalid.right[i] = .001;
        assert(!resolve_thrust(invalid, {}));
        invalid = *axes;
        invalid.up[i] = NAN;
        assert(!resolve_thrust(invalid, {}));
    }
}
} // namespace

int main()
{
    tilt_and_course();
    unequal_stations();
    rejection();
}
