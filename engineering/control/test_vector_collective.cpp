// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed scalar, track-plane and mixed-axis allocation checks.
#include "VectorCollective.hpp"
#include "VectorDirector.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>

namespace
{
using namespace opentriplex;
constexpr double pi = std::numbers::pi;

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) <= 1.e-8);
}

CollectiveRequest uniform(double tilt, double thrust = 1000.)
{
    CollectiveRequest x{};
    x.measured_tilt_rad.fill(tilt);
    x.measured_thrust_n.fill(thrust);
    x.previous_thrust_n.fill(thrust);
    return x;
}

VectorCollective checked(const CollectiveRequest& x)
{
    const auto y = vector_collective(x);
    assert(y && y->demand_n >= 0. && y->demand_n <= 42000.);
    assert(y->forward_weight >= 0. && y->forward_weight <= 1.);
    near(std::accumulate(y->preferred_n.begin(), y->preferred_n.end(), 0.), y->reachable_n);
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double cap = x.limits ? x.limits->upper_n[i] : 7000.;
        assert(y->preferred_n[i] >= 0. && y->preferred_n[i] <= cap);
        assert(std::abs(y->preferred_n[i] - x.previous_thrust_n[i]) <= 200. + 1.e-10);
    }
    const auto axes = propulsion_axes(x.attitude, x.measured_tilt_rad, x.course_rad);
    assert(axes);
    const auto force = resolve_thrust(*axes, y->preferred_n);
    assert(force);
    near(force->up_n, y->preferred_force.up_n);
    near(force->right_n, y->preferred_force.right_n);
    near(force->along_n, y->preferred_force.along_n);
    if (y->floor_possible) {
        assert(y->minimum_supported_n <= y->reachable_n);
        assert(y->reachable_n <= y->maximum_supported_n);
        assert(force->up_n + 1.e-8 >= x.minimum_up_n);
    }
    return *y;
}

void vertical()
{
    auto x = uniform(0.);
    x.along_n = 50000.;
    x.up_n = 6500.;
    x.measured_thrust_n.fill(0.); // equal weights before the first loaded readback
    auto y = checked(x);
    near(y.forward_weight, 0.);
    near(y.demand_n, 6500.);
    near(y.preferred_force.up_n, 6500.);
    near(y.preferred_force.along_n, 0.);
    assert(y.floor_possible && !y.support_priority);
    x.up_n = 90000.;
    y = checked(x);
    near(y.demand_n, 42000.);
    near(y.reachable_n, 7200.);
    x.up_n = -2500.;
    y = checked(x);
    near(y.demand_n, 0.);
    near(y.reachable_n, 4800.);
    x.minimum_up_n = 5500.;
    y = checked(x);
    near(y.reachable_n, 5500.);
    assert(y.floor_possible && y.support_priority);
}

void track_and_reverse()
{
    auto x = uniform(F11_HALF_PI);
    for (double course : {-.3, .3, pi}) {
        x.course_rad = course;
        x.along_n = 6000. * std::cos(course);
        const auto y = checked(x);
        near(y.forward_weight, 1.);
        near(y.demand_n, 6000.);
        near(y.axis_along, std::cos(course));
        near(y.preferred_force.along_n, x.along_n);
        near(y.preferred_force.right_n, -6000. * std::sin(course));
        near(y.preferred_force.up_n, 0.);
    }
    // A reverse axis cannot deliver positive along-track force.
    x.along_n = 6000.;
    near(checked(x).demand_n, 0.);
    for (double course : {-F11_HALF_PI, F11_HALF_PI, F11_HALF_PI - .001}) {
        x.course_rad = course;
        assert(!vector_collective(x)); // no credible up or track projection
    }
    // A purely horizontal axis cannot meet a positive lift floor.
    // Reducing the requested 6000 N would buy no lift at all.
    x.course_rad = 0.;
    x.minimum_up_n = 20.;
    const auto horizontal = checked(x);
    assert(!horizontal.floor_possible);
    near(horizontal.demand_n, 6000.);
    near(horizontal.preferred_force.up_n, 0.);
    near(horizontal.preferred_force.along_n, 6000.);
}

void weighted_fit()
{
    // At the middle of the transfer range the two weights are equal.
    // The least-squares solution is the dot product with this unit axis.
    constexpr double tilt = (.65 + 1.38) * .5;
    auto x = uniform(tilt);
    x.up_n = 4000.;
    x.along_n = 4200.;
    auto y = checked(x);
    near(y.forward_weight, .5);
    near(y.demand_n, x.up_n * std::cos(tilt) + x.along_n * std::sin(tilt));

    // Three vertical stations and three forward stations. The measured
    // loads choose the weight. The reachable split corrects the axis.
    x.measured_tilt_rad = {0., 0., 0., F11_HALF_PI, F11_HALF_PI, F11_HALF_PI};
    for (bool forward : {false, true}) {
        for (unsigned i = 0; i < F11_STATIONS; ++i)
            x.measured_thrust_n[i] = (i >= 3u) == forward ? 2000. : 0.;
        x.up_n = x.along_n = 3000.;
        y = checked(x);
        near(y.forward_weight, forward ? 1. : 0.);
        near(y.axis_along, .5);
        near(y.axis_up, .5);
        near(y.demand_n, 6000.);
        near(y.preferred_force.along_n, 3000.);
        near(y.preferred_force.up_n, 3000.);
    }
}

void power_caps()
{
    auto x = uniform(0.);
    x.limits = ThrustLimits{{800., 1000., 7000., 7000., 7000., 7000.}};
    x.up_n = 5700.;
    auto y = checked(x);
    // The first motor is locked at the lower stop. The second has only
    // half a stroke left. All six start halfway through their own travel.
    constexpr StationValues expected{800., 900., 1000., 1000., 1000., 1000.};
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        near(y.preferred_n[i], expected[i]);
    near(y.maximum_supported_n, 6600.);
    x.up_n = x.minimum_up_n = 6800.;
    y = checked(x);
    assert(!y.floor_possible);
    near(y.demand_n, 6800.);
    near(y.preferred_force.up_n, 6600.);
    x.limits = ThrustLimits::uniform(800.);
    y = checked(x);
    near(y.reachable_n, 4800.);
    assert(!y.floor_possible);
}

void support_at_high_tilt()
{
    // A small but usable vertical component. A 0.12 cosine cutoff used
    // to leave this at 4800 N and miss the floor by 120 N.
    auto x = uniform(std::acos(.10));
    x.up_n = x.minimum_up_n = 600.;
    auto y = checked(x);
    assert(y.floor_possible && y.support_priority);
    near(y.minimum_supported_n, 6000.);
    near(y.maximum_supported_n, 7200.);
    near(y.demand_n, 6000.);
    near(y.preferred_force.up_n, 600.);

    // 机头下俯时，部分推进站的垂直分力为负。The aerodynamic
    // requirement is met by redistributing the same 6000 N total.
    constexpr double pitch = -pi / 6.;
    x.attitude = {std::cos(pitch / 2.), 0., std::sin(pitch / 2.), 0.};
    x.measured_tilt_rad = {0., 0., 0., F11_HALF_PI, F11_HALF_PI, F11_HALF_PI};
    const double up = std::cos(pitch), down = -std::sin(pitch);
    x.up_n = 3000. * (up - down);
    x.along_n = 3000. * (up + down);
    x.minimum_up_n = 1700.;
    y = checked(x);
    assert(y.floor_possible && y.support_priority);
    near(y.reachable_n, 6000.);
    near(y.preferred_force.up_n, 1700.);
    near(y.minimum_supported_n, 4800. + (1700. - 2400. * (up - down)) / up);
    near(y.maximum_supported_n, 7200. - (1700. - 3600. * (up - down)) / down);
    for (unsigned i = 0; i < 3u; ++i)
        assert(y.preferred_n[i] > 1000. && y.preferred_n[i + 3u] < 1000.);
}

void excess_wing_lift()
{
    // Excess wing lift never authorizes negative rotor support. Test
    // the bridge which converts the measured wing fraction to newtons.
    F11Sense m{};
    F11Flight flight{};
    flight.request.min_projected_support = .95;
    m.mass = 2400.;
    m.wing_fraction = 1.25;
    m.nav.q[0] = std::cos(.05);
    m.nav.q[2] = -std::sin(.05);
    for (double previous : {1000., 200.}) {
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            m.feedback.tilt[i] = F11_HALF_PI;
            m.feedback.thrust[i] = flight.previous.thrust[i] = previous;
        }
        const auto y = prepare_vector_collective(m, flight, 0., 0., 6000.);
        assert(y && y->support_priority);
        assert(y->floor_possible == (previous == 200.));
        near(y->reachable_n, 6. * (previous - 200.));
        near(y->preferred_force.up_n, -y->reachable_n * std::sin(.1));
    }
}

void invalid()
{
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double infinity = std::numeric_limits<double>::infinity();
    for (double bad : {nan, infinity, -infinity, 100001., -100001.}) {
        auto x = uniform(0.);
        x.along_n = bad;
        assert(!vector_collective(x));
        x.along_n = 0.;
        x.up_n = bad;
        assert(!vector_collective(x));
        x.up_n = 0.;
        x.minimum_up_n = bad;
        assert(!vector_collective(x));
    }
    auto x = uniform(0.);
    x.minimum_up_n = -.01;
    assert(!vector_collective(x));
    x = uniform(0.);
    x.limits = ThrustLimits::uniform(799.);
    assert(!vector_collective(x));
    x = uniform(0.);
    x.previous_thrust_n[3] = nan;
    assert(!vector_collective(x));
    x = uniform(0.);
    x.measured_thrust_n[5] = 7001.;
    assert(!vector_collective(x));
    x = uniform(0.);
    x.measured_tilt_rad[1] = -.1;
    assert(!vector_collective(x));
    x = uniform(0.);
    x.attitude.w = 0.;
    assert(!vector_collective(x));
}
} // namespace

int main()
{
    vertical();
    track_and_reverse();
    weighted_fit();
    power_caps();
    support_at_high_tilt();
    excess_wing_lift();
    invalid();
}
