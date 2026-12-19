// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed-point checks of the support monitor, independently of guidance.
#include "VectorSupport.hpp"
#include "VectorDirector.hpp"
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr double mass = 2400.;
constexpr double weight = mass * F11_G;

void near(double a, double b)
{
    assert(std::abs(a - b) < 1.e-8);
}

VectorPoint point(double required_n)
{
    VectorPoint x{.mass_kg = mass, .wing_fraction = 1. - required_n / weight, .floor_fraction = 1.};
    x.measured.thrust_newtons.fill(1050.);
    x.previous.thrust_newtons.fill(1000.);
    x.allocated_thrust_n.fill(1000.);
    x.measured.tilt_radians = {0., 0., 0., F11_HALF_PI, F11_HALF_PI, F11_HALF_PI};
    return x;
}

void fixed_total()
{
    // At this total 600 N can be shifted from the three horizontal
    // stations to the three vertical ones before a bound is hit.
    auto x = point(3300.);
    const auto split = assess_vector(x);
    assert(split && split->flags == (OT_VECTOR_ACTIVE | OT_VECTOR_SHORT | OT_VECTOR_SPLIT));
    near(split->measured_up_n, 3150.);
    near(split->allocated_up_n, 3000.);
    near(split->min_up_n, 2400.);
    near(split->max_up_n, 3600.);
    near(split->margin_n, -300.);

    x.allocated_thrust_n = {1150., 1150., 1150., 850., 850., 850.};
    const auto recovered = assess_vector(x);
    assert(recovered && recovered->flags == OT_VECTOR_ACTIVE && !vector_limited(*recovered));
    near(recovered->total_n, split->total_n);
    near(recovered->measured_up_n, split->measured_up_n);
    near(recovered->allocated_up_n, 3450.);
    near(recovered->allocated_along_n, 2550.);
    near(recovered->margin_n, 150.);

    x = point(3300.);
    x.limits = ThrustLimits{{1000., 1000., 1000., 7000., 7000., 7000.}};
    const auto capped = assess_vector(x);
    assert(capped && capped->flags == (OT_VECTOR_ACTIVE | OT_VECTOR_SHORT | OT_VECTOR_TOTAL));
    near(capped->max_up_n, 3000.);
    near(capped->min_along_n, 3000.);
    assert(!same_vector_report(*split, *capped));
}

void asynchronous()
{
    // 两个整体端点分别有 3000 N 和 4200 N，中间可低至 2100 N。
    auto x = point(2700.);
    x.proposed_tilt_rad = std::acos(.7);
    const auto forward = assess_vector(x);
    assert(forward && forward->flags == (OT_VECTOR_ACTIVE | OT_VECTOR_HELD));
    near(forward->previous_up_n, 3000.);
    near(forward->proposed_up_n, 2100.);
    near(forward->allowed_up_n, 2700.);
    near(forward->allowed_tilt_rad, std::acos(.9));
    assert(forward->margin_n >= 0.);
    x.previous.tilt_radians.fill(std::acos(.6));
    const auto back = assess_vector(x);
    assert(back && back->flags == (OT_VECTOR_ACTIVE | OT_VECTOR_BACK | OT_VECTOR_SHORT));
    near(back->margin_n, -600.);
    assert(back->allowed_tilt_rad == x.proposed_tilt_rad);
    // A lane with a shortfall accepts a peer that reduces that deficit,
    // but not one which trades support away for more along-track force.
    F11Sense frame{};
    frame.nav.q[0] = 1.;
    F11Actuators proposal{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        frame.feedback.tilt[i] = x.measured.tilt_radians[i];
        proposal.tilt[i] = x.proposed_tilt_rad;
        proposal.thrust[i] = x.allocated_thrust_n[i];
    }
    assert(supports_vector(frame, *back, proposal));
    proposal.thrust[0] += 10.;
    proposal.thrust[5] -= 10.;
    assert(supports_vector(frame, *back, proposal));
    proposal.thrust[0] -= 20.;
    proposal.thrust[5] += 20.;
    assert(!supports_vector(frame, *back, proposal));
    proposal.thrust[0] += 10.;
    proposal.tilt[0] += .001;
    assert(!supports_vector(frame, *back, proposal));
    for (auto& tilt : proposal.tilt)
        tilt = back->previous_tilt_rad + .001;
    assert(!supports_vector(frame, *back, proposal));
}

void reject_invalid()
{
    const auto reject = [](auto damage) {
        auto x = point(2500.);
        damage(x);
        assert(!assess_vector(x));
    };
    reject([](auto& x) { x.floor_fraction = .899; });
    reject([](auto& x) { x.previous.tilt_radians[1] += .01; });
    reject([](auto& x) { x.measured.tilt_radians[1] = -.01; });
    reject([](auto& x) { x.allocated_thrust_n[1] = 799.99; });
    reject([](auto& x) { x.allocated_thrust_n[2] = 1200.01; });
    reject([](auto& x) { x.limits = ThrustLimits::uniform(999.); });
    reject([](auto& x) { x.mass_kg = 0.; });
    reject([](auto& x) { x.wing_fraction = std::numeric_limits<double>::quiet_NaN(); });
    reject([](auto& x) { x.attitude.w = 0.; });
    reject([](auto& x) { x.proposed_tilt_rad = F11_HALF_PI + .001; });
    const auto valid = assess_vector(point(2500.));
    assert(valid && same_vector_report(*valid, *valid));
    auto forged = *valid;
    forged.min_up_n = std::numeric_limits<double>::quiet_NaN();
    assert(!same_vector_report(forged, *valid));
}
} // namespace

int main()
{
    fixed_total();
    asynchronous();
    reject_invalid();
}
