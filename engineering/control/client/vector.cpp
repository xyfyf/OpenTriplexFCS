// SPDX-License-Identifier: GPL-3.0-or-later
// One measured frame and two analytical force examples. No aircraft model.
#include <FlightController.hpp>
#include <VectorCollective.hpp>
#include <VectorSupport.hpp>
#include <cmath>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    // 1. Enable the six-axis calculation on the actual triplex entry point.
    constexpr Aircraft aircraft{.mass_kg = 2400.};
    constexpr double weight_n = aircraft.mass_kg * F11_G;
    FlightPlan plan{.count = 2,
                    .cruise_ground_speed_mps = 60.,
                    .min_projected_support = example_projected_support};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    Actuators previous{};
    previous.thrust_newtons.fill(weight_n / 6.);
    previous.tilt_radians.fill(.03);
    FlightController controller;
    if (controller.start(aircraft, plan, previous, 0, 0) != StartStatus::Ready)
        return 1;
    SensorFrame sample{};
    sample.thrust_limits = ThrustLimits::uniform(7000.);
    sample.thrust_limits->upper_n[4] = previous.thrust_newtons[4] + 70.;
    for (auto& lane : sample.lanes) {
        lane.qualified = true;
        lane.navigation.position_m.down = -12.;
        lane.air.density_kg_m3 = 1.225;
        lane.measured = previous;
        lane.measured.tilt_radians[1] = .013;
        lane.measured.tilt_radians[4] = .047;
        lane.measured.thrust_newtons[1] += 25.;
        lane.measured.thrust_newtons[4] -= 10.;
    }
    FlightOutput out{};
    if (!controller.update(sample, out).accepted())
        return 2;
    const auto& v = out.thrust_vector;
    std::printf("lanes %u, readback %.2f N, allocated %.2f N, worst %.2f N, margin %.2f N\n",
                out.voting_mask, v.measured_up_n, v.allocated_up_n, v.allowed_up_n, v.margin_n);
    if (out.voting_mask != 7u || !(v.flags & OT_VECTOR_ACTIVE) || !(v.margin_n > 0.))
        return 3;

    // 2. At 10% upward projection, 600 N of support costs 6000 N of axial
    // thrust even when the forward speed loop requests no acceleration.
    CollectiveRequest request{.up_n = 600., .minimum_up_n = 600.};
    request.measured_thrust_n.fill(1000.);
    request.previous_thrust_n.fill(1000.);
    for (double tilt : {0., 1.015, std::acos(.10)}) {
        request.measured_tilt_rad.fill(tilt);
        const auto result = vector_collective(request);
        if (!result || !result->floor_possible || result->preferred_force.up_n < 600. - 1.e-8)
            return 4;
        std::printf("tilt %.4f rad, forward weight %.2f, supported total %.1f to %.1f N\n", tilt,
                    result->forward_weight, result->minimum_supported_n,
                    result->maximum_supported_n);
    }

    // 3. Deliberately extreme split to isolate the asynchronous motion
    // bound. This is a force calculation only, outside the route controller.
    VectorPoint mixed{.mass_kg = aircraft.mass_kg,
                      .wing_fraction = 1. - 2700. / weight_n,
                      .floor_fraction = 1.,
                      .proposed_tilt_rad = std::acos(.7)};
    mixed.measured.tilt_radians = {0., 0., 0., F11_HALF_PI, F11_HALF_PI, F11_HALF_PI};
    mixed.measured.thrust_newtons.fill(1000.);
    mixed.previous.thrust_newtons.fill(1000.);
    mixed.allocated_thrust_n.fill(1000.);
    const auto bound = assess_vector(mixed);
    if (!bound || !(bound->flags & OT_VECTOR_HELD) || bound->margin_n < 0.)
        return 5;
    std::printf("asynchronous minimum %.1f -> %.1f N, common tilt %.4f -> %.4f rad\n",
                bound->proposed_up_n, bound->allowed_up_n, bound->proposed_tilt_rad,
                bound->allowed_tilt_rad);
    return 0;
}
