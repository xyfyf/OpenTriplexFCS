// SPDX-License-Identifier: GPL-3.0-or-later
// A single supervised frame. No sleep, hardware driver or vehicle model.
#include "ExampleInputs.hpp"
#include <FlightExecutive.hpp>
#include <cstdio>

using namespace opentriplex;

int main()
{
    // 1. Supply an explicit boot epoch, a common time base and example
    // electrical ratings. Zero-initialized ratings cannot enable output.
    static FlightExecutive executive;
    ExecutiveConfig config{.epoch = 1, .first_frame = 0, .first_release_us = example::tick_us};
    config.power.zones.fill({.continuous_kw = 400.,
                             .peak_kw = 600.,
                             .capacity_kj = 20.,
                             .initial_credit_kj = 10.,
                             .recharge_fraction = .50});
    // Optional preflight check for the planned wing-borne segments.
    config.cruise = CruiseConditions{.density_kg_m3 = 1.225};
    if (!executive.align(example::initial_alignment()))
        return 1;
    if (executive.start(config, example::aircraft, example::local_route(), example::hover()) !=
        Activation::Ready)
        return 2;

    // 2. Check actuator tracking, estimate, control and vote. No thrust or
    // tilt command is available here. The committed filters have not moved.
    const Preparation pending = executive.prepare(example::observation());
    if (!pending.ready())
        return 3;

    // 3. In this example only, fixed data stand in for an outside grant,
    // supply monitor and clock. A ticket alone never grants permission.
    const auto opened = config.first_release_us + FlightExecutive::opens_us;
    const ReleasePermit permit{.ticket = pending.ticket,
                               .issued_us = opened,
                               .authorized = true,
                               .permitted_lanes = 7,
                               .supply = {.available_kw = {600., 600., 600., 600.},
                                          .powered_mask = 15,
                                          .axial_speed_upper_mps = 5.}};
    Publication output{};
    const ReleaseReport report = executive.publish(permit, opened + 100, output);
    if (!report.published())
        return 4;

    // 4. Only this branch may consume the new vector. No device is driven.
    std::printf("frame=%u voters=%u published_us=%u zone0_kW=%.2f first_thrust_N=%.2f\n",
                static_cast<unsigned>(output.ticket.frame), output.flight.voting_mask,
                static_cast<unsigned>(output.time_us), report.power.required_kw[0],
                output.flight.command.thrust_newtons[0]);
    return output.flight.voting_mask == 7 ? 0 : 5;
}
