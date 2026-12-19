// SPDX-License-Identifier: GPL-3.0-or-later
// A single supervised frame. No sleep, hardware driver or vehicle model.
#include "ExampleExecutive.hpp"
#include <FinalApproach.hpp>
#include <cstdio>

using namespace opentriplex;

int main()
{
    // 1. Supply an explicit boot epoch, a common time base and example
    // electrical ratings. Zero-initialized ratings cannot enable output.
    static FlightExecutive executive;
    const auto config = example::configuration();
    // Start at 12 m airborne. Hold until commanded to climb to the
    // 18 m departure fix. The optional arrival ends in a 4 m hover.
    auto route = example::local_route();
    route.approach = example_approach;
    route.wind_speed_margin_mps = 4.;
    route.waypoints[0].height_m = 18.;
    route.rotor.departure = HoverDeparture{.initial_height_m = 12.};
    route.rotor.arrival =
        HoverArrival{.surface_height_m = 2., .final_clearance_m = 4., .escape_height_m = 20.};
    if (!executive.align(example::initial_alignment()))
        return 1;
    if (executive.start(config, example::aircraft, route, example::hover()) != Activation::Ready)
        return 2;

    // 2. Check actuator tracking, estimate, control and vote. No thrust or
    // tilt command is available here. The committed filters have not moved.
    MeasurementFrame frame = example::observation();
    frame.rotor = {.issued_frame = frame.number, .action = RotorAction::Hold};
    const Preparation pending = executive.prepare(frame);
    if (!pending.ready())
        return 3;

    // 3. In this example only, fixed data stand in for an outside grant,
    // supply monitor and clock. A ticket alone never grants permission.
    const auto opened = config.first_release_us + FlightExecutive::opens_us;
    const auto permit = example::permit(pending.ticket, opened);
    Publication output{};
    const ReleaseReport report = executive.publish(permit, opened + 100, output);
    if (!report.published())
        return 4;

    // 4. Only this branch may consume the new vector. No device is driven.
    std::printf("frame=%u voters=%u published_us=%u zone0_kW=%.2f first_thrust_N=%.2f\n",
                static_cast<unsigned>(output.ticket.frame), output.flight.voting_mask,
                static_cast<unsigned>(output.time_us), report.power.required_kw[0],
                output.flight.command.thrust_newtons[0]);
    std::printf("procedure=%s height_m=%.2f forward_speed_mps=%.2f\n",
                rotor_phase_name(output.flight.rotor.phase), output.flight.target_height_m,
                output.flight.target_ground_speed_mps);
    return output.flight.voting_mask == 7 && output.flight.rotor.phase == RotorPhase::DepartureHold
               ? 0
               : 5;
}
