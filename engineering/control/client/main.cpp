// SPDX-License-Identifier: GPL-3.0-or-later
// A C++20 application using only the installed controller package.
// One input frame, one decision, no aircraft model or device I/O.
#include <FlightController.hpp>
#include <cstdio>

int main()
{
    using namespace opentriplex;

    // 1. Describe the local route. Heights are positive up.
    FlightPlan route{};
    route.count = 3;
    route.cruise_ground_speed_mps = 60.;
    route.waypoints[0] = {.height_m = 12.};
    route.waypoints[1] = {.north_m = 3000., .height_m = 14., .turn_radius_m = 3200.};
    route.waypoints[2] = {.north_m = 6300., .east_m = 1000., .height_m = 12.};

    // 2. Initialize from a known hover publication at a known clock epoch.
    const Aircraft aircraft{.mass_kg = 2400.};
    Actuators previous{};
    previous.thrust_newtons.fill(aircraft.mass_kg * 9.80665 / 6.);
    FlightController controller;
    if (controller.start(aircraft, route, previous, 0, 10000) != StartStatus::Ready)
        return 1;

    // 3. Supply three already qualified measurements. For this example
    //    all three lanes report the same stationary sample.
    SensorFrame input{.number = 0, .release_us = 10000};
    for (auto& lane : input.lanes) {
        lane.qualified = true;
        lane.frame = input.number;
        lane.navigation.time_us = input.release_us;
        lane.navigation.position_m.down = -12.;
        lane.air.time_us = input.release_us;
        lane.air.density_kg_m3 = 1.225;
        lane.readback_time_us = input.release_us;
        lane.measured = previous;
    }

    // 4. Read a command only when the whole frame has been accepted.
    FlightOutput output{};
    const Decision decision = controller.update(input, output);
    if (!decision.accepted())
        return 2;
    std::printf("frame=%u phase=%s mode=%s votes=%u selected=%u\n",
                static_cast<unsigned>(output.frame), ot_leg_phase(output.route_phase),
                ot_wing_mode(output.mode), output.voting_mask, output.selected_lane);
    return output.voting_mask == 7 && output.selected_lane < lane_count ? 0 : 3;
}
