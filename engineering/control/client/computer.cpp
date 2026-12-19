// SPDX-License-Identifier: GPL-3.0-or-later
// Minimal consumer of the installed package. These are fixed readings at
// rest, 12 m above a local datum. No transport or vehicle model is needed.
#include "ExampleInputs.hpp"
#include <cstdio>

using namespace opentriplex;

int main()
{
    // 1. Align each navigation lane in the same local reference frame.
    static FlightComputer computer;
    if (!computer.align(example::initial_alignment()))
        return 1;

    // 2. Supply a local route and the last issued actuator command.
    if (computer.start(example::aircraft, example::local_route(), example::hover(), 0,
                       example::tick_us) != StartStatus::Ready)
        return 2;

    // 3. Each read would normally come from a separate acquisition context.
    const MeasurementFrame frame = example::observation();

    // 4. Read accepted commands. See executive.cpp for the supervised path.
    FlightOutput output{};
    const ComputerReport report = computer.update(frame, output);
    if (!report.accepted())
        return 3;
    const auto& air = report.control.air;
    const auto& selected = air.lanes[output.selected_lane];
    std::printf("ready=%u air=%u votes=%u mode=%s first_thrust_N=%.2f force_error_g=%.4f\n",
                report.ready_mask, air.usable_lanes, output.voting_mask, ot_wing_mode(output.mode),
                output.command.thrust_newtons[0], selected.force_residual_g);
    return output.voting_mask == 7 ? 0 : 4;
}
