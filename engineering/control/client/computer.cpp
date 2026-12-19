// SPDX-License-Identifier: GPL-3.0-or-later
// Minimal consumer of the installed package. These are fixed readings at
// rest, 12 m above a local datum. No transport or vehicle model is needed.
#include <FlightComputer.hpp>
#include <cstdio>

using namespace opentriplex;

namespace
{
constexpr double height_m = 12.;
constexpr float reference_pa = 101325.f;
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr Microseconds tick_us = FlightController::period_us;

LaneObservations at_rest(const Actuators& measured)
{
    LaneObservations lane{};
    auto& readings = lane.sensors;
    readings.imu = ImuData{.a = {0.f, 0.f, -9.80665f}, .temp_c = 25.f, .us = tick_us};
    readings.magnetic = Magnetic{.ut = {22.f, 0.f, 41.f}, .us = tick_us};
    readings.barometer =
        Pressure{.pa = static_cast<float>(reference_pa * (1. - height_m / 8434.5)), .us = tick_us};
    readings.gnss = NavPvt{.tow_ms = 5,
                           .local_us = tick_us,
                           .hacc_mm = 400,
                           .vacc_mm = 700,
                           .msl_mm = 12000,
                           .sv = 10,
                           .fix = 3};
    readings.pitot = PitotReading{Pressure{.pa = 0.f, .us = tick_us}, 1.225};
    lane.feedback = {.qualified = true, .time_us = tick_us, .measured = measured};
    lane.feedback.external_wind_mps = NorthEastDown{};
    return lane;
}
} // namespace

int main()
{
    // 1. Align each navigation lane in the same local reference frame.
    static FlightComputer computer;
    Alignments initial{};
    for (auto& alignment : initial) {
        alignment.reference = {.cos_lat = 1.f, .p0 = reference_pa, .field = {22.f, 0.f, 41.f}};
        alignment.initial.position_m.down = -height_m;
    }
    if (!computer.align(initial))
        return 1;

    // 2. Supply the local route and last approved command.
    FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60.};
    route.waypoints[0].height_m = height_m;
    route.waypoints[1] = {.north_m = 4200., .height_m = height_m};
    Actuators previous{};
    previous.thrust_newtons.fill(aircraft.mass_kg * 9.80665 / 6.);
    if (computer.start(aircraft, route, previous, 0, tick_us) != StartStatus::Ready)
        return 2;

    // 3. Each read would normally come from a separate acquisition context.
    MeasurementFrame frame{.number = 0, .release_us = tick_us};
    for (auto& lane : frame.lanes)
        lane = at_rest(previous);

    // 4. Only an accepted decision authorizes consumption of this frame.
    FlightOutput output{};
    const ComputerReport report = computer.update(frame, output);
    if (!report.accepted())
        return 3;
    std::printf("ready=%u votes=%u mode=%s first_thrust_N=%.2f\n", report.ready_mask,
                output.voting_mask, ot_wing_mode(output.mode), output.command.thrust_newtons[0]);
    return output.voting_mask == 7 ? 0 : 4;
}
