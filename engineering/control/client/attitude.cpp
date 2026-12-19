// SPDX-License-Identifier: GPL-3.0-or-later
// A new voter takes over the same roll and pitch trajectory.
#include <FlightController.hpp>
#include <cmath>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    FlightPlan plan{.count = 2,
                    .cruise_ground_speed_mps = 60.,
                    .entry = Entry::Cruise,
                    .attitude_limits = {.roll_accel_rad_s2 = 1.2, .pitch_accel_rad_s2 = 1.}};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    Actuators previous{};
    previous.thrust_newtons.fill(740.);
    previous.tilt_radians.fill(F11_HALF_PI);
    previous.surface_radians = {0., 0., .11, .11};
    FlightController controller;
    if (controller.start({.mass_kg = 2400.}, plan, previous, 0, 0) != StartStatus::Ready)
        return 1;

    SensorFrame frame{};
    for (auto& lane : frame.lanes) {
        const double roll = .032, pitch = .13;
        const double cr = std::cos(.5 * roll), sr = std::sin(.5 * roll);
        const double cp = std::cos(.5 * pitch), sp = std::sin(.5 * pitch);
        lane.qualified = true;
        lane.navigation.position_m.down = -12.;
        lane.navigation.velocity_mps.north = 60.;
        lane.navigation.attitude = {cp * cr, cp * sr, sp * cr, -sp * sr};
        lane.air.axial_speed_mps = 60. * std::cos(pitch);
        lane.air.density_kg_m3 = 1.225;
        lane.air.wing_support_fraction = .98;
        lane.measured = previous;
    }

    OtAttitudeHistory last{};
    for (unsigned i = 0; i < 2u; ++i) {
        FlightOutput out{};
        if (!controller.update(frame, out).accepted() || !out.attitude_profile.issued.active)
            return 2;
        const auto& path = out.attitude_profile;
        if (i && (path.origin.roll.angle_rad != last.roll.angle_rad ||
                  path.origin.pitch.angle_rad != last.pitch.angle_rad ||
                  path.origin.roll.rate_rad_s != last.roll.rate_rad_s ||
                  path.origin.pitch.rate_rad_s != last.pitch.rate_rad_s))
            return 3;
        std::printf("frame %u, lane %u, roll %.6f, pitch %.6f rad, rates %+.4f / %+.4f rad/s\n", i,
                    out.selected_lane, out.roll_rad, out.pitch_rad, path.roll_feed_rad_s,
                    path.pitch_feed_rad_s);
        last = path.issued;
        frame.lanes[out.selected_lane].qualified = false;
        ++frame.number;
        frame.release_us += FlightController::period_us;
        for (auto& lane : frame.lanes) {
            lane.frame = frame.number;
            lane.navigation.time_us = lane.air.time_us = lane.readback_time_us = frame.release_us;
        }
    }
    return 0;
}
