// SPDX-License-Identifier: GPL-3.0-or-later
// Four independent calculations, no simulated vehicle or hardware.
#include <CorridorProtection.hpp>
#include <Departure.hpp>
#include <FlightController.hpp>
#include <TrackCapture.hpp>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    // 1. Compile a route that leaves room for acceleration before climbing.
    FlightPlan route{.count = 2,
                     .cruise_ground_speed_mps = 60.,
                     .launch = example_launch,
                     .corridor = example_corridor};
    route.waypoints[0].height_m = 20.;
    route.waypoints[1] = {.north_m = 4120., .height_m = 40.};
    OtRoute data{};
    OtPlan plan{};
    if (!route.geometry(data) || ot_plan(&data, &plan) != OT_PLAN_OK)
        return 1;
    std::printf("level departure %.1f m, height change %.1f m, final braking %.1f m\n",
                plan.takeoff_distance, plan.leg[0].climb_end - plan.leg[0].climb_start,
                plan.braking_distance);

    // 2. The aircraft is sinking at 0.9 m/s while still supported.
    // Inspect the pause independently of the outer three-lane voter.
    LaunchPoint point{.frame = 5,
                      .plan_speed_mps = plan.speed,
                      .straight_remaining_m = plan.leg[0].length,
                      .reserve_m = plan.takeoff_distance};
    OtLaunchEvidence reading{.frame = point.frame,
                             .valid = 1,
                             .can_support = 1,
                             .climb_mps = -.9,
                             .combined_fraction = .98};
    OtLaunchState ramp{};
    OtLaunchReport departure{};
    if (!update_departure(plan.launch, point, reading, ramp, departure))
        return 2;
    std::printf("departure paused=%u, sink warning=%u\n",
                unsigned(bool(departure.flags & OT_LAUNCH_PAUSE)),
                unsigned(bool(departure.flags & OT_LAUNCH_SINK)));

    // 3. Halfway up the slope, a new ground speed affects climb rate.
    VerticalPathReport path{};
    const double midpoint = .5 * (plan.leg[0].climb_start + plan.leg[0].climb_end);
    if (!vertical_path(plan.leg[0], midpoint, 62., 1.2, path))
        return 3;
    std::printf("climb %.4f m/s, vertical acceleration %.4f m/s^2, speed ceiling %.1f m/s\n",
                path.climb_mps, path.climb_accel_mps2, path.max_speed_mps);

    // 4. Ground track is closing the right edge of the route corridor.
    const auto guard = assess_track_capture({.error_m = 31.,
                                             .along_mps = 60.,
                                             .across_mps = 3.5,
                                             .lateral_limit_mps2 = 1.4,
                                             .half_width_m = plan.corridor.half_width_m,
                                             .response_s = plan.corridor.response_s});
    std::printf("lateral margin %.3f m, requested correction %.2f m/s^2\n", guard.margin_m,
                guard.lateral_mps2);
    return (departure.flags & OT_LAUNCH_PAUSE) && path.within_limits() &&
                   guard.status == CaptureStatus::Restricted && guard.margin_m < 0.
               ? 0
               : 4;
}
