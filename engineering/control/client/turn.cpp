// SPDX-License-Identifier: GPL-3.0-or-later
// Three direct calls for one fixed-wing approach. No vehicle model or clock.
#include <FlightController.hpp>
#include <RollBudget.hpp>
#include <SpeedChange.hpp>
#include <TurnSchedule.hpp>
#include <cmath>
#include <cstdio>

int main()
{
    using namespace opentriplex;

    // 1. Fly north, turn right onto an easterly line, then stop.
    FlightPlan mission{.count = 3,
                       .cruise_ground_speed_mps = 60.,
                       .entry = Entry::Cruise,
                       .wind_speed_margin_mps = 8.};
    mission.waypoints[0] = {0., -4000., 12.};
    mission.waypoints[1] = {6200., -4000., 12., 3600.};
    mission.waypoints[2] = {6200., 4800., 12.};
    OtRoute route{};
    OtPlan plan{};
    if (!mission.geometry(route) || ot_plan(&route, &plan) != OT_PLAN_OK)
        return 1;

    // 2. With wind blowing west the exit imposes a 57 m/s ground cap.
    // The next 5 ms command must respect jerk, even with 650 m available.
    TurnObservation entry{.progress_m = plan.leg[0].length - 650.,
                          .along_mps = 60.,
                          .wind_east_mps = -20.,
                          .level_tas_floor_mps = 52.,
                          .previous_mps = 60.,
                          .authorized = true};
    const auto turn = schedule_turns(plan, entry);
    if (!turn || turn_blocked(*turn) || !(turn->flags & OT_TURN_ACTIVE))
        return 2;
    const auto motion =
        speed_change(entry.previous_mps, entry.previous_acceleration_mps2, turn->goal_mps);
    if (!motion || std::abs(turn->goal_mps - 57.) > 1.e-8 || !(turn->speed_mps > turn->goal_mps))
        return 3;
    std::printf("turn goal %.3f m/s, nominal motion %.2f m in %.2f s, reserve %.2f m\n",
                turn->goal_mps, motion->distance_m, motion->duration_s, turn->required_m);
    std::printf("next reference %.7f m/s, acceleration %.3f m/s^2\n", turn->speed_mps,
                turn->acceleration_mps2);

    // 3. Both endpoints accept 60 m/s. The middle of the arc does not.
    entry.wind_north_mps = entry.wind_east_mps = -14.;
    const auto diagonal = schedule_turns(plan, entry);
    if (!diagonal || turn_blocked(*diagonal) ||
        std::abs(diagonal->max_ground_mps - (77. - std::hypot(14., 14.))) > 1.e-8)
        return 4;
    std::printf("diagonal wind, whole-arc cap %.3f m/s\n", diagonal->max_ground_mps);

    // 4. A separate right-edge check includes time to acquire left bank.
    const TrackCaptureInput track{.error_m = 30.,
                                  .along_mps = 60.,
                                  .across_mps = 4.,
                                  .lateral_limit_mps2 = 1.,
                                  .half_width_m = 40.,
                                  .response_s = .5};
    const auto roll = assess_roll_budget(track, {});
    std::printf("bank acquisition %.3f s, remaining lateral margin %.3f m\n", roll.establish_s,
                roll.capture.margin_m);
    return roll.capture.restricted() && roll.capture.margin_m < 0. ? 0 : 5;
}
