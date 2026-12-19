// SPDX-License-Identifier: GPL-3.0-or-later
// One fixed observation. No aircraft, scheduler or external dependencies.
#include <WindTriangle.hpp>
#include <modes.h>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    // The geometric limit and the actual 5 ms reference are different.
    constexpr WindRequest request{.wind_north_mps = -20.,
                                  .ground_mps = 60.,
                                  .min_ground_mps = 54.,
                                  .max_ground_mps = 66.,
                                  .min_tas_mps = 52.};
    const auto fit = solve_wind_triangle(request);
    if (!fit.feasible())
        return 1;
    OtModeInput input{.ground = {.vn = 56.,
                                 .wind_n = request.wind_north_mps,
                                 .ground_speed = request.ground_mps,
                                 .lateral_budget = 1.4},
                      .distance_to_gate = 1800.,
                      .established = 1,
                      .min_tas_mps = request.min_tas_mps,
                      .wind_speed_margin_mps = 6.};
    OtSetpoint target{.request = {.frame = 1, .intent = OT_CRUISE, .path = {.kind = OT_LINE}},
                      .phase = OT_ENROUTE,
                      .altitude = 12.,
                      .speed = request.ground_mps};
    OtModeState lane{};
    OtModeReport report{};
    if (!ot_select_modes(&lane, &input, &target, &report))
        return 2;
    std::printf("ground_interval=[%.1f,%.1f] goal=%.1f this_frame=%.7f acceleration=%.3f\n",
                fit.min_ground_mps, fit.max_ground_mps, report.wind.goal_mps, target.speed,
                target.acceleration);
    return report.wind.status == OT_WIND_ADJUSTING && report.wind.goal_mps == fit.ground_mps &&
                   target.speed < request.ground_mps && target.speed > fit.ground_mps
               ? 0
               : 3;
}
