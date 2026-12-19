// SPDX-License-Identifier: GPL-3.0-or-later
// Closed-form checks at individual tangent and turn constraints.
#include "TurnWind.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <numbers>

namespace
{
using namespace opentriplex;
constexpr double pi = std::numbers::pi;
constexpr double g = 9.80665;

void near(double a, double b)
{
    assert(std::abs(a - b) < 1.e-9);
}

TurnWindRequest turn()
{
    return {.wind = {.ground_mps = 60.},
            .radius_m = 5000.,
            .sweep_rad = .7,
            .preview_half_width_m = 90.};
}

// Rebuild the ordinary wind triangle independently at the returned
// limiting tangents. Both ends of the speed interval must work there.
TurnWindSolution feasible(const TurnWindRequest& x, WindStatus expected)
{
    const auto y = solve_turn_wind(x);
    assert(y.status == expected && y.feasible());
    assert(!y.has(WindLimit::NoSpeedInterval));
    assert((expected == WindStatus::Exact) == (y.flags == 0u));
    assert(y.min_ground_mps >= x.wind.min_ground_mps && y.max_ground_mps <= x.wind.max_ground_mps);
    near(y.ground_mps, std::clamp(x.wind.ground_mps, y.min_ground_mps, y.max_ground_mps));
    assert(y.min_tas_mps + 1.e-9 >= y.floor_tas_mps);
    assert(y.max_tas_mps <= x.wind.max_tas_mps + 1.e-9);
    assert(std::abs(y.bank_rad) <= x.max_bank_rad + 1.e-9);
    assert(std::abs(y.lateral_mps2) <= x.max_lateral_mps2 + 1.e-9);
    assert(y.roll_rate_bound_rad_s <= x.max_roll_rate_rad_s + 1.e-9);
    near(y.lateral_mps2, y.ground_mps * y.ground_mps / x.radius_m);
    near(y.bank_rad, std::atan(y.lateral_mps2 / g));
    for (double v : {y.min_ground_mps, y.max_ground_mps}) {
        auto w = x.wind;
        w.ground_mps = v;
        const double bank = std::atan(v * v / (g * x.radius_m));
        const double cosine = std::min(std::cos(bank), std::max(.75, std::cos(x.actual_bank_rad)));
        w.min_tas_mps /= std::sqrt(cosine);
        for (double angle : {x.wind.bearing_rad, y.min_tas_bearing_rad, y.max_tas_bearing_rad,
                             y.crab_limit_bearing_rad}) {
            w.bearing_rad = angle;
            const auto fit = solve_wind_triangle(w);
            assert(fit.feasible());
            near(fit.ground_mps, v);
        }
    }
    return y;
}

void impossible(const TurnWindRequest& x)
{
    const auto y = solve_turn_wind(x);
    assert(y.status == WindStatus::Unreachable && !y.feasible());
    assert(y.has(WindLimit::NoSpeedInterval));
    assert(y.min_ground_mps == 0. && y.max_ground_mps == 0. && y.ground_mps == 0.);
    assert(y.load_factor == 0. && y.bank_rad == 0. && y.floor_tas_mps == 0.);
}

void interior_tailwind_and_load()
{
    auto x = turn();
    x.wind.bearing_rad = -.35;
    x.wind.wind_north_mps = 10.;
    x.wind.min_tas_mps = 50.;
    // Both endpoints allow 60 m/s. At due north the TAS is exactly
    // the level-flight floor, which cannot cover the turn load.
    assert(solve_wind_triangle(x.wind).status == WindStatus::Exact);
    const auto y = feasible(x, WindStatus::Adjusted);
    assert(y.has(WindLimit::LowAirspeed) && y.has(TurnWindLimit::TurnLoad));
    near(y.min_tas_bearing_rad, 0.);
    assert(y.ground_mps > 60.);
    near(y.min_tas_mps, y.ground_mps - 10.);
    near(y.min_tas_mps, y.floor_tas_mps);
    near(y.min_ground_mps, y.ground_mps);
    // A larger measured bank replaces the smaller planned load.
    x.actual_bank_rad = -.4;
    const auto banked = feasible(x, WindStatus::Adjusted);
    near(banked.min_ground_mps, 10. + 50. / std::sqrt(std::cos(.4)));
    x.actual_bank_rad = pi;
    near(feasible(x, WindStatus::Adjusted).min_ground_mps, 10. + 50. / std::sqrt(.75));
}

void headwind_across_south()
{
    for (double hand : {-1., 1.}) {
        auto x = turn();
        x.wind.wind_north_mps = 18.;
        x.wind.bearing_rad = hand * (pi - .5);
        x.radius_m *= hand;
        x.sweep_rad = 1.;
        assert(solve_wind_triangle(x.wind).status == WindStatus::Exact);
        const auto y = feasible(x, WindStatus::Adjusted);
        assert(y.has(WindLimit::HighAirspeed));
        near(y.max_ground_mps, 59.);
        near(y.max_tas_mps, 77.);
        near(std::abs(y.max_tas_bearing_rad), pi);
        // Same starting tangent and angular distance, opposite turn.
        x.radius_m *= -1.;
        const auto away = feasible(x, WindStatus::Exact);
        assert(away.max_ground_mps > 60.);
        near(away.max_tas_bearing_rad, x.wind.bearing_rad);
    }
}

void interior_crab()
{
    for (double hand : {-1., 1.}) {
        auto x = turn();
        x.wind.wind_north_mps = 20.;
        const double peak = .5 * pi - x.wind.max_crab_rad;
        x.wind.bearing_rad = hand * (peak - .25);
        x.wind.ground_mps = 59.;
        x.radius_m *= hand;
        x.sweep_rad = .5;
        // The extremum of the allowed crab inequality is neither a
        // pure crosswind nor one of the two tangent points.
        assert(solve_wind_triangle(x.wind).status == WindStatus::Exact);
        const auto y = feasible(x, WindStatus::Adjusted);
        assert(y.has(WindLimit::Drift));
        near(y.crab_limit_bearing_rad, hand * peak);
        near(y.min_ground_mps, 20. / std::sin(.34));
        x.max_roll_rate_rad_s = .035;
        impossible(x); // Required speed would exceed the roll budget.
    }
}

void roll_and_bank_limits()
{
    auto x = turn();
    x.wind.ground_mps = 74.;
    x.preview_half_width_m = 60.;
    const auto roll = feasible(x, WindStatus::Adjusted);
    assert(roll.has(TurnWindLimit::RollRate) && !roll.has(TurnWindLimit::Lateral));
    near(roll.max_ground_mps, std::cbrt(.12 * g * x.radius_m * 60.));
    near(roll.roll_rate_bound_rad_s, .12);
    x.preview_half_width_m = 90.;
    x.radius_m = -3200.;
    const auto lateral = feasible(x, WindStatus::Adjusted);
    assert(lateral.has(TurnWindLimit::Lateral));
    near(lateral.max_ground_mps, std::sqrt(1.25 * 3200.));
    near(lateral.lateral_mps2, -1.25);
    x.max_bank_rad = .1;
    const auto bank = feasible(x, WindStatus::Adjusted);
    assert(bank.has(TurnWindLimit::Bank));
    near(bank.max_ground_mps, std::sqrt(g * 3200. * std::tan(.1)));
    near(bank.bank_rad, -.1);
}

void singleton_and_full_circle()
{
    auto x = turn();
    x.wind.min_ground_mps = x.wind.max_ground_mps = 60.;
    x.radius_m = 2880.;
    const auto only = feasible(x, WindStatus::Exact);
    near(only.min_ground_mps, only.max_ground_mps);
    near(only.lateral_mps2, 1.25);
    x = turn();
    x.wind.min_tas_mps = 52.;
    x.sweep_rad = 2. * pi;
    const auto calm = feasible(x, WindStatus::Exact);
    // Still-air lower root has a closed form independent of bisection.
    const double ratio = 52. * 52. / (g * x.radius_m);
    near(calm.min_ground_mps, 52. / std::pow(1. - ratio * ratio, .25));
    x.wind.wind_north_mps = 3.;
    x.wind.wind_east_mps = -4.;
    x.wind.bearing_rad = 2.3;
    const auto lap = feasible(x, WindStatus::Exact);
    near(lap.min_tas_mps, 55.);
    near(lap.max_tas_mps, 65.);
    near(lap.max_ground_mps, 72.);
    x.radius_m *= -1.;
    near(feasible(x, WindStatus::Exact).min_ground_mps, lap.min_ground_mps);

    // Each endpoint separately has admissible speeds, yet there is
    // no single one valid in both tailwind and headwind.
    x = turn();
    x.sweep_rad = pi;
    x.wind.wind_north_mps = 14.;
    x.wind.min_tas_mps = 50.;
    assert(solve_wind_triangle(x.wind).feasible());
    auto exit = x.wind;
    exit.bearing_rad = pi;
    assert(solve_wind_triangle(exit).feasible());
    impossible(x);
}

void exit_tangent_and_vertical_wind()
{
    auto x = turn();
    x.sweep_rad = 0.;
    x.wind.bearing_rad = pi / 2.;
    x.wind.wind_north_mps = -12.;
    x.wind.wind_east_mps = 7.;
    x.wind.wind_down_mps = 3.;
    x.wind.climb_mps = 2.;
    x.wind.max_tas_mps = 65.;
    const auto exit = feasible(x, WindStatus::Exact);
    near(exit.max_ground_mps, 7. + std::sqrt(65. * 65. - 13. * 13.));
    near(exit.min_tas_mps, exit.max_tas_mps);
    x.wind.max_crab_rad = 0.;
    impossible(x);
    x.wind.wind_north_mps = 0.;
    feasible(x, WindStatus::Exact);
    x.sweep_rad = .01;
    impossible(x);
    x.wind.max_crab_rad = 1.e-100;
    impossible(x); // No huge or non-finite ground-speed command.
}

void forward_and_zero_authority()
{
    auto x = turn();
    x.sweep_rad = 0.;
    x.wind.wind_north_mps = 30.;
    x.wind.ground_mps = 25.;
    x.wind.min_ground_mps = 0.;
    const auto forward = feasible(x, WindStatus::Adjusted);
    assert(forward.has(WindLimit::Forward) && !forward.has(WindLimit::Drift));
    near(forward.min_ground_mps, 35.);

    x.wind.wind_north_mps = -20.;
    x.wind.ground_mps = .001;
    x.max_roll_rate_rad_s = 0.;
    const auto stopped = feasible(x, WindStatus::Adjusted);
    assert(stopped.has(TurnWindLimit::RollRate));
    assert(stopped.max_ground_mps == 0. && stopped.ground_mps == 0.);
}

void rejected()
{
    auto x = turn();
    x.wind.min_tas_mps = 78.;
    impossible(x);
    x = turn();
    x.max_roll_rate_rad_s = 0.;
    impossible(x);
    x = turn();
    const auto invalid = [&](TurnWindRequest bad) {
        assert(solve_turn_wind(bad).status == WindStatus::Invalid);
    };
    x.sweep_rad = -.01;
    invalid(x);
    x.sweep_rad = 2. * pi + .0001;
    invalid(x);
    x = turn();
    x.radius_m = 49.99;
    invalid(x);
    x.radius_m = NAN;
    invalid(x);
    x = turn();
    x.actual_bank_rad = pi + .001;
    invalid(x);
    x = turn();
    x.preview_half_width_m = 0.;
    invalid(x);
    x = turn();
    x.max_lateral_mps2 = 1.26;
    invalid(x);
    x = turn();
    x.wind.wind_east_mps = NAN;
    invalid(x);
}
} // namespace

int main()
{
    interior_tailwind_and_load();
    headwind_across_south();
    interior_crab();
    roll_and_bank_limits();
    singleton_and_full_circle();
    exit_tangent_and_vertical_wind();
    forward_and_zero_authority();
    rejected();
}
