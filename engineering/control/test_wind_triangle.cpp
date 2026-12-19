// SPDX-License-Identifier: GPL-3.0-or-later
#include "WindTriangle.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numbers>

using namespace opentriplex;

namespace
{
constexpr double pi = std::numbers::pi;

void near(double value, double expected)
{
    assert(std::abs(value - expected) <= 1.e-9);
}

// Independent inverse check: resolve the heading in north/east and add
// wind. The resulting velocity must follow the specified ground bearing.
WindSolution check(const WindRequest& x, WindStatus expected)
{
    const auto y = solve_wind_triangle(x);
    assert(y.status == expected && y.feasible());
    assert((expected == WindStatus::Exact) == (y.flags == 0));
    assert(!y.has(WindLimit::NoSpeedInterval));
    assert(x.min_ground_mps <= y.min_ground_mps && y.max_ground_mps <= x.max_ground_mps);
    assert(y.min_ground_mps <= y.ground_mps && y.ground_mps <= y.max_ground_mps);
    assert(y.tas_mps >= x.min_tas_mps - 1.e-9 && y.tas_mps <= x.max_tas_mps + 1.e-9);
    assert(y.ground_mps - y.along_mps >= x.min_forward_mps - 1.e-9);
    assert(std::abs(y.crab_rad) <= x.max_crab_rad && std::abs(y.heading_rad) <= pi);
    if (expected == WindStatus::Exact)
        assert(y.ground_mps == x.ground_mps);
    near(y.horizontal_air_mps * std::cos(y.heading_rad) + x.wind_north_mps,
         y.ground_mps * std::cos(x.bearing_rad));
    near(y.horizontal_air_mps * std::sin(y.heading_rad) + x.wind_east_mps,
         y.ground_mps * std::sin(x.bearing_rad));
    near(y.vertical_mps - x.wind_down_mps, x.climb_mps);
    near(y.tas_mps, std::hypot(y.horizontal_air_mps, y.vertical_mps));
    return y;
}

void speed_limits()
{
    const auto still = check({.ground_mps = 60., .min_tas_mps = 50.}, WindStatus::Exact);
    near(still.min_ground_mps, 50.);
    near(still.max_ground_mps, 75.);
    near(still.tas_mps, 60.);
    near(still.crab_rad, 0.);

    const auto head = check({.wind_north_mps = -20., .ground_mps = 60.}, WindStatus::Adjusted);
    assert(head.has(WindLimit::HighAirspeed));
    near(head.requested_tas_mps, 80.);
    near(head.ground_mps, 57.);
    near(head.max_ground_mps, 57.);
    near(head.tas_mps, 77.);

    const auto tail =
        check({.wind_north_mps = 15., .ground_mps = 60., .min_tas_mps = 52.}, WindStatus::Adjusted);
    assert(tail.has(WindLimit::LowAirspeed));
    near(tail.requested_tas_mps, 45.);
    near(tail.min_ground_mps, 67.);
    near(tail.ground_mps, 67.);
    near(tail.tas_mps, 52.);

    // The negative forward root is never used for heading.
    const auto reverse = check(
        {.bearing_rad = pi / 4., .wind_north_mps = 30., .wind_east_mps = 30., .ground_mps = 40.},
        WindStatus::Adjusted);
    assert(reverse.has(WindLimit::Forward));
    near(reverse.ground_mps, 30. * std::sqrt(2.) + 5.);
    near(reverse.heading_rad, pi / 4.);

    const auto below = check({.ground_mps = 29.}, WindStatus::Adjusted);
    assert(below.has(WindLimit::LowGround));
    near(below.ground_mps, 40.);
    const auto above = check({.ground_mps = 76.}, WindStatus::Adjusted);
    assert(above.has(WindLimit::HighGround));
    near(above.ground_mps, 75.);
}

void crab_and_climb()
{
    for (double hand : {-1., 1.}) {
        const auto drift =
            check({.wind_east_mps = hand * 23., .ground_mps = 60.}, WindStatus::Adjusted);
        assert(drift.has(WindLimit::Drift));
        near(drift.ground_mps, 23. / std::tan(.34));
        near(drift.max_ground_mps, std::sqrt(77. * 77. - 23. * 23.));
        near(drift.crab_rad, -hand * .34);

        const auto wrap = check(
            {.bearing_rad = hand * (pi - .01), .wind_east_mps = hand * 10., .ground_mps = 60.},
            WindStatus::Exact);
        assert(wrap.heading_rad * hand < 0.);
    }

    // Travelling east. The relative climb and crosswind form a 5-12-13
    // triangle. Neither component can be ignored in the TAS limits.
    WindRequest east{.bearing_rad = pi / 2.,
                     .wind_north_mps = -12.,
                     .wind_east_mps = 7.,
                     .wind_down_mps = 3.,
                     .climb_mps = 2.,
                     .ground_mps = 60.,
                     .min_tas_mps = 50.,
                     .max_tas_mps = 65.};
    const auto climb = check(east, WindStatus::Exact);
    near(climb.along_mps, 7.);
    near(climb.cross_mps, 12.);
    near(climb.vertical_mps, 5.);
    near(climb.min_ground_mps, 7. + std::sqrt(50. * 50. - 169.));
    near(climb.max_ground_mps, 7. + std::sqrt(65. * 65. - 169.));
    east.climb_mps = -3.;
    east.min_tas_mps = 5.;
    const auto descent = check(east, WindStatus::Exact);
    near(descent.vertical_mps, 0.);
    near(descent.max_ground_mps, 7. + std::sqrt(65. * 65. - 144.));
}

void boundary()
{
    // Single solution: both TAS bounds and the crab limit are active.
    WindRequest x{.wind_east_mps = 60. * std::sin(.34),
                  .ground_mps = 60. * std::cos(.34),
                  .min_tas_mps = 60.,
                  .max_tas_mps = 60.};
    const auto one = check(x, WindStatus::Exact);
    near(one.min_ground_mps, one.max_ground_mps);
    near(one.crab_rad, -.34);
    x.ground_mps -= .1;
    const auto low = check(x, WindStatus::Adjusted);
    assert(low.has(WindLimit::LowAirspeed) && low.has(WindLimit::Drift));
    near(low.ground_mps, one.ground_mps);

    const auto aligned =
        check({.bearing_rad = pi, .wind_north_mps = 10., .ground_mps = 60., .max_crab_rad = 0.},
              WindStatus::Exact);
    near(aligned.crab_rad, 0.);
    near(aligned.tas_mps, 70.);
}

void impossible(const WindRequest& x, WindLimit cause)
{
    const auto y = solve_wind_triangle(x);
    assert(y.status == WindStatus::Unreachable && !y.feasible());
    assert(y.has(cause) && y.has(WindLimit::NoSpeedInterval));
    assert(y.ground_mps == 0. && y.tas_mps == 0. && y.heading_rad == 0.);
}

void rejected()
{
    impossible({.wind_east_mps = 30., .ground_mps = 60.}, WindLimit::Drift);
    impossible({.wind_east_mps = .1, .ground_mps = 60., .max_crab_rad = 0.}, WindLimit::Drift);
    impossible({.wind_north_mps = 30., .ground_mps = 60., .min_tas_mps = 51.},
               WindLimit::LowAirspeed);
    impossible({.ground_mps = 60., .min_tas_mps = 89.}, WindLimit::LowAirspeed);
    impossible({.wind_down_mps = 30., .ground_mps = 60., .max_tas_mps = 30.},
               WindLimit::HighAirspeed);
    impossible({.wind_north_mps = -20., .ground_mps = 60., .min_ground_mps = 58.},
               WindLimit::HighAirspeed);

    constexpr auto invalid = WindStatus::Invalid;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    assert(solve_wind_triangle({.bearing_rad = nan}).status == invalid);
    assert(solve_wind_triangle({.wind_down_mps = -30.01}).status == invalid);
    assert(solve_wind_triangle({.climb_mps = 4.01}).status == invalid);
    assert(solve_wind_triangle({.ground_mps = nan}).status == invalid);
    assert(solve_wind_triangle({.max_ground_mps = 39.}).status == invalid);
    assert(solve_wind_triangle({.max_tas_mps = nan}).status == invalid);
    assert(solve_wind_triangle({.max_crab_rad = .35}).status == invalid);
    assert(solve_wind_triangle({.min_forward_mps = 0.}).status == invalid);
}
} // namespace

int main()
{
    speed_limits();
    crab_and_climb();
    boundary();
    rejected();
}
