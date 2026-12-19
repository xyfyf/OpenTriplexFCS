// SPDX-License-Identifier: GPL-3.0-or-later
#include "CruiseReview.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>

using namespace opentriplex;
namespace
{
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr CruiseConditions still{.density_kg_m3 = 1.225, .axial_fraction = 1.};
constexpr double g = 9.80665;

FlightPlan straight()
{
    FlightPlan plan{.count = 2, .cruise_ground_speed_mps = 60., .entry = Entry::Cruise};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4200., .height_m = 12.};
    return plan;
}

void close(double a, double b)
{
    assert(std::abs(a - b) < 1.e-8);
}

void still_air()
{
    auto plan = straight();
    auto review = review_cruise(aircraft, plan, still);
    assert(review.accepted() && review.count == 1 && !review.restricted_legs);
    const auto& line = review.legs[0];
    const double factor = .5 * still.density_kg_m3 * 14. * 1.08 / aircraft.mass_kg;
    close(line.min_ground_mps, std::sqrt(1.18 * g / factor));
    close(line.max_ground_mps, 75.);
    close(line.min_lift_ratio, factor * 60. * 60. / g);
    close(line.peak_tas_mps, 60.);
    plan.cruise_ground_speed_mps = 50.;
    review = review_cruise(aircraft, plan, still);
    assert(review.status == ReviewStatus::Restricted && review.restricted_legs == 1);
    assert(review.legs[0].has(CruiseLimit::LowLift));
    assert(!review.legs[0].has(CruiseLimit::NoSpeedInterval));
    auto thin = still;
    thin.density_kg_m3 = .7;
    thin.axial_fraction = .8;
    review = review_cruise(aircraft, plan, thin);
    assert(review.legs[0].has(CruiseLimit::NoSpeedInterval));
}

void straight_winds()
{
    auto weather = still;
    weather.wind_mps.north = -20.;
    const auto headwind = review_cruise(aircraft, straight(), weather);
    assert(headwind.legs[0].has(CruiseLimit::Airspeed));
    close(headwind.legs[0].max_ground_mps, 57.);
    close(headwind.legs[0].peak_tas_mps, 80.);
    weather.wind_mps.north = 10.;
    const auto following = review_cruise(aircraft, straight(), weather);
    assert(following.legs[0].has(CruiseLimit::LowLift));
    close(following.legs[0].min_horizontal_air_mps, 50.);
    weather.wind_mps = {.east = 23.};
    const auto crosswind = review_cruise(aircraft, straight(), weather);
    assert(crosswind.legs[0].has(CruiseLimit::Drift));
    close(crosswind.legs[0].min_ground_mps, 23. / std::tan(.34));
    close(crosswind.legs[0].max_ground_mps, std::sqrt(77. * 77. - 23. * 23.));
}

void orbit_and_fillet()
{
    for (double hand : {-1., 1.}) {
        auto plan = straight();
        plan.waypoints[0].east_m = plan.waypoints[1].east_m = -3000. * hand;
        plan.final_orbit_radius_m = hand * 3000.;
        auto weather = still;
        weather.wind_mps = {.north = -5.};
        const auto just_inside = review_cruise(aircraft, plan, weather);
        assert(just_inside.accepted());
        assert(just_inside.legs[1].min_lift_ratio > 1.18 &&
               just_inside.legs[1].min_lift_ratio < 1.19);
        weather.wind_mps.north = -7.;
        const auto orbit = review_cruise(aircraft, plan, weather);
        assert(orbit.count == 2 && orbit.legs[0].flags == 0 && orbit.restricted_legs == 2);
        const auto& circle = orbit.legs[1];
        close(circle.max_along_wind_mps, 7.);
        close(circle.min_along_wind_mps, -7.);
        close(circle.turn_accel_mps2, 1.2);
        close(circle.required_ground_for_drift_mps, 7. / std::sin(.34));
        assert(circle.has(CruiseLimit::NoSpeedInterval));
        // A 90-degree fillet must not include winds on the opposite semicircle.
        plan.count = 3;
        plan.final_orbit_radius_m = 0.;
        plan.waypoints[1].turn_radius_m = 3000.;
        plan.waypoints[2] = {.north_m = 4200., .east_m = hand * 3500., .height_m = 12.};
        weather.wind_mps = {.north = 4., .east = hand * 4.};
        const auto bend = review_cruise(aircraft, plan, weather);
        assert(bend.count == 3);
        close(bend.legs[1].min_along_wind_mps, 4.);
        close(bend.legs[1].max_along_wind_mps, std::sqrt(32.));
        close(bend.legs[0].max_along_wind_mps, 4.);
        close(bend.legs[2].max_along_wind_mps, 4.);
        // The worst drift need not be at either tangency point.
        weather.wind_mps = {.north = 12.};
        const auto drift = review_cruise(aircraft, plan, weather);
        close(drift.legs[1].required_ground_for_drift_mps, 12. / std::sin(.34));
    }
}

void climb_and_descent()
{
    auto weather = still;
    weather.wind_mps.down = 3.;
    auto plan = straight();
    plan.waypoints[1].height_m = 32.;
    auto climbing = review_cruise(aircraft, plan, weather);
    const double distance = 4200. - .5 * 60. * (60. / 1.2 + 3.);
    const double slope = 1.875 * 20. / distance;
    close(climbing.legs[0].peak_climb_mps, slope * 60.);
    close(climbing.legs[0].peak_tas_mps, std::hypot(60., 3. + slope * 60.));
    plan.waypoints[0].height_m = 52.;
    auto descending = review_cruise(aircraft, plan, weather);
    close(descending.legs[0].peak_climb_mps, -slope * 60.);
    close(descending.legs[0].peak_tas_mps, std::hypot(60., 3.));
    assert(descending.legs[0].peak_vertical_accel_mps2 > 0.);
}

void invalid()
{
    auto plan = straight();
    auto weather = still;
    weather.wind_mps.down = NAN;
    assert(review_cruise(aircraft, plan, weather).status == ReviewStatus::InvalidConditions);
    weather = still;
    weather.axial_fraction = 1.01;
    assert(review_cruise(aircraft, plan, weather).status == ReviewStatus::InvalidConditions);
    plan.count = OT_MAX_FIXES + 1;
    auto bad = review_cruise(aircraft, plan, still);
    assert(!bad.accepted() && bad.count == 0 && bad.geometry_error == OT_PLAN_INPUT);
    plan = straight();
    plan.final_orbit_radius_m = 200.;
    assert(review_cruise(aircraft, plan, still).geometry_error == OT_PLAN_RADIUS);
}
} // namespace

int main()
{
    still_air();
    straight_winds();
    orbit_and_fillet();
    climb_and_descent();
    invalid();
}
