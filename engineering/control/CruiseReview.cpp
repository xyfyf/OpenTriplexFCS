// SPDX-License-Identifier: GPL-3.0-or-later
// 固定翼航段检查 / Check continuous headings, including turns that
// start and end in light crosswind but pass through a stronger crosswind.
#include "CruiseReview.hpp"
#include "wing_internal.h"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
using namespace wing;

bool valid_inputs(const Aircraft& aircraft, const CruiseConditions& weather) noexcept
{
    const auto& cg = aircraft.center_of_gravity_m;
    const auto& wind = weather.wind_mps;
    return ok(aircraft.mass_kg, 1600., 3000.) && bounded(cg.forward, .35) &&
           bounded(cg.right, .35) && bounded(cg.down, .35) && ok(weather.density_kg_m3, .7, 1.5) &&
           ok(weather.axial_fraction, .70, 1.) && bounded(wind.north, 30.) &&
           bounded(wind.east, 30.) && bounded(wind.down, 30.);
}

struct WindRange {
    double least_along{100.}, greatest_along{-100.}, drift_floor{-100.};
    double horizontal_squared{}, down{};

    void include(double course, const NorthEastDown& wind) noexcept
    {
        const double c = std::cos(course), s = std::sin(course);
        const double along = wind.north * c + wind.east * s;
        const double cross = wind.east * c - wind.north * s;
        least_along = std::min(least_along, along);
        greatest_along = std::max(greatest_along, along);
        // |crab| <= max_crab when the forward component is positive.
        drift_floor = std::max(drift_floor, along + std::abs(cross) / std::tan(max_crab));
    }

    [[nodiscard]] double horizontal_squared_at(double ground, double along) const noexcept
    {
        return std::max(0., ground * ground - 2. * ground * along + horizontal_squared);
    }
};

WindRange wind_range(const OtLeg& leg, const NorthEastDown& wind, bool orbit) noexcept
{
    WindRange range{};
    range.horizontal_squared = wind.north * wind.north + wind.east * wind.east;
    range.down = wind.down;
    range.include(leg.start_course, wind);
    if (leg.path.kind != OT_ORBIT)
        return range;
    range.include(leg.end_course, wind);

    // Along-wind extrema are parallel and antiparallel to the wind.
    // The drift floor is W*(cos d + |sin d|/tan c). Its two interior
    // maxima lie at d = +/-(pi/2 - c). Check only traversed headings.
    const double bearing = std::atan2(wind.east, wind.north);
    const double extremum = half_pi - max_crab;
    const double hand = std::copysign(1., leg.path.radius);
    const double sweep = leg.length / std::abs(leg.path.radius);
    for (double candidate : {bearing, bearing + pi, bearing - extremum, bearing + extremum}) {
        const double distance = hand * wrap(candidate - leg.start_course);
        if (orbit || (distance >= 0. && distance <= sweep))
            range.include(candidate, wind);
    }
    return range;
}

struct Profile {
    double slope{}, vertical_per_speed2{}, curvature{};
};

Profile profile(const OtLeg& leg) noexcept
{
    const double room = leg.climb_end - leg.climb_start;
    const double height = leg.final_h - leg.initial_h;
    // Analytic extrema of the first two derivatives of the quintic
    // height interpolation used by route.cpp. Only slope is signed.
    return {height_slope_peak * height / room,
            height_accel_bound * std::abs(height) / (room * room),
            leg.path.kind == OT_ORBIT ? 1. / std::abs(leg.path.radius) : 0.};
}

double tas_ceiling(const WindRange& wind, double slope) noexcept
{
    // Solve (V-W_along)^2 + W_cross^2 + (slope*V+W_down)^2 <= TAS_max^2
    // for the upper root. For the admitted wind range, V=0 is interior.
    const double a = 1. + slope * slope;
    const double b = wind.least_along - slope * wind.down;
    const double c =
        max_tas_target * max_tas_target - wind.horizontal_squared - wind.down * wind.down;
    return (b + std::sqrt(b * b + a * c)) / a;
}

double upper_speed(const WindRange& wind, const Profile& path) noexcept
{
    // Peak airspeed in the vertical profile is attained at either zero
    // climb or peak signed climb. Account for updrafts and downdrafts.
    double high = std::min({75., tas_ceiling(wind, 0.), tas_ceiling(wind, path.slope)});
    if (path.curvature > 0.)
        high = std::min(high, std::sqrt(planned_turn_limit / path.curvature));
    if (path.slope != 0.)
        high = std::min(high, 2. / std::abs(path.slope));
    if (path.vertical_per_speed2 > 0.)
        high = std::min(high, std::sqrt(.5 / path.vertical_per_speed2));
    return high;
}

struct LiftCheck {
    const WindRange& wind;
    const Profile& path;
    double coefficient;

    [[nodiscard]] double ratio(double speed) const noexcept
    {
        const double square = speed * speed;
        const double required =
            std::hypot(g + path.vertical_per_speed2 * square, path.curvature * square);
        const double air2 = wind.horizontal_squared_at(speed, wind.greatest_along);
        return coefficient * air2 / required;
    }
};

void restrict(LegReview& result, CruiseLimit limit) noexcept
{
    result.flags |= static_cast<unsigned>(limit);
}

void speed_interval(const WindRange& wind, const Profile& path, const LiftCheck& lift,
                    LegReview& result) noexcept
{
    const double low = std::max({40., wind.greatest_along + 5., wind.drift_floor});
    const double high = upper_speed(wind, path);
    if (low > high || lift.ratio(high) < acquisition_margin) {
        restrict(result, CruiseLimit::NoSpeedInterval);
        return;
    }
    result.max_ground_mps = high;
    if (lift.ratio(low) >= acquisition_margin) {
        result.min_ground_mps = low;
        return;
    }
    // The lift ratio increases across this interval. After the drift
    // check, d(log airspeed^2)/dV >= 2*cos(.34)^2/(75+sqrt(1800)).
    // The 0.5 vertical and 1.25 turn caps bound d(log load)/dV below
    // 0.004. Retain the feasible side of the bracket on every iteration.
    double lower = low, upper = high;
    for (unsigned step = 0; step < 42; ++step) {
        const double mid = .5 * (lower + upper);
        if (lift.ratio(mid) >= acquisition_margin)
            upper = mid;
        else
            lower = mid;
    }
    result.min_ground_mps = upper;
}

LegReview check_leg(const OtPlan& plan, unsigned index, const CruiseConditions& weather,
                    double mass) noexcept
{
    const OtLeg& leg = plan.leg[index];
    const bool orbit = index + 1 == plan.count && plan.loiter_radius != 0.;
    const auto path = profile(leg);
    const auto wind = wind_range(leg, weather.wind_mps, orbit);
    const auto v = plan.speed;
    const double axial = weather.axial_fraction;
    const LiftCheck lift{wind, path,
                         .5 * weather.density_kg_m3 * area * cl_limit * axial * axial / mass};
    LegReview result{};
    result.min_along_wind_mps = wind.least_along;
    result.max_along_wind_mps = wind.greatest_along;
    result.min_horizontal_air_mps = std::sqrt(wind.horizontal_squared_at(v, wind.greatest_along));
    result.peak_climb_mps = path.slope * v;
    const double peak_vertical =
        std::max(std::abs(wind.down), std::abs(wind.down + result.peak_climb_mps));
    result.peak_tas_mps =
        std::sqrt(wind.horizontal_squared_at(v, wind.least_along) + peak_vertical * peak_vertical);
    result.peak_vertical_accel_mps2 = path.vertical_per_speed2 * v * v;
    result.turn_accel_mps2 = path.curvature * v * v;
    result.min_lift_ratio = lift.ratio(v);
    result.required_ground_for_drift_mps = wind.drift_floor;

    if (result.min_lift_ratio < acquisition_margin)
        restrict(result, CruiseLimit::LowLift);
    if (result.peak_tas_mps > max_tas_target)
        restrict(result, CruiseLimit::Airspeed);
    if (v < wind.drift_floor)
        restrict(result, CruiseLimit::Drift);
    if (v - wind.greatest_along < 5.)
        restrict(result, CruiseLimit::ReverseFlow);
    speed_interval(wind, path, lift, result);
    return result;
}
} // namespace

CruiseReview review_cruise(const Aircraft& aircraft, const FlightPlan& route,
                           const CruiseConditions& conditions) noexcept
{
    if (!valid_inputs(aircraft, conditions))
        return {.status = ReviewStatus::InvalidConditions};
    OtRoute geometry{};
    OtPlan plan{};
    const unsigned error =
        route.geometry(geometry) ? ot_plan(&geometry, &plan) : unsigned(OT_PLAN_INPUT);
    if (error != OT_PLAN_OK)
        return {.status = ReviewStatus::InvalidGeometry, .geometry_error = error};

    CruiseReview result{.status = ReviewStatus::WithinLimits, .count = plan.count};
    for (unsigned i = 0; i < plan.count; ++i) {
        result.legs[i] = check_leg(plan, i, conditions, aircraft.mass_kg);
        if (result.legs[i].flags)
            result.restricted_legs |= 1u << i;
    }
    if (result.restricted_legs)
        result.status = ReviewStatus::Restricted;
    return result;
}
} // namespace opentriplex
