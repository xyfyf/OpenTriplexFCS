// SPDX-License-Identifier: GPL-3.0-or-later
#include "LocalProjection.hpp"
#include "test_fixtures.hpp"
#include <limits>

using namespace fixtures;

namespace
{
void dateline()
{
    NavOrigin origin = datum;
    origin.lon0 = 1799999900;
    origin.alt0_mm = 100000;
    const GeodeticPoint east{25, -1799999900, 112000};
    LocalPoint p{};
    assert(LocalProjection::project(origin, east, p));
    assert(std::abs(p.east_m - 2.2263898) < 1.e-9);
    assert(std::abs(p.north_m - .278298725) < 1.e-9 && p.down_m == -12.);
    GeodeticPoint back{};
    assert(LocalProjection::unproject(origin, p, back));
    assert(back.latitude_e7 == east.latitude_e7 && back.longitude_e7 == east.longitude_e7 &&
           back.altitude_msl_mm == east.altitude_msl_mm);
    origin.lon0 = -1799999900;
    assert(LocalProjection::project(origin, {0, 1799999900, 100000}, p));
    assert(std::abs(p.east_m + 2.2263898) < 1.e-9);
    NavOrigin other = origin;
    origin.lon0 = -1800000000;
    other.lon0 = 1800000000;
    assert(LocalProjection::same_frame(origin, other));
}

void metric_limits()
{
    NavOrigin origin = datum;
    origin.lat0 = 600000000;
    origin.cos_lat = .5f;
    LocalPoint position{};
    // 0.08 degrees of longitude spans about 4.45 km at latitude 60.
    assert(LocalProjection::project(origin, {600000000, 800000, 0}, position));
    assert(std::abs(position.east_m - 4452.7796) < 1.e-8);
    assert(LocalProjection::contains(position));
    auto retained = position.east_m;
    assert(!LocalProjection::project(origin, {600000000, 1000001, 0}, position));
    assert(retained == position.east_m);
    assert(!LocalProjection::project(origin, {600000000, 1800000001, 0}, position));
    assert(LocalProjection::project(origin, {600000000, 950000, 0}, position));
    assert(!LocalProjection::contains(position));
    GeodeticPoint output{.altitude_msl_mm = 11};
    assert(!LocalProjection::unproject(origin, position, output));
    assert(!LocalProjection::unproject(origin, {NAN, 0., 0.}, output));
    origin.alt0_mm = std::numeric_limits<std::int32_t>::max();
    assert(!LocalProjection::unproject(origin, {0., 0., -1.}, output));
    assert(output.altitude_msl_mm == 11);
    origin.cos_lat = 1.f;
    assert(!LocalProjection::valid(origin));
}

void chart_and_alignment()
{
    static FlightComputer computer;
    Alignments alignment_set{};
    alignment_set.fill(alignment());
    alignment_set[2].reference.lon0 = 1;
    assert(!computer.align(alignment_set) && !computer.estimate(0));
    alignment_set[2].reference = datum;
    assert(computer.align(alignment_set));
    FlightPlan route = plan();
    route.waypoints[1].north_m = 5001.;
    FlightController external;
    assert(external.start(aircraft, route, hover(), 0, step) == StartStatus::Ready);
    assert(computer.start(aircraft, route, hover(), 0, step) == StartStatus::InvalidRoute);
    assert(!computer.active() && computer.estimate(0)->now == 0);
    // A full circle can exceed the estimator bounds with both endpoints inside.
    route.waypoints[1].north_m = 3800.;
    route.cruise_ground_speed_mps = 40.;
    route.final_orbit_radius_m = -1500.;
    assert(computer.start(aircraft, route, hover(), 0, step) == StartStatus::InvalidRoute);
    route.waypoints[1].north_m = 3499.;
    assert(computer.start(aircraft, route, hover(), 0, step) == StartStatus::Ready);
    FlightOutput output{};
    auto first = frame(0, step);
    first.lanes[2].sensors.imu.reset();
    assert(computer.update(first, output).accepted() && output.isolated_mask == 4);
    auto displaced = alignment(step);
    displaced.reference.alt0_mm = 1;
    assert(!computer.realign(2, displaced));
    assert(computer.realign(2, alignment(step)));
}

void navigation_across_meridian()
{
    NavigationLane filter{};
    auto start = alignment();
    start.reference.lon0 = 1799999999;
    assert(filter.align(start));
    auto sensors = readings(step, 5);
    sensors.sensors.gnss->lon_e7 = -1799999999;
    LaneSample output{};
    const auto result = filter.update(0, step, sensors, output);
    assert(result.health == NavigationHealth::Ready && result.reason[EKF_GNSS] == EKF_OK);
    assert(output.navigation.position_m.east > 0. && output.navigation.position_m.east < .03);
}
} // namespace

int main()
{
    dateline();
    metric_limits();
    chart_and_alignment();
    navigation_across_meridian();
}
