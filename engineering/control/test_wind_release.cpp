// SPDX-License-Identifier: GPL-3.0-or-later
// Three independent wind histories, identical fixed actuator measurements.
// No motion model. The reviewing controller is always one accepted frame behind.
#include "FlightController.hpp"
#include "WindResponse.hpp"
#include "WindTrend.hpp"
#include "WindVote.hpp"
#include "wing_internal.h"
#include "ProtectionVote.hpp"
#include <cassert>
#include <cmath>

namespace
{
using namespace opentriplex;
constexpr double pitch = .13;
constexpr unsigned start = UINT32_MAX - 1700000u;
constexpr unsigned warmup = 380u;
struct Ballot {
    FlightController producer, reviewer;
    SensorFrame sensors{.release_us = start};
    FlightOutput output{};

    explicit Ballot(double speed = 60.)
    {
        FlightPlan route{.count = 2, .cruise_ground_speed_mps = speed, .entry = Entry::Cruise};
        route.waypoints[0].height_m = 12.;
        route.waypoints[1] = {6000., 0., 12.};
        Actuators previous{};
        previous.tilt_radians.fill(F11_HALF_PI);
        previous.thrust_newtons.fill(740.);
        previous.surface_radians = {0., 0., .11, .11};
        for (auto *c : {&producer, &reviewer})
            assert(c->start({.mass_kg = 2400.}, route, previous, 0, start) == StartStatus::Ready);
        for (auto& lane : sensors.lanes) {
            lane.qualified = true;
            lane.navigation.position_m.down = -12.;
            lane.navigation.velocity_mps.north = speed;
            lane.navigation.attitude = {std::cos(.5 * pitch), 0., std::sin(.5 * pitch), 0.};
            lane.air.axial_speed_mps = speed * std::cos(pitch);
            lane.air.density_kg_m3 = 1.225;
            lane.air.wing_support_fraction = .98;
            lane.measured = previous;
        }
    }

    // Supply exact readings every 50 ms, approaching zero so all three
    // instantaneous wind vectors are identical on the deciding frame.
    void input(double third, bool stamped = true, double first = 1.)
    {
        const unsigned i = sensors.number;
        for (unsigned j = 0; j < lane_count; ++j) {
            auto& lane = sensors.lanes[j];
            lane.frame = i;
            lane.navigation.time_us = lane.air.time_us = lane.readback_time_us = sensors.release_us;
            if (i < warmup)
                continue;
            const unsigned sample = (i - warmup) / 10u * 10u;
            const double time = (double(sample) - 60.) * .005;
            lane.air.wind_mps = {.north = 1.2 * time, .east = (j == 2 ? third : first) * time};
            if (j != 2 || stamped)
                lane.air.wind_time_us = start + (warmup + sample) * FlightController::period_us;
        }
    }
    void issue()
    {
        assert(producer.update(sensors, output).accepted());
        assert(reviewer.confirms_wind(sensors, output) && reviewer.confirms_slip(sensors, output));
        assert(output.wing.within_limits());
    }
    void commit()
    {
        FlightOutput copy{};
        assert(reviewer.update(sensors, copy).accepted());
        assert(copy.selected_lane == output.selected_lane &&
               wing::same_wind_response(copy.wing.wind_response, output.wing.wind_response));
        ++sensors.number;
        sensors.release_us += FlightController::period_us;
    }
    void ready(double third = 1., bool stamped = true, double first = 1.)
    {
        for (unsigned i = 0; i < warmup + 60u; ++i) {
            input(third, stamped, first);
            issue();
            assert(!(output.wing.wind_response.trend.flags & OT_WIND_TREND_ACTIVE));
            assert(output.wing.wind_response.correction_rad_s == 0.);
            commit();
        }
        assert(output.mode == OT_WING && output.heading_weight > .9);
        input(third, stamped, first);
    }
};

void review()
{
    Ballot b;
    b.ready();
    b.issue();
    const auto& y = b.output;
    const auto& r = y.wing.wind_response;
    assert(y.voting_mask == 7u && r.trend.samples == 7u && r.trend.span_us == 300000u);
    assert(r.trend.flags == OT_WIND_TREND_ACTIVE);
    assert(std::abs(r.axial_rate_mps2 + 1.2 * std::cos(pitch)) < 1.e-12);
    assert(r.correction_rad_s < 0. && r.forecast_rate_mps2 == r.axial_rate_mps2);
    assert(y.wing.forecast_lift_ratio < y.wing.lift_ratio);
    const auto reject = [&](auto edit) {
        auto forged = y;
        edit(forged.wing);
        assert(!b.reviewer.confirms_wind(b.sensors, forged));
    };
    reject([](auto& w) { w.wind_response.trend.samples--; });
    reject([](auto& w) { w.wind_response.trend.age_us++; });
    reject([](auto& w) { w.wind_response.trend.rate_mps2[1] += .01; });
    reject([](auto& w) { w.wind_response.axial_rate_mps2 += .01; });
    reject([](auto& w) { w.wind_response.gust_reserve_mps += .01; });
    reject([](auto& w) { w.wind_response.tas_axial_rate_mps2 += .01; });
    reject([](auto& w) { w.wind_response.requested_yaw_rad_s = 0.; });
    reject([](auto& w) {
        w.wind_response.correction_rad_s *= 2.;
        w.slip.base_rad_s *= 2.;
    });
    reject([](auto& w) { w.forecast_axial_mps += .01; });
    reject([](auto& w) { w.forecast_lift_ratio = w.lift_ratio; });
    reject([](auto& w) { w.climb_limit_mps2 -= .01; });
    auto missing = b.sensors;
    missing.lanes[y.selected_lane].air.wind_time_us.reset();
    assert(!b.reviewer.confirms_wind(missing, y));
    missing = b.sensors;
    missing.lanes[(y.selected_lane + 1u) % 3u].air.wind_time_us.reset();
    assert(!b.reviewer.confirms_wind(missing, y));
    b.commit();

    // A failed epoch cannot age the accepted wind window or start a new one.
    b.input(1.);
    auto damaged = b.sensors;
    for (auto& lane : damaged.lanes)
        lane.air.wind_mps.east += .03;
    const auto last = b.output;
    assert(!b.producer.update(damaged, b.output).accepted());
    assert(b.producer.expected_frame() == b.sensors.number && last.frame == b.output.frame);
    b.issue();
    assert(b.output.wing.wind_response.trend.flags & OT_WIND_TREND_REPEAT);
    assert(std::abs(b.output.wing.wind_response.correction_rad_s) >
           std::abs(last.wing.wind_response.correction_rad_s));
}

void gust_consensus()
{
    Ballot b(56.);
    for (unsigned i = 0; i <= warmup + 60u; ++i) {
        b.input(0., true, 0.);
        for (auto& lane : b.sensors.lanes)
            lane.air.wind_mps.north *= 4. / 1.2;
        b.issue();
        if (i < warmup + 60u) {
            assert(b.output.wing.wind_response.gust_reserve_mps == 0.);
            b.commit();
        }
    }
    assert(b.output.mode == OT_WING && b.output.voting_mask == 7u);
    assert(b.output.wing.wind_response.gust_reserve_mps > 1.);
    assert(b.reviewer.confirms_climb(b.sensors, b.output));
    auto forged = b.output;
    forged.wing.wind_response.gust_reserve_mps = 0.;
    assert(!b.reviewer.confirms_wind(b.sensors, forged));
}

void outlier()
{
    Ballot b;
    b.ready(-1.);
    b.issue();
    assert(b.output.voting_mask == 3u && b.output.selected_lane < 2u);
    assert(b.output.wing.wind_response.correction_rad_s < 0.);
    auto forged = b.output;
    forged.voting_mask = 7u;
    forged.isolated_mask = 0u;
    assert(!b.reviewer.confirms_wind(b.sensors, forged));
}

void opposite_but_close()
{
    // The vector difference is only 0.4 m/s^2, inside the 0.75 band.
    // A close fit alone cannot authorize steering in the opposite direction.
    Ballot b;
    b.ready(-.2, true, .2);
    b.issue();
    assert(b.output.voting_mask == 3u);
    auto forged = b.output;
    forged.voting_mask = forged.feedback.tracking_mask = 7u;
    forged.isolated_mask = 0u;
    forged.feedback.lane[2].wind = forged.feedback.lane[0].wind;
    assert(!b.reviewer.confirms_wind(b.sensors, forged));
    auto& witness = forged.feedback.lane[2].wind;
    witness.correction_rad_s = -witness.correction_rad_s;
    witness.requested_yaw_rad_s = -witness.requested_yaw_rad_s;
    assert(!b.reviewer.confirms_wind(b.sensors, forged));
}

void heading()
{
    Ballot b;
    b.ready();
    b.sensors.selection = {.issued_frame = b.sensors.number, .lateral = LateralMode::Heading};
    b.issue();
    assert(b.output.selected_axes & OT_LATERAL);
    const auto& w = b.output.wing.wind_response;
    assert(w.trend.flags & OT_WIND_TREND_ACTIVE);
    assert(w.correction_rad_s == 0. && w.axial_rate_mps2 < 0.);
}

void missing_clock()
{
    Ballot b;
    b.ready(1., false);
    b.issue();
    assert(b.output.voting_mask == 3u && b.output.selected_lane < 2u);
    assert(b.output.wing.wind_response.correction_rad_s < 0.);
}

void protection()
{
    OtWingCommand a{}, b{};
    b.wind_response.trend.flags = OT_WIND_TREND_ACTIVE;
    b.wind_response.forecast_rate_mps2 = -1.;
    b.load.climb_limit_mps2 = .20;
    b.lateral_limit = .50;
    b.blend = b.lateral_blend = 1.;
    a.vertical_accel = .20;
    a.track.lateral = -.50;
    assert(wing::respects_guards(a, b));
    a.vertical_accel = .21;
    assert(!wing::respects_guards(a, b));
    a.vertical_accel = .20;
    a.track.lateral = -.51;
    assert(!wing::respects_guards(a, b));
    a.track.lateral = .5;
    b.flags = OT_LIFT_FORECAST;
    assert(!wing::respects_guards(a, b));
    a.flags = b.flags;
    assert(wing::respects_guards(a, b));
    b.wind_response.correction_rad_s = -.0003;
    assert(!wing::respects_guards(b, a));
    a.wind_response.trend.flags = OT_WIND_TREND_ACTIVE;
    a.wind_response.requested_yaw_rad_s = -.009;
    a.wind_response.correction_rad_s = -.0002;
    assert(!wing::respects_guards(b, a));
    a.wind_response.correction_rad_s = -.0003;
    assert(wing::respects_guards(b, a));
}

// Two lanes can agree on the warning bit while disagreeing on the
// climb and bank that the forecast still permits. Test both boundaries.
void peer_budget()
{
    OtWing prior{.frame = 59u,
                 .started = 1u,
                 .mode = OT_WING,
                 .blend = 1.,
                 .lateral_blend = 1.,
                 .heading_blend = 1.,
                 .tas = 53.};
    for (unsigned i = 0; i < 6u; ++i) {
        const double wind[3] = {.6 * (double(i) - 6.) * .05, 0., 0.};
        OtWindTrend trend{};
        assert(wind_trend(prior.wind_history, {1u, i * 50000u, i * 50000u}, wind, false, trend));
    }
    F11Sense m{};
    m.nav.q[0] = 1.;
    m.nav.v[0] = m.speed = 53.;
    m.mass = 2400.;
    m.density = 1.225;
    m.wind_stamp = {1u, 300000u, 300000u};
    OtWingLoad load{};
    load.available_mps2 = 52.55 * 52.55 * (.5 * m.density * 14. * 1.08 / m.mass) / 1.08;
    load.vertical_mps2 = F11_G;
    const double lateral = wing::lift_limited_turn(load, 1.4, 1.);
    F11WindWitness w{.valid = 1,
                     .mode = OT_WING,
                     .blend = 1.,
                     .lateral_blend = 1.,
                     .heading_blend = 1.,
                     .lateral_limit_mps2 = lateral};
    FlightOutput proposed{.frame = 60u, .mode = OT_WING};
    const auto permits = [&]() { return review_wind_vote(m, prior, w, proposed, false, false); };
    proposed.wing.vertical_accel_mps2 = .05;
    proposed.wing.lateral_mps2 = lateral;
    assert(permits());
    proposed.wing.vertical_accel_mps2 = .10;
    assert(!permits());
    proposed.wing.vertical_accel_mps2 = 0.;
    proposed.wing.lateral_mps2 = -lateral - .001;
    assert(!permits());
}
} // namespace
int main()
{
    review();
    gust_consensus();
    outlier();
    opposite_but_close();
    heading();
    missing_clock();
    protection();
    peer_budget();
}
