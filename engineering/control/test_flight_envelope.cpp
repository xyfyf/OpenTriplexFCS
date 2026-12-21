// SPDX-License-Identifier: GPL-3.0-or-later
#include "FlightController.hpp"
#include "RateSchedule.hpp"
#include <cassert>
#include <cmath>
#include <limits>

using namespace opentriplex;

namespace
{
constexpr Aircraft aircraft{.mass_kg = 2400.};

FlightPlan plan()
{
    FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60.};
    route.waypoints[0].height_m = 12.;
    route.waypoints[1] = {4500., 0., 12.};
    route.envelope = example_envelope;
    return route;
}

SensorFrame hover()
{
    SensorFrame f{};
    for (auto& s : f.lanes) {
        s.qualified = true;
        s.navigation.position_m.down = -12.;
        s.navigation.specific_force_mps2 = BodyAxes{0., 0., -F11_G};
        s.air.density_kg_m3 = 1.225;
        s.measured.thrust_newtons.fill(aircraft.mass_kg * F11_G / 6.);
        s.hottest_winding_c = 40.;
    }
    return f;
}

void activation()
{
    FlightController c;
    const auto trim = hover().lanes[0].measured;
    auto p = plan();
    assert(p.envelope->admits(aircraft));
    assert(c.start({3000., {.forward = .21}}, p, trim, 0, 0) == StartStatus::InvalidAircraft);
    assert(p.envelope->admits({1600., {.forward = .21}}));
    p.envelope->speed[2].equivalent_axial_mps = 25.;
    assert(c.start(aircraft, p, trim, 0, 0) == StartStatus::InvalidRoute);
    p = plan();
    p.envelope->loading[0].aft_m = std::numeric_limits<double>::quiet_NaN();
    assert(!p.envelope->valid());
    p = plan();
    p.cruise_split = {.2, .37, .45};
    assert(c.start(aircraft, p, trim, 0, 0) == StartStatus::InvalidRoute);
}

void boundaries()
{
    auto f = hover();
    const auto trim = f.lanes[0].measured;
    auto& x = f.lanes[1];
    const auto measure = [&]() { return assess_envelope(example_envelope, aircraft, f, 7u, trim); };
    x.air.axial_speed_mps = 32.5;
    x.measured.tilt_radians.fill(.5);
    const auto r = measure();
    assert(r.allowed() && std::abs(r.lane[1].max_tilt_rad - .975) < 1.e-12);
    assert(r.max_tilt_rad == .55 && std::abs(r.min_tilt_rad - .075) < 1.e-12);
    x.air.density_kg_m3 = .8;
    assert(measure().lane[1].max_tilt_rad < r.lane[1].max_tilt_rad);
    x.air.density_kg_m3 = 1.225;
    x.measured.tilt_radians[4] = 1.;
    assert(measure().reasons & OutsideTilt);
    x.air.axial_speed_mps = 81.;
    assert(measure().reasons & OutsideSpeed);
    x.air.axial_speed_mps = 80.;
    assert(measure().reasons & NoIntersection);
    x = f.lanes[0];
    x.navigation.specific_force_mps2->down = .4 * F11_G;
    assert(measure().reasons & OutsideLoad);
    x.navigation.specific_force_mps2.reset();
    assert(measure().reasons & MissingObservation);
    x = f.lanes[0];
    x.hottest_winding_c.reset();
    assert(measure().reasons & MissingObservation);
    x = f.lanes[0];
    f.thrust_limits = ThrustLimits::uniform(5000.);
    f.thrust_limits->upper_n[1] = 4000.;
    assert(measure().allowed() && measure().constrained_stations == 2u);
}

void rejection_and_retry()
{
    auto f = hover();
    FlightController c;
    FlightOutput out{.frame = 77u};
    auto p = plan();
    p.envelope->speed[0].max_load_g = 1.3;
    assert(c.start(aircraft, p, f.lanes[0].measured, 0, 0) == StartStatus::Ready);
    auto& third = f.lanes[2];
    third.hottest_winding_c = 110.;
    auto decision = c.update(f, out);
    assert(decision.status == FrameStatus::EnvelopeRejected);
    assert(decision.envelope.reasons == ThermalTrip && decision.envelope.limiting_lanes == 4u);
    third.hottest_winding_c = 40.;
    third.navigation.specific_force_mps2->down = -1.31 * F11_G;
    decision = c.update(f, out);
    assert(decision.status == FrameStatus::EnvelopeRejected && (decision.envelope.reasons & OutsideLoad));
    assert(c.expected_frame() == 0u && out.frame == 77u);
    third.navigation.specific_force_mps2->down = -1.25 * F11_G;
    assert(c.update(f, out).accepted() && out.envelope.hold());
    assert(out.command.tilt_radians[0] == 0. && out.envelope.positive_load_g == 1.);
    f.number++;
    f.release_us += FlightController::period_us;
    for (auto& s : f.lanes) {
        s.frame = f.number;
        s.navigation.time_us = s.air.time_us = f.release_us;
    }
    for (auto& s : f.lanes)
        s.hottest_winding_c = 42.; // different value on the same timestamp
    assert(!c.update(f, out).accepted() && c.expected_frame() == 1u);
    for (auto& s : f.lanes)
        s.readback_time_us = f.release_us;
    assert(c.update(f, out).accepted());
}

void command_rejection()
{
    auto f = hover();
    auto p = plan();
    p.envelope->speed[0].max_tilt_rad = 0.;
    auto previous = f.lanes[0].measured;
    previous.tilt_radians.fill(.015);
    FlightController c;
    FlightOutput y{.frame = 12u};
    assert(c.start(aircraft, p, previous, 0, 0) == StartStatus::Ready);
    const auto d = c.update(f, y);
    // Even maximum reverse slew cannot reach this new ceiling in a tick.
    assert(d.status == FrameStatus::EnvelopeRejected && d.envelope.reasons == CommandOutside);
    assert(y.frame == 12u && c.expected_frame() == 0u);
}

void wing_budget()
{
    auto f = hover();
    for (auto& s : f.lanes) {
        s.measured.thrust_newtons.fill(740.);
        s.measured.tilt_radians.fill(F11_HALF_PI);
        s.measured.surface_radians = {0., 0., .11, .11};
        s.navigation.attitude = {std::cos(.065), 0., std::sin(.065), 0.};
        s.navigation.velocity_mps.north = 60.;
        s.air.axial_speed_mps = 60. * std::cos(.13);
        s.air.wing_support_fraction = .98;
    }
    auto p = plan();
    p.entry = Entry::Cruise;
    p.rate_schedule = example_rate_schedule;
    for (auto& row : p.envelope->speed)
        row.max_load_g = 1.105;
    FlightController producer, reviewer;
    for (auto *c : {&producer, &reviewer})
        assert(c->start(aircraft, p, f.lanes[0].measured, 0, 0) == StartStatus::Ready);
    FlightOutput y{};
    for (unsigned k = 0; k < 105u; ++k) {
        f.number = k;
        f.release_us = k * FlightController::period_us;
        for (auto& s : f.lanes) {
            s.frame = k;
            s.readback_time_us = s.navigation.time_us = s.air.time_us = f.release_us;
        }
        if (k == 100u)
            f.lanes[1].hottest_winding_c = 90.;
        if (k == 101u)
            f.lanes[1].hottest_winding_c = 60.;
        if (k == 102u)
            f.lanes[1].readback_time_us -= FlightController::period_us;
        const double previous = y.energy_weight;
        assert(producer.update(f, y).accepted());
        assert(reviewer.confirms_envelope(f, y) && reviewer.confirms_wind(f, y));
        assert(reviewer.confirms_rate(f, y) && y.voting_mask == 7u);
        assert(y.wing.climb_limit_mps2 <= .005 * F11_G + 1.e-10);
        assert(y.wing.lateral_limit_mps2 <= F11_G * std::sqrt(1.005 * 1.005 - 1.) + 1.e-10);
        if (k == 100u) {
            assert(y.envelope.reasons == ThermalCaution && y.envelope.limiting_lanes == 2u);
            assert(y.energy_weight == previous && y.wing.lateral_limit_mps2 == 0.);
            assert(y.wing.climb_limit_mps2 == 0.);
            auto forged = y;
            forged.envelope.lane[1].hottest_winding_c = 85.;
            assert(!reviewer.confirms_envelope(f, forged));
            forged = y;
            forged.wing.lateral_limit_mps2 = .1;
            assert(!reviewer.confirms_envelope(f, forged));
        }
        if (k > 100u && k < 104u) {
            assert(y.envelope.reasons == AwaitingClearance && y.energy_weight == previous);
            assert(y.envelope.clear_samples[1] == (k == 103u ? 2u : 1u));
        }
        if (k == 104u)
            assert(y.energy_weight > previous && y.wing.lateral_limit_mps2 > 0.);
        FlightOutput checked{};
        assert(reviewer.update(f, checked).accepted());
    }
}
} // namespace

int main()
{
    activation();
    boundaries();
    rejection_and_retry();
    command_rejection();
    wing_budget();
}
