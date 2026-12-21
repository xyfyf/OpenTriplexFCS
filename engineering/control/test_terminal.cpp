// SPDX-License-Identifier: GPL-3.0-or-later
#include "TerminalRecovery.hpp"
#include "RecoveryGuard.hpp"
#include "FlightCodec.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
using namespace opentriplex;

SensorFrame sample(unsigned k = 0)
{
    SensorFrame x{.number=k, .release_us=k*5000u};
    for (auto& s : x.lanes) {
        s.qualified = true;
        s.frame = k;
        s.navigation.time_us = s.air.time_us = s.readback_time_us = x.release_us;
        s.air.wind_time_us = x.release_us;
        s.navigation.position_m.down = -45.;
        s.navigation.clearance = GroundClearance{x.release_us, 45.};
        s.navigation.velocity_mps.north = 60.;
        s.navigation.attitude = {std::cos(.045), 0., std::sin(.045), 0.};
        s.navigation.specific_force_mps2 = BodyAxes{0.,0.,-F11_G};
        s.measured.thrust_newtons.fill(670.);
        s.measured.tilt_radians.fill(F11_HALF_PI);
        s.measured.surface_radians = {0.,0.,.08,.08};
        s.hottest_winding_c = 45.;
        s.air.axial_speed_mps = 60.*std::cos(.09);
        s.air.density_kg_m3 = 1.225;
        s.air.wing_support_fraction = .98;
    }
    return x;
}

void disturbances()
{
    auto x = sample();
    IndependentThrust ref{0,0,x.lanes[0].measured.thrust_newtons};
    assert(screen_recovery(x,ref).usable == 7u);
    x.lanes[2].navigation.position_m.down += .6;
    assert(screen_recovery(x,ref).usable == 3u);
    for (auto& s : x.lanes)
        s.navigation.position_m.down = -44.;
    assert(screen_recovery(x,ref).status == GuardStatus::CommonDisagreement);
    for (auto& s : x.lanes)
        s.navigation.clearance->vertical_m = 44.;
    assert(screen_recovery(x,ref).accepted()); // coherent common error is unobservable
    x = sample();
    x.lanes[0].navigation.position_m.down -= .2;
    x.lanes[2].navigation.position_m.down += .2;
    assert(screen_recovery(x,ref).status == GuardStatus::Ambiguous);
    x = sample();
    auto last = x.lanes[0].measured;
    FaultIsolation unguarded;
    assert(unguarded.start(0,0));
    for (unsigned k = 0; k < 4; ++k) {
        x = sample(k);
        ref = {k,x.release_us,last.thrust_newtons};
        if (k) {
            for (auto& s : x.lanes)
                s.measured.thrust_newtons[0] = 0.;
            const auto report = screen_recovery(x,ref);
            assert(report.status == GuardStatus::CommonDisagreement && report.suspect_stations == 1u);
        }
        const auto f = unguarded.inspect(x,last);
        if (k == 3u)
            assert(f.motor_off == 1u); // baseline false positive
    }
    for (unsigned seed = 1; seed <= 16; ++seed) {
        FaultIsolation detector;
        assert(detector.start(0,0));
        unsigned state = seed;
        for (unsigned k = 0; k < 500; ++k) {
            auto y = sample(k);
            for (auto& s : y.lanes)
                for (auto& t : s.measured.thrust_newtons) {
                    state = 1664525u*state+1013904223u;
                    t += 12.*(double(state>>8)/16777216.-.5);
                }
            if (k == 200u || k == 201u)
                for (auto& s : y.lanes)
                    s.measured.thrust_newtons[2] = 0.;
            const auto f = detector.inspect(y,last);
            assert(f.state != IsolationState::Invalid && !f.confirmed_axes);
        }
    }
    // All 15 simultaneous pairs, with an independent observation agreeing
    // that the drop is physical. No single-motor declaration is allowed.
    for (unsigned j = 0; j < 6; ++j)
        for (unsigned l = j+1; l < 6; ++l) {
            FaultIsolation detector;
            DriftGuard guard;
            assert(detector.start(0,0));
            for (unsigned k = 0; k <= 3; ++k) {
                auto y = sample(k);
                if (k)
                    for (auto& s : y.lanes)
                        s.measured.thrust_newtons[j] = s.measured.thrust_newtons[l] = 0.;
                const IndependentThrust independent{k,y.release_us,y.lanes[0].measured.thrust_newtons};
                auto stale = independent;
                ++stale.frame;
                assert(!guard.inspect(y,stale).accepted());
                assert(guard.inspect(y,independent).usable == 7u);
                assert(!guard.inspect(y,independent).accepted());
                const auto f = detector.inspect(y,last);
                assert(!f.motor_off && f.state != IsolationState::Invalid);
                if (k == 3u)
                    assert(f.state == IsolationState::Ambiguous &&
                           f.confirmed_axes == ((1u << j) | (1u << l)));
            }
        }
}
ThermalReport resources()
{
    ThermalNetwork model;
    ThermalState s{.battery_c=30., .remaining_kwh=90.};
    s.motor_c.fill(40.);
    s.inverter_c.fill(35.);
    assert(model.start({}, s, 0));
    return model.current();
}

void temperatures()
{
    ThermalNetwork model;
    ThermalProfile p{};
    auto start = resources().state;
    assert(model.start(p,start,0));
    auto last = sample().lanes[0].measured;
    last.thrust_newtons.fill(0.);
    last.thrust_newtons[2] = 4000.;
    assert(!model.advance(2,last,0.,25.).valid);
    auto y = model.advance(1,last,0.,25.);
    assert(y.consistent(p) && y.draw_kw == 200.);
    assert(std::abs(y.state.remaining_kwh-(90.-200.*F11_DT/3600.)) < 1.e-12);
    assert(y.state.motor_c[2] > start.motor_c[2] && y.state.motor_c[1] < start.motor_c[1]);
    assert(y.state.inverter_c[2] > start.inverter_c[2] && y.state.battery_c > start.battery_c);
    y.state.motor_c[2] = 111.;
    assert(!y.consistent(p));
    start.battery_c = 60.;
    start.inverter_c[0] = 95.;
    start.motor_c[1] = 100.;
    ThermalNetwork hot;
    assert(hot.start(p,start,0));
    assert(hot.current().available_kw == 1100. && hot.current().limits.upper_n[0] == 3500. &&
           hot.current().limits.upper_n[1] == 3500. && hot.current().limits.upper_n[2] == 7000.);
    start.motor_c[2] = 109.9999;
    start.inverter_c[2] = 104.9999;
    start.battery_c = 64.9999;
    last.thrust_newtons.fill(7000.);
    ThermalNetwork trip;
    assert(trip.start(p,start,0));
    y = trip.advance(1,last,60.,25.);
    assert(y.trips == (4u | 256u | 4096u) && y.available_kw == 0.);
    last.thrust_newtons.fill(0.);
    for (unsigned k = 2; k < 100; ++k)
        y = trip.advance(k,last,0.,10.);
    assert(y.state.motor_c[2] < 110. && y.state.inverter_c[2] < 105. && y.state.battery_c < 65.);
    assert(y.trips == (4u | 256u | 4096u) && y.available_kw == 0.);
    ThermalNetwork empty;
    start = resources().state;
    start.remaining_kwh = 1.e-7;
    assert(empty.start(p,start,0));
    last.thrust_newtons.fill(4000.);
    y = empty.advance(1,last,0.,25.);
    assert(y.trips == 8192u && y.available_kw == 0. && y.state.remaining_kwh == 0.);
}

void gates()
{
    auto x = sample();
    auto a = x.lanes[0].measured;
    const auto heat = resources();
    const FaultEvidence f{.state=IsolationState::Confirmed, .voters=7,
                          .confirmed_axes=4, .motor_off=4};
    LandingPlan plan{{.mass_kg=1850.},2650.,0.,45.,8.};
    const auto m = codec::estimate(x.lanes[0], plan.aircraft, 0);
    std::array<DiversionSite,3> sites{{{450.,0.,45.,true},{2800.,0.,45.,true},{2650.,50.,45.,true}}};
    assert(!select_forced_site(plan,m,sites,2.));
    const auto choice = select_forced_site(plan,m,sites,100.);
    assert(choice && choice->index == 1u);
    auto config = lift_cruise;
    config.return_rate = .2;
    assert(!config.valid());
    config = six_tilt;
    config.gains[1] = NAN;
    assert(!config.valid());
    assert(six_tilt.valid() && lift_cruise.valid());
    TerminalRecovery controller;
    assert(controller.start(plan,a,0,0));
    const PadObservation clear{0,true};
    assert(controller.step(x,f,heat,{0,true,false,false,7}).stop == TerminalStop::UnsafeContact);
    assert(controller.step(x,f,heat,{0,false}).stop == TerminalStop::PadBlocked);
    auto stale = heat;
    stale.frame = 1;
    assert(!controller.step(x,f,stale,clear).has_trial());
    auto corrupt = x;
    for (auto& s : corrupt.lanes)
        s.navigation.position_m.down = -44.;
    assert(controller.step(corrupt,f,heat,clear).stop == TerminalStop::CommonBias);
    ThermalNetwork hot;
    auto state = heat.state;
    state.inverter_c[1] = 100.;
    assert(hot.start({},state,0));
    assert(controller.step(x,f,hot.current(),clear).stop == TerminalStop::NoHoverTrim);
    const auto r = controller.step(x,f,heat,clear);
    assert(r.has_trial() && r.preview.voters && r.preview.trial.thrust[2] == 0.);
    assert(!controller.step(x,f,heat,clear).has_trial());
    TerminalRecovery late;
    plan.north_m = 450.;
    assert(late.start(plan,a,0,0));
    const auto stop = late.step(x,f,heat,clear);
    assert(stop.stop == TerminalStop::TooLate && !stop.preview.voters && stop.required_distance_m > 2500.);
    std::printf("60 m/s entry with margin requires %.2f m\n", stop.required_distance_m);
    plan.aircraft.mass_kg = 2400.;
    plan.north_m = 2650.;
    for (unsigned j = 0; j < 6; ++j) {
        TerminalRecovery heavy;
        assert(heavy.start(plan,a,0,0));
        auto failure = f;
        failure.motor_off = failure.confirmed_axes = 1u << j;
        const auto rejected = heavy.step(x,failure,heat,clear);
        assert(rejected.stop == TerminalStop::NoHoverTrim && !rejected.preview.voters &&
               rejected.required_station_n > 7000.);
        std::printf("2400 kg station=%u need=%.2f N\n", j, rejected.required_station_n);
    }
    plan.profile = lift_cruise;
    TerminalRecovery fixed;
    assert(!fixed.start(plan,a,0,0));
    for (unsigned j = 0; j < 4; ++j)
        a.tilt_radians[j] = 0.;
    assert(fixed.start(plan,a,0,0));
    assert(fixed.step(x,f,heat,clear).stop == TerminalStop::Invalid);
    ThermalNetwork network;
    assert(network.start(lift_cruise.thermal,heat.state,0));
    assert(fixed.step(x,f,network.current(),clear).stop == TerminalStop::NoHoverTrim);
}
} // namespace

int main()
{
    disturbances();
    temperatures();
    gates();
}
