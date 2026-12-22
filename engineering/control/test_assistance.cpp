// SPDX-License-Identifier: GPL-3.0-or-later
#include "HighVoltage.hpp"
#include "LaneWindow.hpp"
#include "TerminalRecovery.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

namespace
{
using namespace opentriplex;

void electrical()
{
    HighVoltage pack;
    PackModel p{};
    p.resistance_ohm = 0.;
    assert(!pack.start(p,.9,0));
    assert(!pack.start({},NAN,0));
    assert(pack.start({},.9,UINT32_MAX));
    const auto first = pack.current();
    assert(!pack.draw(0,10.).next.valid);
    assert(!pack.draw(first.frame,NAN).next.valid);
    assert(!pack.draw(first.frame,first.limit_kw+1.).next.valid);
    assert(!pack.isolate(first.frame,16u).valid);
    assert(pack.current().soc == first.soc);
    const auto one = pack.draw(first.frame,1250.);
    assert(one.next.valid && one.next.frame == 0 && one.next.soc < first.soc);
    assert(std::abs(one.current_a*one.terminal_v-1250000.) < 1.e-6);
    assert(std::abs(one.current_a*first.open_v/1000.-1250.-one.loss_kw) < 1.e-9);
    assert(std::abs(first.energy_kwh-one.next.energy_kwh-(1250.+one.loss_kw)*F11_DT/3600.) < 1.e-8);
    assert(!pack.draw(first.frame,0.).next.valid);
    const auto three = pack.isolate(0,1u);
    assert(three.open_mask == 1u && three.valid);
    assert(std::abs(three.energy_kwh-.75*one.next.energy_kwh) < 1.e-9);
    assert(std::abs(three.limit_kw-.75*one.next.limit_kw) < 1.e-8);
    assert(pack.isolate(0,0).open_mask == 1u);
    assert(pack.isolate(0,6u).limit_kw < 1000.);
    assert(pack.isolate(0,8u).limit_kw == 0.);
    assert(!pack.draw(0,1.).next.valid);
    HighVoltage cold;
    p = {};
    p.resistance_ohm = .22;
    assert(cold.start(p,.02,0));
    const auto limit = cold.current().limit_kw;
    assert(!cold.draw(0,limit+.01).next.valid);
    const auto low = cold.draw(0,limit);
    assert(low.next.valid && std::abs(low.terminal_v-p.cutoff_v) < 1.e-7);
    HighVoltage depleted;
    assert(depleted.start({},0.,0));
    assert(depleted.current().limit_kw == 0. && !depleted.draw(0,100.).next.valid);
}

SensorFrame sensors(FrameNumber k, Microseconds time)
{
    SensorFrame x{.number=k,.release_us=time};
    for (auto& lane : x.lanes) {
        lane.frame = k;
        lane.qualified = true;
        lane.navigation.time_us = lane.air.time_us = lane.readback_time_us = time;
        lane.air.wind_time_us = time;
        lane.navigation.position_m.down = -45.;
        lane.navigation.clearance = GroundClearance{time,45.};
        lane.navigation.velocity_mps.north = 60.;
        lane.navigation.attitude = {std::cos(.065),0.,std::sin(.065),0.};
        lane.navigation.specific_force_mps2 = BodyAxes{0.,0.,-F11_G};
        lane.air.axial_speed_mps = 60.*std::cos(.13);
        lane.air.density_kg_m3 = 1.225;
        lane.air.wing_support_fraction = .98;
        lane.measured.tilt_radians.fill(F11_HALF_PI);
        lane.measured.thrust_newtons.fill(740.);
        lane.hottest_winding_c = 40.;
    }
    return x;
}

void asynchronous()
{
    LaneWindow gate;
    for (unsigned k = 0; k < 2; ++k) {
        const Microseconds t = UINT32_MAX-1500u+5000u*k;
        auto x = sensors(k,t);
        const IndependentThrust ref{k,t,x.lanes[0].measured.thrust_newtons};
        std::array<LaneTiming,3> timing{{{k,t,t+4000u,0},{k,t+100u,t+1700u,1},
                                       {k,t+200u,t+4001u,2}}};
        auto missed = timing;
        missed[0].started_us = t-1u;
        assert(gate.accept(x,missed,ref).status == WindowStatus::MissedDeadline);
        missed[0] = timing[0];
        missed[1].frame -= 1u;
        assert(gate.accept(x,missed,ref).status == WindowStatus::MissedDeadline);
        auto shared = timing;
        shared[1].clock_domain = 0;
        assert(gate.accept(x,shared,ref).status == WindowStatus::SharedClock);
        auto bad = x;
        for (auto& lane : bad.lanes)
            lane.navigation.position_m.down = -42.;
        assert(gate.accept(bad,timing,ref).status == WindowStatus::ObservationRejected);
        const auto ok = gate.accept(x,timing,ref);
        assert(ok.accepted() && ok.late == 4u && ok.guard.usable == 3u);
        assert(!gate.accept(x,timing,ref).accepted());
    }
}

void witnesses()
{
    FaultIsolation detector;
    assert(detector.start(0,0));
    const auto last = sensors(0,0).lanes[0].measured;
    for (unsigned k = 0; k <= 3; ++k) {
        auto x = sensors(k,5000u*k);
        if (k) {
            // A+B report motor 0, B+C report motor 3. Only B saw both.
            for (unsigned i : {0u,1u})
                x.lanes[i].measured.thrust_newtons[0] = 0.;
            for (unsigned i : {1u,2u})
                x.lanes[i].measured.thrust_newtons[3] = 0.;
        }
        const auto f = detector.inspect(x,last);
        if (k == 3u)
            assert(f.state == IsolationState::Invalid && !f.joint_motor_witnesses);
        else
            assert(f.state != IsolationState::Invalid && !f.confirmed_axes);
    }
}

void authority()
{
    const auto x = sensors(0,0);
    const auto last = x.lanes[0].measured;
    const PadObservation clear{0,true};
    ThermalNetwork heat;
    ThermalState s{.battery_c=30.,.remaining_kwh=90.};
    assert(heat.start({},s,0));
    const auto h = heat.current();
    LandingPlan plan{{.mass_kg=2400.},2650.,0.,45.,8.,assisted_tilt};
    TerminalRecovery controller;
    plan.aircraft.center_of_gravity_m.right = .05;
    assert(!controller.start(plan,last,0,0));
    plan.aircraft.center_of_gravity_m.right = 0.;
    assert(controller.start(plan,last,0,0));
    FaultEvidence pair{.state=IsolationState::Ambiguous,.voters=7,.confirmed_axes=9};
    AssistFeedback lift{0,0.,7000.,2200.};
    assert(controller.step(x,pair,h,clear,lift).stop == TerminalStop::MultipleFaults);
    pair.joint_motor_witnesses = 7;
    assert(!controller.step(x,pair,h,clear).has_trial());
    lift.frame = 1;
    assert(!controller.step(x,pair,h,clear,lift).has_trial());
    lift.frame = 0;
    lift.bus_limit_kw = 350.;
    assert(controller.step(x,pair,h,clear,lift).stop == TerminalStop::Power);
    lift.bus_limit_kw = 2200.;
    auto triple = pair;
    triple.confirmed_axes |= 2u;
    assert(controller.step(x,triple,h,clear,lift).stop == TerminalStop::MultipleFaults);
    auto mixed = pair;
    mixed.confirmed_axes = 1u | (1u<<6);
    assert(controller.step(x,mixed,h,clear,lift).stop == TerminalStop::MultipleFaults);
    ThermalNetwork hot;
    s.assist_inverter_c = 100.;
    assert(hot.start({},s,0));
    assert(hot.current().assist_limit_n == 1750.);
    assert(controller.step(x,pair,hot.current(),clear,lift).stop == TerminalStop::Power);
    assert(!hot.advance_bus(1,last,60.,25.,6600.,-1.,80.).valid);
    assert(hot.current().frame == 0);
    const auto report = controller.step(x,pair,h,clear,lift);
    assert(report.has_trial() && report.isolated_motors == 9u);
    assert(report.preview.trial.thrust[0] == 0. && report.preview.trial.thrust[3] == 0.);
    assert(!controller.step(x,pair,h,clear,lift).has_trial());
    const auto next = heat.advance_bus(1,last,60.,25.,0.,2.,89.99);
    lift.frame = 1u;
    const FaultEvidence recovered{.state=IsolationState::Confirmed,.frame=1,.voters=7,
                                 .confirmed_axes=1,.motor_off=1};
    assert(!controller.step(sensors(1,5000),recovered,next,{1,true},lift).has_trial());
}

void geometry()
{
    assert(!assisted_trim(2400.,0,6600.).balanced);
    assert(!assisted_trim(2400.,7,6600.).balanced);
    assert(!assisted_trim(2400.,64,6600.).balanced);
    assert(!assisted_trim(2400.,1,NAN).balanced);
    for (unsigned i = 0; i < 6; ++i) {
        const auto base = assisted_trim(2400.,1u<<i,0.);
        const auto model = assisted_trim(2400.,1u<<i,assist_hold_n);
        assert(base.balanced && base.peak_n > 7000.);
        assert(model.balanced && model.peak_n < 5700. && model.station_n[i] == 0.);
        for (unsigned j = i+1; j < 6; ++j) {
            const unsigned mask = (1u<<i)|(1u<<j);
            const auto result = assisted_trim(2400.,mask,assist_hold_n);
            const bool expected = mask == 9 || mask == 33 || mask == 6 ||
                                  mask == 18 || mask == 12 || mask == 48;
            assert(result.balanced == expected);
            if (expected)
                assert(result.peak_n < 5800. && result.power_kw < 1500.);
            std::printf("pair %u/%u trim=%d peak=%.2f power=%.2f\n",i,j,int(result.balanced),
                        result.peak_n,result.power_kw);
        }
    }
}
} // namespace

int main()
{
    electrical();
    asynchronous();
    witnesses();
    authority();
    geometry();
}
