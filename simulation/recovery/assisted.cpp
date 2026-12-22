// SPDX-License-Identifier: GPL-3.0-or-later
#include "TerminalRecovery.hpp"
#include "Measure.hpp"
#include "LiftCruisePlant.hpp"
#include "HighVoltage.hpp"
#include "LaneWindow.hpp"
#include "Pad.hpp"
#include <bit>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string_view>

namespace
{
using namespace opentriplex;

enum class Challenge { Calm, Weather, BusLoss, AssistLoss, CommonClock, Infeasible, Reduced };

// Bounded first-order turbulence approximation. Reproducible input
// sequence for diagnostics only, without a spatial wind field.
struct Turbulence {
    unsigned seed{817u};
    double vertical{}, lateral{};
    void step() noexcept
    {
        auto sample = [&] {
            seed = seed*1664525u+1013904223u;
            return double(seed >> 8)/8388608.-1.;
        };
        vertical = .985*vertical+.012*sample();
        lateral = .992*lateral+.018*sample();
    }
};

bool run(unsigned motor, unsigned second, unsigned when, Challenge test=Challenge::Calm,
         bool trace=false)
{
    const bool disturbed = test == Challenge::Weather;
    Turbulence turbulence{};
    F11World w{};
    f11_defaults(&w);
    F11Plant plant{};
    if (!f11_reset(&plant,&w))
        return false;
    auto& b = plant.body;
    b.p[2] = -45.;
    b.v[0] = 60.;
    b.q[0] = std::cos(.065);
    b.q[2] = std::sin(.065);
    for (unsigned j = 0; j < 6; ++j) {
        plant.actual.thrust[j] = 740.;
        plant.actual.tilt[j] = F11_HALF_PI;
    }
    plant.actual.surface[2] = plant.actual.surface[3] = .38*.130/.44;
    auto last = codec::unpack(plant.actual);
    LandingPlan plan{{.mass_kg=w.mass},2650.,0.,45.,8.,assisted_tilt};
    TerminalRecovery control;
    FaultIsolation detector;
    HighVoltage bus;
    LaneWindow window;
    if (!bus.start({},.90,0))
        return false;
    ThermalNetwork heat;
    ThermalState start{.battery_c=30.,.remaining_kwh=bus.current().energy_kwh};
    start.motor_c.fill(40.);
    start.inverter_c.fill(35.);
    if (!detector.start(0,0) || !heat.start(plan.profile.thermal,start,0))
        return false;
    double lift{}, command{}, sink{}, peak{}, compression{}, min_voltage{1000.}, used{}, max_rate{};
    unsigned isolated{}, transitions{}, late{}, transient{}, delay{}, on_limit{}, short_frames{};
    const double cap = test == Challenge::Reduced ? 6650. : 7000.;
    double lowest_support = 2.;
    double peak_main{}, peak_aux_c{}, offset{}, effect{}, vertical_error{};
    for (unsigned k = 0; k < 32000; ++k) {
        if (k == 10)
            w.failed = 1u << motor;
        if (when && k == when)
            w.failed |= 1u << second;
        if (disturbed) {
            turbulence.step();
            const double t = k*F11_DT;
            const double pulse = std::clamp((t-18.)/6.,0.,1.)*std::clamp((36.-t)/6.,0.,1.);
            w.wind[0] = -2.*pulse;
            w.wind[1] = std::clamp((t-42.)/8.,0.,1.)*2.+turbulence.lateral;
            w.wind[2] = .2*pulse*(std::sin(1.3*t)+.45*std::sin(3.1*t)+.2*std::sin(7.7*t))+
                        turbulence.vertical;
            if (k == 11000u && !bus.isolate(k,1u).valid)
                return false;
        }
        if (test == Challenge::BusLoss && k == 11000u && !bus.isolate(k,7u).valid)
            return false;
        F11Loads loads{};
        if (!f11_loads(&plant,&w,&loads))
            return false;
        const auto contact = pad::loads(plant,lift,disturbed ? .004 : 0.);
        compression = std::max(compression,contact.compression_m);
        if (compression > .12)
            return false;
        for (unsigned i = 0; i < 3; ++i) {
            loads.force[i] += contact.extra.force[i];
            max_rate = std::max(max_rate,std::abs(b.omega[i]));
        }
        effect = std::max(effect,contact.effect_n);
        if (contact.switches && sink == 0.) {
            sink = b.v[2];
            offset = std::hypot(b.p[0]-plan.north_m,b.p[1]-plan.east_m);
        }
        const auto& thermal = heat.current();
        const auto& temps = thermal.state.motor_c;
        auto x = measure(plant,w,loads,k,*std::max_element(temps.begin(),temps.end()));
        if (test == Challenge::Reduced)
            x.thrust_limits = ThrustLimits::uniform(cap);
        for (auto& lane : x.lanes)
            lane.navigation.clearance = GroundClearance{x.release_us,
                    std::max(0.,(disturbed ? .004*b.p[1] : 0.)-b.p[2])};
        std::array<LaneTiming,3> times{};
        for (unsigned i = 0; i < 3; ++i) {
            const auto begin = x.release_us+150u*i;
            const unsigned latency = disturbed && i == 2u && k >= 6200u ? 4400u :
                                     950u+(k*73u+617u*i)%1900u;
            times[i] = {k,begin,begin+latency,i};
        }
        if (test == Challenge::CommonClock && k == 1000u)
            times[1].clock_domain = times[0].clock_domain;
        IndependentThrust proxy{k,x.release_us};
        for (unsigned j = 0; j < 6; ++j)
            proxy.newtons[j] = std::clamp(plant.actual.thrust[j]+3.*std::cos(.07*k+j),0.,7000.);
        const auto accepted = window.accept(x,times,proxy);
        if (!accepted.accepted()) {
            std::fprintf(stderr,"window stop k=%u status=%d\n",k,int(accepted.status));
            return test == Challenge::CommonClock && k == 1000u &&
                   accepted.status == WindowStatus::SharedClock;
        }
        if (accepted.late)
            ++late;
        for (unsigned i = 0; i < 3; ++i)
            x.lanes[i].qualified = (accepted.guard.usable & (1u<<i)) != 0;
        const auto f = detector.inspect(x,last);
        if (f.state == IsolationState::Invalid)
            return false;
        if (f.confirmed_axes) {
            if (!isolated && !control.start(plan,last,k,x.release_us))
                return false;
            if (f.confirmed_axes != isolated) {
                ++transitions;
                if (f.confirmed_axes != w.failed)
                    return false;
                const unsigned onset = transitions == 1u ? 10u : when;
                delay = std::max(delay,k-onset);
            }
            isolated = f.confirmed_axes;
            const auto r = control.step(x,f,thermal,{k,true,false,false,contact.switches},
                                        AssistFeedback{k,lift,7000.,bus.current().limit_kw});
            if (!r.has_trial()) {
                std::fprintf(stderr,"stop %u+%u k=%u why=%d allocation=%d h=%.2f v=%.2f tilt=%.3f "
                    "assist=%.1f pos=%.2f roll=%.3f pitch=%.3f mask=%u\n",motor,second,k,
                    int(r.stop),int(r.allocation),-b.p[2],b.v[0],plant.actual.tilt[0],lift,
                    b.p[0],b.q[1]*2.,b.q[2]*2.,isolated);
                if (r.preview.voters || r.assist_command_n != 0.)
                    return false;
                if (test == Challenge::Infeasible)
                    return k == 13u && r.stop == TerminalStop::NoHoverTrim;
                if (test == Challenge::AssistLoss)
                    return k > 14000u && k < 14020u && r.stop == TerminalStop::Power;
                return test == Challenge::BusLoss && k == 11000u && r.stop == TerminalStop::Power;
            }
            if (r.phase == TerminalPhase::Approach)
                vertical_error = std::max(vertical_error,std::abs(-b.p[2]-45.));
            if (r.allocation == PreviewStatus::Transient)
                ++transient;
            if (r.phase != TerminalPhase::Unload && r.phase != TerminalPhase::Rest) {
                const auto& selected = r.preview.reviews[r.preview.selected];
                lowest_support = std::min(lowest_support,selected.support_fraction);
                if (selected.short_axes)
                    ++short_frames;
            }
            if (accepted.late && (r.preview.voters & accepted.late))
                return false;
            command = r.assist_command_n;
            last = codec::unpack(r.preview.trial);
            const double highest = *std::max_element(last.thrust_newtons.begin(),last.thrust_newtons.end());
            peak_main = std::max(peak_main,highest);
            if (highest >= cap-1.e-6)
                ++on_limit;
            peak_aux_c = std::max(peak_aux_c,thermal.state.assist_motor_c);
            if (trace && (k%20u == 0u || contact.switches || k == 13u ||
                          (k >= when && k <= when+6u) || r.phase == TerminalPhase::Rest))
                std::printf("%.3f,%u,%d,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.1f,%.2f,%.3f,%.3f,%.3f,"
                            "%.4f,%u,%.3f,%.3f,%.3f,%u,%d\n",k*F11_DT,isolated,int(r.phase),
                            -b.p[2],b.v[2],b.v[0],b.p[0],b.p[1],plant.actual.tilt[0],lift,
                            thermal.draw_kw,bus.current().soc,thermal.state.assist_motor_c,
                            thermal.state.battery_c,contact.compression_m,contact.switches,
                            w.wind[0],w.wind[1],w.wind[2],r.preview.voters,int(r.allocation));
            for (unsigned j = 0; j < 6; ++j)
                if ((isolated & (1u<<j)) && last.thrust_newtons[j] != 0.)
                    return false;
            if (r.phase == TerminalPhase::Rest) {
                std::fprintf(stderr,"first=%u mask=%u onset=%u time=%.3f sink=%.3f peak=%.2f kwh=%.3f V=%.2f "
                    "soc=%.4f stroke=%.4f rate=%.4f late=%u transient=%u delay_ms=%u main_n=%.1f "
                    "assist_c=%.2f pad_m=%.4f effect_n=%.2f dh=%.3f cap=%.0f limited=%u short=%u support=%.4f\n",
                    motor,isolated,when,k*F11_DT,
                    sink,peak,used,min_voltage,bus.current().soc,compression,max_rate,late,
                    transient,delay*5u,peak_main,peak_aux_c,offset,effect,vertical_error,
                    cap,on_limit,short_frames,lowest_support);
                return (test == Challenge::Calm || disturbed || test == Challenge::Reduced) &&
                       isolated == w.failed &&
                       transitions == (when > 10u ? 2u : 1u) && delay <= 10u &&
                       sink > 0. && sink < .5 && offset < 1. && max_rate < .5 &&
                       peak_main <= cap && vertical_error < 2. && contact.switches == 7u &&
                       (!disturbed || (late > 0u && bus.current().open_mask == 1u));
            }
        }
        const double actual = test == Challenge::AssistLoss && k >= 14000u ? 0. : command;
        const double next = lift + (actual-lift)*(-std::expm1(-F11_DT/.08));
        auto extra = contact.extra;
        extra.force[2] -= .5*(next-lift);
        if (!augmented_step(plant,w,codec::pack(last),extra))
            return false;
        lift = next;
        const double speed = x.lanes[0].air.axial_speed_mps;
        double zones[4]{};
        if (!f11_zone_power(0,0,plant.actual.thrust,plant.actual.tilt,speed,zones))
            return false;
        const double kw = zones[0]+zones[1]+zones[2]+zones[3]+assist_power(lift);
        const auto draw = bus.draw(k,kw);
        if (!draw.next.valid)
            return false;
        min_voltage = std::min(min_voltage,draw.terminal_v);
        used += (kw+draw.loss_kw)*F11_DT/3600.;
        peak = std::max(peak,kw);
        const auto y = heat.advance_bus(k+1u,codec::unpack(plant.actual),speed,25.,lift,
                                        draw.loss_kw,draw.next.energy_kwh);
        if (!y.valid || std::abs(y.draw_kw-kw) > 1.e-6)
            return false;
    }
    return false;
}
} // namespace

int main(int argc, char** argv)
{
    if (argc == 2 && std::string_view(argv[1]) == "--csv") {
        std::puts("time_s,mask,phase,height_m,down_mps,north_mps,north_m,east_m,tilt_rad,"
                  "assist_n,kw,soc,assist_c,battery_c,stroke_m,wheels,wind_n,wind_e,wind_d,votes,allocation");
        return run(0,3,8500u,Challenge::Weather,true) && std::fflush(stdout) == 0 ? 0 : 1;
    }
    const bool extended = argc == 2 && std::string_view(argv[1]) == "--extended";
    if (argc != 1 && !extended)
        return 2;
    bool ok = true;
    for (unsigned when : {19000u,23600u}) {
        ok &= run(5,0,when,Challenge::Reduced);
        ok &= run(2,3,when,Challenge::Reduced);
    }
    for (unsigned i = 0; i < 6; ++i)
        ok &= run(i,6,0);
    for (unsigned i = 0; i < 6; ++i)
        for (unsigned j = i+1; j < 6; ++j) {
            const unsigned mask = (1u<<i)|(1u<<j);
            if (mask != 9 && mask != 33 && mask != 6 && mask != 18 && mask != 12 && mask != 48) {
                ok &= run(i,j,10u,Challenge::Infeasible);
                continue;
            }
            for (unsigned when : {200u,8500u,19000u})
                ok &= run(i,j,when);
            if (extended) {
                ok &= run(i,j,10u);
                ok &= run(i,j,23600u);
                for (unsigned when : {200u,8500u,19000u,23600u})
                    ok &= run(j,i,when);
            }
        }
    ok &= run(0,3,8500u,Challenge::Weather);
    ok &= run(2,6,0,Challenge::BusLoss);
    ok &= run(2,6,0,Challenge::AssistLoss);
    ok &= run(2,6,0,Challenge::CommonClock);
    return ok ? 0 : 1;
}
