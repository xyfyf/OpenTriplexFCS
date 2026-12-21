// SPDX-License-Identifier: GPL-3.0-or-later
#include "TerminalRecovery.hpp"
#include "RecoveryGuard.hpp"
#include "Measure.hpp"
#include "LiftCruisePlant.hpp"
#include <algorithm>
#include <cstdio>
#include <string_view>

namespace
{
using namespace opentriplex;
struct Case {
    const char* name;
    unsigned motor;
    double mass;
    bool abort{}, forced{}, fixed{}, noisy{}, second{};
};

// Flat, compliant pad. Unilateral normal force in local NED, no pitch
// restraint. Never reset velocity, position or attitude at touchdown.
double contact(F11Plant& plant)
{
    auto& b = plant.body;
    if (b.p[2] <= 0.)
        return 0.;
    const double reaction = std::max(0., 225.*b.p[2]+27.*b.v[2]);
    b.v[2] -= reaction*F11_DT;
    for (unsigned i = 0; i < 2; ++i)
        b.v[i] -= std::clamp(5.*b.v[i], -.5*reaction, .5*reaction)*F11_DT;
    return reaction;
}

bool run(Case c, bool csv)
{
    F11World w{};
    f11_defaults(&w);
    w.mass = c.mass;
    const auto profile = c.fixed ? lift_cruise : six_tilt;
    w.thrust_tau = profile.actuators.thrust_tau;
    w.surface_tau = profile.actuators.surface_tau;
    F11Plant plant{};
    if (!f11_reset(&plant, &w))
        return false;
    auto& b = plant.body;
    const double pitch = c.fixed ? 0. : c.mass > 2100. ? .130 : .089;
    b.p[2] = c.fixed ? -10. : -45.;
    b.q[0] = std::cos(.5*pitch);
    b.q[2] = std::sin(.5*pitch);
    b.v[0] = c.fixed ? 0. : 60.;
    for (unsigned i = 0; i < 6; ++i) {
        plant.actual.thrust[i] = c.fixed ? (i < 4 ? w.mass*F11_G/4. : 250.) : 670.;
        plant.actual.tilt[i] = c.fixed && i < 4 ? 0. : F11_HALF_PI;
    }
    plant.actual.surface[2] = plant.actual.surface[3] = .38*pitch/.44;
    auto last = codec::unpack(plant.actual);
    LandingPlan plan{{.mass_kg = w.mass}, c.fixed ? 0. : 3000., 0., -b.p[2], 8., profile};
    DiversionPlan route{.aircraft = plan.aircraft, .home = {plan.north_m, 0., 45., true},
                        .reserve_kwh = 8., .target_tas_mps = 60., .handoff_m = 2650.};
    FaultIsolation detector;
    DriftGuard monitor;
    EmergencyCruise cruise;
    TerminalRecovery terminal;
    ThermalNetwork thermal;
    ThermalState initial{.battery_c = 30., .remaining_kwh = c.forced ? 95. : 60.};
    if (c.forced)
        route.reserve_kwh = 94.;
    initial.motor_c.fill(45.);
    initial.inverter_c.fill(40.);
    if (!thermal.start(profile.thermal, initial, 0) || !detector.start(0, 0, profile.actuators))
        return false;
    bool started{}, final{}, aborted{}, landed{};
    double normal{}, sink{}, offset{}, peak{};
    unsigned phases{}, isolated{};
    unsigned transients{}, trials{};
    for (unsigned k = 0; k < 36000u; ++k) {
        if (k == 10u)
            w.failed = 1u << c.motor;
        if (c.second && k == 9000u)
            w.failed |= 8u;
        F11Loads loads{};
        if (!f11_loads(&plant, &w, &loads))
            return false;
        const auto& heat = thermal.current();
        const auto& motors = heat.state.motor_c;
        auto x = measure(plant, w, loads, k, *std::max_element(motors.begin(), motors.end()));
        x.thrust_limits = heat.limits;
        for (auto& s : x.lanes)
            s.navigation.clearance = GroundClearance{x.release_us, std::max(0.,-b.p[2])};
        IndependentThrust ref{k, x.release_us};
        for (unsigned j = 0; j < 6; ++j)
            ref.newtons[j] = std::clamp(plant.actual.thrust[j]+2.*std::sin(.13*k+j), 0., 7000.);
        if (c.noisy) {
            for (unsigned i = 0; i < 3; ++i) {
                auto& s = x.lanes[i];
                const double noise = std::sin(.19*k+2.*i);
                s.navigation.position_m.down += .015*noise;
                s.navigation.velocity_mps.down += .003*noise;
                s.measured.thrust_newtons[0] = std::clamp(s.measured.thrust_newtons[0]+noise, 0., 7000.);
            }
            // Gradual bus drift on one lane only.
            if (k > 2000u)
                x.lanes[2].measured.thrust_newtons[0] += std::min(120., .25*(k-2000u));
        }
        const auto guard = monitor.inspect(x, ref);
        if (!guard.accepted()) {
            std::fprintf(stderr, "guard stop k=%u status=%d\n", k, int(guard.status));
            return false;
        }
        if (guard.usable == 3u)
            ++isolated;
        for (unsigned i = 0; i < 3; ++i)
            x.lanes[i].qualified = (guard.usable & (1u << i)) != 0;
        const auto f = detector.inspect(x, last);
        if (c.second && f.state == IsolationState::Ambiguous) {
            const auto stop = terminal.step(x, f, heat, {k, true});
            std::fprintf(stderr, "double mask=%u delay_ms=%u\n", f.confirmed_axes, (k-9000u)*5u);
            return final && f.confirmed_axes == w.failed && k == 9003u &&
                   stop.stop == TerminalStop::MultipleFaults && !stop.preview.voters;
        }
        if (f.state == IsolationState::Invalid || f.state == IsolationState::Ambiguous ||
            (k >= 16u && f.motor_off != (1u << c.motor))) {
            std::fprintf(stderr, "isolation %u %u\n", k, f.confirmed_axes);
            return false;
        }
        if (f.state == IsolationState::Confirmed && !final) {
            if (!c.fixed) {
                if (!started && !cruise.start(route, last, k, x.release_us))
                    return false;
                started = true;
                const auto r = cruise.step(x, f, {k, heat.state.remaining_kwh, heat.available_kw, motors});
                if (c.forced && r.decision == CruiseDecision::ForcedLandingRequired) {
                    const std::array<DiversionSite, 3> sites{{
                        {450.,0.,45.,true}, {3400.,0.,45.,true}, {2700.,0.,45.,true}}};
                    std::optional<unsigned> agreed;
                    for (unsigned i = 0; i < lane_count; ++i) {
                        if (!(f.voters & (1u << i)))
                            continue;
                        const auto m = codec::estimate(x.lanes[i], plan.aircraft, x.release_us);
                        const auto choice = select_forced_site(plan, m, sites, heat.state.remaining_kwh);
                        if (!choice || (agreed && *agreed != choice->index))
                            return false;
                        agreed = choice->index;
                    }
                    if (!agreed || *agreed != 2u)
                        return false;
                    plan.north_m = sites[*agreed].north_m;
                    plan.east_m = sites[*agreed].east_m;
                    plan.approach_height_m = sites[*agreed].capture_height_m;
                    final = true;
                } else if (r.has_trial())
                    last = codec::unpack(r.preview.trial);
                else if (r.decision == CruiseDecision::HandoffRequired)
                    final = true;
                else {
                    std::fprintf(stderr, "cruise %u %d %u\n", k, int(r.decision), r.envelope.reasons);
                    return false;
                }
            } else
                final = true;
            if (final && !terminal.start(plan, last, k, x.release_us))
                return false;
        }
        TerminalReport report{};
        if (final) {
            const bool abort = c.abort && !aborted && -b.p[2] < 6.;
            aborted |= abort;
            const PadObservation pad{k, true, abort, c.forced && !phases, normal > .5 ? 7u : 0u};
            report = terminal.step(x, f, heat, pad);
            if (!report.has_trial()) {
                std::fprintf(stderr, "%s stop k=%u reason=%d alloc=%d station=%.1f pos=%.3f h=%.3f v=%.3f\n",
                    c.name, k, int(report.stop), int(report.allocation), report.required_station_n,
                    b.p[0], -b.p[2], b.v[0]);
                return false;
            }
            phases |= 1u << unsigned(report.phase);
            if (report.allocation == PreviewStatus::Transient)
                ++transients;
            if (report.allocation == PreviewStatus::Transient || report.allocation == PreviewStatus::Settled)
                ++trials;
            last = codec::unpack(report.preview.trial);
            if (report.forced != c.forced || last.thrust_newtons[c.motor] != 0.)
                return false;
            if (report.phase == TerminalPhase::Rest || report.phase == TerminalPhase::EscapeHold) {
                std::fprintf(stderr, "%s t=%.3f phases=%u height=%.3f sink=%.3f offset=%.3f "
                    "energy=%.3f pack=%.2f motor=%.2f peak=%.2f transient=%u/%u isolated=%u\n",
                    c.name, k*F11_DT, phases, -b.p[2],
                    sink, offset, initial.remaining_kwh-heat.state.remaining_kwh, heat.state.battery_c,
                    *std::max_element(motors.begin(), motors.end()), peak, transients, trials, isolated);
                if (c.abort)
                    return aborted && !landed && report.phase == TerminalPhase::EscapeHold &&
                           -b.p[2] > 11.5 && (phases & 16u);
                return !c.second && (!c.noisy || isolated > 20000u) && landed &&
                       report.phase == TerminalPhase::Rest && (phases & 14u) == 14u &&
                       sink > 0. && sink < .5 && offset < 1. && std::abs(b.v[2]) < .1;
            }
        }
        if (csv && (k%20u == 0 || landed || k < 20u))
            std::printf("%s,%.3f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f,%.4f,%.4f,%.2f,%.2f,"
                        "%.3f,%.3f,%.3f,%u,%u,%d,%.3f\n",
                c.name, k*F11_DT, final ? int(report.phase) : -1, b.p[0], b.p[1], -b.p[2],
                b.v[0], b.v[2], b.q[1], b.q[2], b.q[3], plant.actual.tilt[0],
                x.lanes[0].air.wing_support_fraction, heat.draw_kw, heat.state.remaining_kwh,
                heat.state.battery_c, *std::max_element(motors.begin(), motors.end()),
                *std::max_element(heat.state.inverter_c.begin(),heat.state.inverter_c.end()),
                guard.usable, f.confirmed_axes, int(report.allocation), normal);
        const auto cmd = codec::pack(last);
        if (!(c.fixed ? lift_cruise_step(plant,w,cmd,4) : f11_integrate(&plant,&w,&cmd,4)))
            return false;
        if (b.p[2] >= 0. && !landed) {
            landed = true;
            sink = b.v[2];
            offset = std::hypot(b.p[0]-plan.north_m,b.p[1]-plan.east_m);
        }
        normal = contact(plant);
        peak = std::max(peak,heat.draw_kw);
        if (!thermal.advance(k+1u, codec::unpack(plant.actual), x.lanes[0].air.axial_speed_mps, 25.).valid)
            return false;
    }
    return false;
}
} // namespace

int main(int argc, char** argv)
{
    const bool csv = argc == 2 && std::string_view(argv[1]) == "--csv";
    if (!csv && argc != 1)
        return 2;
    if (csv)
        std::puts("case,time_s,phase,north,east,height,vn,vd,qx,qy,qz,tilt,wing,kw,kwh,"
                  "pack_c,motor_c,inverter_c,lanes,axes,allocation,normal_mps2");
    bool ok = true;
    for (Case c : {Case{"outer",0,1850.}, Case{"return",2,1850.}, Case{"abort",5,1850.,true},
                   Case{"left-inner",1,1850.}, Case{"right-aft",5,1850.},
                   Case{.name="drift",.motor=2,.mass=1850.,.noisy=true},
                   Case{.name="double",.motor=2,.mass=1850.,.second=true},
                   Case{"right",3,1850.}, Case{"inner",4,1850.},
                   Case{"forced",1,1850.,false,true}, Case{"fixed",4,2400.,false,false,true}})
        if (!run(c, csv)) {
            std::fprintf(stderr, "FAIL %s\n", c.name);
            ok = false;
        }
    return ok && std::fflush(stdout) == 0 ? 0 : 1;
}
