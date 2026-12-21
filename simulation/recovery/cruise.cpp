// SPDX-License-Identifier: GPL-3.0-or-later
// Fault injection is confined to the independent RK4 plant. No fault flags
// or world pointers cross the sensor boundary into the controller.
#include "EmergencyCruise.hpp"
#include "FlightCodec.hpp"
#include "FlightController.hpp"
#include "tilt11.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string_view>

namespace
{
using namespace opentriplex;
constexpr unsigned onset = 400u;

struct Case {
    const char *name;
    int motor;
    double pitch, gust_mps{}, surface_tau{.05}, motor_tau{.045};
    bool stagger{}, warm{}, trip{}, depleted{}, home{}, approach{};
};

SensorFrame measure(const F11Plant& plant, const F11World& world, const F11Loads& loads,
                    unsigned tick, double hottest)
{
    const auto& b = plant.body;
    SensorFrame frame{.number = tick, .release_us = tick * 5000u};
    for (auto& s : frame.lanes) {
        s.qualified = true;
        s.frame = tick;
        auto& n = s.navigation;
        n.time_us = s.air.time_us = s.readback_time_us = frame.release_us;
        n.position_m = {b.p[0], b.p[1], b.p[2]};
        n.velocity_mps = {b.v[0], b.v[1], b.v[2]};
        n.attitude = {b.q[0], b.q[1], b.q[2], b.q[3]};
        n.angular_rate_rad_s = {b.omega[0], b.omega[1], b.omega[2]};
        n.specific_force_mps2 = BodyAxes{loads.force[0] / world.mass, loads.force[1] / world.mass,
                                         loads.force[2] / world.mass};
        s.air.axial_speed_mps = std::sqrt(2. * loads.pressure / world.rho);
        s.air.density_kg_m3 = world.rho;
        // Match the mission monitor's local vertical aerodynamic support.
        // Scalar wing lift alone ignores bank, drag and body forces.
        const auto& q = b.q;
        const double down = 2. * (q[1] * q[3] - q[0] * q[2]) * loads.aero[0] +
                            2. * (q[2] * q[3] + q[0] * q[1]) * loads.aero[1] +
                            (1. - 2. * (q[1] * q[1] + q[2] * q[2])) * loads.aero[2];
        s.air.wing_support_fraction = -down / (world.mass * F11_G);
        s.air.wind_mps = {world.wind[0], world.wind[1], world.wind[2]};
        s.air.wind_time_us = frame.release_us;
        s.hottest_winding_c = hottest;
        s.measured = codec::unpack(plant.actual);
    }
    return frame;
}

bool run(const Case& c, bool csv)
{
    F11World w{};
    f11_defaults(&w);
    w.surface_tau = c.surface_tau;
    w.thrust_tau = c.motor_tau;
    F11Plant plant{};
    if (!f11_reset(&plant, &w))
        return false;
    plant.body.p[2] = -45.;
    plant.body.q[0] = std::cos(.5 * c.pitch);
    plant.body.q[2] = std::sin(.5 * c.pitch);
    plant.body.v[0] = 60.;
    for (unsigned i = 0; i < 6u; ++i) {
        plant.actual.thrust[i] = 740.;
        plant.actual.tilt[i] = F11_HALF_PI;
    }
    plant.actual.surface[2] = plant.actual.surface[3] = .38 * c.pitch / .44;
    auto last = codec::unpack(plant.actual);
    FlightController normal;
    FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60., .entry = Entry::Cruise};
    route.waypoints[0].height_m = 45.;
    route.waypoints[1] = {4500., 0., 45.};
    route.schedule_allocation = true;
    route.envelope = example_envelope;
    route.cruise_split = {.20, .37, .43};
    DiversionPlan plan{.aircraft = {.mass_kg = w.mass}, .home = {3600., 0., 45., true},
                       .alternate = {2100., 120., 45., !c.home}, .reserve_kwh = 8.,
                       .target_tas_mps = 60.};
    FaultIsolation detector;
    EmergencyCruise emergency;
    if (normal.start(plan.aircraft, route, last, 0, 0) != StartStatus::Ready ||
        !detector.start(0, 0))
        return false;
    SensorFrame previous{};
    unsigned detected{}, stable{}, carried{}, holds{}, derated{};
    double peak_h{}, peak_rate{}, peak_speed{}, peak_yaw{}, energy = c.depleted ? 8.2 : 50.;
    CruiseResources resources{.available_kw = 650.};
    resources.winding_c.fill(55.);
    const unsigned duration = c.approach ? 6800u : c.motor < 0 ? 2400u : 4400u;
    for (unsigned k = 0; k < duration; ++k) {
        if (k == onset && c.motor >= 0)
            w.failed = 1u << static_cast<unsigned>(c.motor);
        if (k >= 700u && k < 1100u)
            w.wind[0] = c.gust_mps * std::pow(std::sin((k - 700u) * .007853981633974483), 2.);
        else
            w.wind[0] = 0.;
        F11Loads loads{};
        if (!f11_loads(&plant, &w, &loads))
            return false;
        resources.frame = k;
        resources.remaining_kwh = energy;
        if (c.warm && k >= 800u && k < 1000u)
            resources.winding_c[4] = 95.;
        else if (c.trip && k >= 800u)
            resources.winding_c[4] = 110.;
        else
            resources.winding_c[4] = 55.;
        auto x = measure(plant, w, loads, k, resources.winding_c[4]);
        // FDI taps the synchronous source before the route-link delay.
        const auto fault = detector.inspect(x, last);
        if (c.stagger && k >= 1u && k < 120u) {
            x.lanes[2].qualified = false;
            const unsigned i = k % 2u;
            auto& lane = x.lanes[i];
            lane.measured = previous.lanes[i].measured;
            lane.readback_time_us = previous.lanes[i].readback_time_us;
            lane.air.wing_support_fraction = previous.lanes[i].air.wing_support_fraction;
        }
        previous = x;
        if (fault.state == IsolationState::Invalid || fault.state == IsolationState::Ambiguous)
            return false;
        if (fault.state != IsolationState::Confirmed) {
            FlightOutput y{};
            const auto decision = normal.update(x, y);
            if (!decision.accepted()) {
                std::fprintf(stderr, "%s: normal rejected k=%u code=%d envelope=%u\n", c.name, k,
                            int(decision.status), decision.envelope.reasons);
                return false;
            }
            if (y.carried_readback_mask)
                ++carried;
            if (y.envelope.hold())
                ++holds;
            last = y.command;
        } else {
            if (c.motor < 0 || k <= onset || fault.motor_off != w.failed)
                return false;
            if (!detected) {
                detected = k;
                if (!emergency.start(plan, last, k, x.release_us)) {
                    std::fprintf(stderr, "%s: activation refused k=%u tilt=%.6f\n", c.name, k, last.tilt_radians[0]);
                    return false;
                }
            }
            const auto r = emergency.step(x, fault, resources);
            if (!r.has_trial()) {
                std::fprintf(stderr, "%s: stop k=%u code=%d reasons=%u allocation=%d\n", c.name, k,
                            int(r.decision), r.envelope.reasons, int(r.allocation));
                return !r.preview.voters && ((c.trip && k == 800u && r.decision == CruiseDecision::EnvelopeStop &&
                          (r.envelope.reasons & ThermalTrip)) ||
                         (c.depleted && k == detected && r.decision == CruiseDecision::ForcedLandingRequired) ||
                         (c.approach && r.decision == CruiseDecision::HandoffRequired && k > 5000u &&
                          std::hypot(plant.body.p[0] - plan.alternate.north_m,
                                     plant.body.p[1] - plan.alternate.east_m) <= 450. &&
                          peak_h < 2. && stable >= 100u));
            }
            if (r.decision != (c.home ? CruiseDecision::ReturnHome : CruiseDecision::Divert))
                return false;
            if (r.derated_stations)
                ++derated;
            stable = r.allocation == PreviewStatus::Settled ? stable + 1u : 0u;
            last = codec::unpack(r.preview.trial);
            if (last.thrust_newtons[static_cast<unsigned>(c.motor)] != 0.)
                return false;
        }
        const auto cmd = codec::pack(last);
        if (csv && (k % 10u == 0u || (k >= onset && k < onset + 100u))) {
            const auto& b = plant.body;
            const unsigned station = c.motor < 0 ? 0u : static_cast<unsigned>(c.motor);
            std::printf("%s,%d,%u,%.3f,%u,%u,%.5f,%.5f,%.5f,%.5f,%.6f,%.6f,%.5f,%.5f\n",
                        c.name, c.motor, k, k * F11_DT, w.failed, fault.motor_off,
                        b.p[0], b.p[1], -b.p[2], loads.speed, b.omega[1], b.omega[2],
                        plant.actual.thrust[station], cmd.thrust[station]);
        }
        if (!f11_integrate(&plant, &w, &cmd, 4u))
            return false;
        double zones[4]{};
        if (!f11_zone_power(0u, 0u, plant.actual.thrust, plant.actual.tilt,
                            x.lanes[0].air.axial_speed_mps, zones))
            return false;
        for (double kw : zones)
            energy -= kw * F11_DT / 3600.;
        peak_h = std::max(peak_h, std::abs(plant.body.p[2] + 45.));
        peak_speed = std::max(peak_speed, std::abs(loads.speed - 60.));
        peak_yaw = std::max(peak_yaw, std::abs(plant.body.omega[2]));
        for (double rate : plant.body.omega)
            peak_rate = std::max(peak_rate, std::abs(rate));
    }
    std::fprintf(stderr, "%s motor=%d detect_ms=%u peak_h=%.4f peak_tas=%.4f rate=%.5f yaw_rate=%.5f "
                "north=%.1f east=%.1f stable=%u carried=%u holds=%u derated=%u\n",
                c.name, c.motor, detected ? (detected - onset) * 5u : 0u, peak_h, peak_speed, peak_rate,
                peak_yaw, plant.body.p[0], plant.body.p[1], stable, carried, holds, derated);
    return !c.approach && !c.trip && !c.depleted && peak_h < 2. && peak_rate < .35 && peak_speed < 5. &&
           (!c.stagger || carried == 59u) && (!c.warm || (c.motor < 0 ? holds : derated) >= 200u) &&
           (c.motor < 0 || (detected > onset && detected <= onset + 8u && stable >= 100u));
}
} // namespace

int main(int argc, char **argv)
{
    const bool csv = argc == 2 && std::string_view(argv[1]) == "--csv";
    if (argc != 1 && !csv)
        return 2;
    if (csv)
        std::puts("case,motor,frame,time_s,injected_mask,isolated_mask,north_m,east_m,height_m,"
                  "tas_mps,pitch_rate_rad_s,yaw_rate_rad_s,measured_n,command_n");
    bool ok = true;
    const auto check = [&](Case c) {
        if (!run(c, csv)) {
            std::fprintf(stderr, "FAIL %s motor=%d\n", c.name, c.motor);
            ok = false;
        }
    };
    check({"stagger-gust", -1, .130, 2., .05, .045, true, true});
    check({"reserve-trim", -1, .134});
    for (int motor = 0; motor < 6; ++motor)
        check({"loss", motor, .130});
    check({"slow-gust", 2, .134, -2., .1, .060});
    check({"warm-home", 1, .134, 0., .05, .045, false, true, false, false, true});
    check({"thermal-stop", 3, .130, 0., .05, .045, false, false, true});
    check({"low-energy", 4, .130, 0., .05, .045, false, false, false, true});
    check({.name = "arrival", .motor = 0, .pitch = .130, .approach = true});
    return ok && std::fflush(stdout) == 0 ? 0 : 1;
}
