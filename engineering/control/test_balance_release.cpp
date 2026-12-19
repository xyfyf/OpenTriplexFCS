// SPDX-License-Identifier: GPL-3.0-or-later
// Raw single-frame law and three-lane publication, including the independent recheck.
#include "BalanceDirector.hpp"
#include "FlightController.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;

struct Point {
    F11Flight flight{
        .request = {.intent = OT_OUTBOUND, .path = {.kind = OT_LINE}, .min_projected_support = 1.}};
    F11Sense sample{.density = 1.225, .mass = 2400.};
    F11Target target{.altitude = 12.};
    F11Law state{};
    F11Action result{};

    Point(double speed, double angle, double skew, unsigned pair, double roll_rate,
          double pitch = 0., double trim = 0.)
    {
        sample.speed = speed;
        sample.nav.p[2] = -12.;
        sample.nav.q[0] = std::cos(.5 * pitch);
        sample.nav.q[2] = std::sin(.5 * pitch);
        sample.nav.omega[0] = roll_rate;
        state.pitch_ref = pitch;
        target.speed = sample.nav.v[0] = speed / std::cos(pitch);
        sample.wing_fraction = speed < 10. ? 0. : speed * speed / 4100.;
        const double total = sample.mass * F11_G * (1. - sample.wing_fraction);
        const double station = total / (6. * std::cos(angle - pitch));
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            flight.previous.tilt[i] = angle - skew;
            flight.previous.thrust[i] = station;
            sample.feedback.tilt[i] = angle + (i == pair ? skew : i == pair + 3u ? -skew : 0.);
            sample.feedback.thrust[i] = station + 50.;
        }
        for (unsigned i : {2u, 3u})
            flight.previous.surface[i] = sample.feedback.surface[i] = trim;
    }

    void run(unsigned expected)
    {
        assert(f11_fly(&state, &sample, &target, &flight, &result));
        assert(result.balance.method == expected && state.steps == 1u);
        assert(f11_publication_ok(&sample, &flight, &result));
        if (expected == OT_BALANCE_NONE || expected == OT_BALANCE_UNCHANGED)
            return;
        const auto& b = result.balance;
        const auto& v = result.thrust_vector;
        assert(b.before_up_n < v.required_up_n && b.after_up_n >= v.required_up_n);
        assert(v.margin_n >= 0. && !(v.flags & OT_VECTOR_SHORT));
        assert(std::hypot(b.delta_along_n, b.delta_right_n) <= horizontal_transfer_budget_n);
        auto original = result;
        std::copy_n(b.original_thrust_n, F11_STATIONS, original.command.thrust);
        std::copy_n(b.original_surface_rad, F11_SURFACES, original.command.surface);
        // The same requested wrench and signed residual must reconstruct
        // from BOTH whole vectors. The original cannot be issued with
        // a report describing a recovered allocation.
        assert(f11_recheck(&sample, &original));
        assert(!f11_publication_ok(&sample, &flight, &original));
        assert(equivalent_efforts(sample, original.command, result.command));
        assert(std::equal(result.command.surface, result.command.surface + F11_SURFACES,
                          b.original_surface_rad) == (expected == OT_BALANCE_MOTORS));
        double before = 0., after = 0.;
        const double pitch = 2. * std::asin(sample.nav.q[2]);
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            const double lower = std::min(std::cos(sample.feedback.tilt[i] - pitch),
                                          std::cos(b.check_tilt_rad - pitch));
            before += lower * b.original_thrust_n[i];
            after += lower * result.command.thrust[i];
        }
        assert(std::abs(before - b.before_up_n) < 1.e-8);
        assert(std::abs(after - b.after_up_n) < 1.e-8);
    }

    void reject(auto corrupt) const
    {
        auto altered = result;
        corrupt(altered.balance);
        assert(!f11_publication_ok(&sample, &flight, &altered));
    }
};

void motor_only()
{
    Point p(0., .03, .005, 2u, .03);
    p.run(OT_BALANCE_MOTORS);
    p.reject([](auto& b) { b = {}; });
    p.reject([](auto& b) { b.method = OT_BALANCE_COORDINATED; });
    p.reject([](auto& b) { b.check_tilt_rad += .001; });
    p.reject([](auto& b) { b.before_up_n += .01; });
    p.reject([](auto& b) { b.after_up_n += .01; });
    p.reject([](auto& b) { b.original_thrust_n[1] -= 1.; });
    p.reject([](auto& b) { b.delta_right_n = std::numeric_limits<double>::quiet_NaN(); });

    Point high(60., .71, .017, 0u, -.03, .12, .104);
    high.run(OT_BALANCE_MOTORS);
    assert(high.result.balance.after_up_n - high.result.balance.before_up_n > 1.);
    // Repairing the deficit still does not authorize all requested tilt.
    assert(high.result.thrust_vector.flags & OT_VECTOR_HELD);
    assert(high.result.wing.flags & OT_VECTOR_LIMIT);
    assert(high.state.wing.blend == 0.);
}

void surface_assist()
{
    Point p(10., .42, .003, 1u, 0.);
    p.run(OT_BALANCE_COORDINATED);
    p.reject([](auto& b) { b.method = OT_BALANCE_MOTORS; });
    p.reject([](auto& b) { b.original_surface_rad[0] += .001; });
    p.reject([](auto& b) { b.original_surface_rad[3] += .01; });
    p.reject([](auto& b) { b.delta_along_n -= 1.; });
    p.reject([](auto& b) { b.check_tilt_rad = 0.; });
    // A damaged readback, even if still in travel, changes the actual moment.
    auto other = p.sample;
    other.feedback.tilt[4] += .001;
    assert(!f11_publication_ok(&other, &p.flight, &p.result));
}

void unchanged_and_disabled()
{
    Point blocked(0., .03, .008, 1u, 0.);
    for (double& tilt : blocked.flight.previous.tilt)
        tilt = .03;
    blocked.run(OT_BALANCE_UNCHANGED);
    blocked.reject([](auto& b) { b = {}; });
    assert(blocked.result.thrust_vector.flags & OT_VECTOR_SHORT);
    blocked.reject([](auto& b) { b.before_up_n = 1.; });
    blocked.reject([](auto& b) { b.method = OT_BALANCE_MOTORS; });

    Point disabled(10., .42, .003, 1u, 0.);
    disabled.flight.request.min_projected_support = 0.;
    disabled.run(OT_BALANCE_NONE);
    disabled.reject([](auto& b) { b.original_thrust_n[3] = 1.; });
}

void triplex()
{
    Point input(0., .03, .005, 2u, .03);
    FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60., .min_projected_support = 1.};
    route.waypoints[0].height_m = 12.;
    route.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    const Aircraft aircraft{.mass_kg = input.sample.mass};
    Actuators previous{};
    previous.thrust_newtons.fill(input.flight.previous.thrust[0]);
    previous.tilt_radians.fill(input.flight.previous.tilt[0]);
    FlightController pilot, reviewer;
    for (auto *controller : {&pilot, &reviewer})
        assert(controller->start(aircraft, route, previous, 0, 0) == StartStatus::Ready);
    SensorFrame frame{};
    for (auto& lane : frame.lanes) {
        lane.qualified = true;
        lane.navigation.position_m.down = -12.;
        lane.navigation.angular_rate_rad_s.forward = input.sample.nav.omega[0];
        lane.air.density_kg_m3 = input.sample.density;
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            lane.measured.tilt_radians[j] = input.sample.feedback.tilt[j];
            lane.measured.thrust_newtons[j] = input.sample.feedback.thrust[j];
        }
    }
    FlightOutput out{};
    assert(pilot.update(frame, out).accepted());
    assert(out.voting_mask == 7u && out.balance.method == OT_BALANCE_MOTORS);
    assert(reviewer.confirms_vector(frame, out));
    auto forged = out;
    forged.balance = {};
    assert(!reviewer.confirms_vector(frame, forged));
    forged = out;
    forged.balance.original_thrust_n[0] += .1;
    forged.balance.original_thrust_n[3] -= .1; // total unchanged, roll disturbed
    assert(!reviewer.confirms_vector(frame, forged));
    forged = out;
    forged.balance.delta_along_n += 1.;
    assert(!reviewer.confirms_vector(frame, forged));
    assert(reviewer.confirms_vector(frame, out));
}
} // namespace

int main()
{
    motor_only();
    surface_assist();
    unchanged_and_disabled();
    triplex();
}
