// SPDX-License-Identifier: GPL-3.0-or-later
// The moment policy runs on the complete winning command, using each lane's own sample.
#include "FlightController.hpp"
#include "MomentGuard.hpp"
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr double station_n = aircraft.mass_kg * F11_G / 6.;

struct Sample {
    FlightPlan plan{.count = 2,
                    .cruise_ground_speed_mps = 60.,
                    .min_projected_support = .95,
                    .moment_floor = {100., 100., 60.}};
    Actuators previous{};
    SensorFrame frame{};
    FlightController producer{}, before{};
    FlightOutput out{};

    Sample()
    {
        plan.waypoints[0].height_m = 12.;
        plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
        previous.thrust_newtons.fill(station_n);
        for (auto& lane : frame.lanes) {
            lane.qualified = true;
            lane.navigation.position_m.down = -12.;
            lane.air.density_kg_m3 = 1.225;
            lane.measured = previous;
        }
    }
    void turn(unsigned i, double rate = .001)
    {
        frame.lanes[i].navigation.angular_rate_rad_s.down = rate;
    }
    void accept()
    {
        for (auto *controller : {&producer, &before})
            assert(controller->start(aircraft, plan, previous, 0u, 0u) == StartStatus::Ready);
        const auto decision = producer.update(frame, out);
        assert(decision.accepted() && out.selected_lane < lane_count);
        assert(before.confirms_vector(frame, out) && before.confirms_moments(frame, out));
        assert(producer.confirms_feedback(frame, out));
        assert(!producer.confirms_moments(frame, out));
    }
    void reject(auto edit) const
    {
        auto altered = out;
        edit(altered);
        assert(!before.confirms_moments(frame, altered));
        assert(!producer.confirms_feedback(frame, altered));
    }
};

void direction()
{
    for (const double sign : {-1., 1.}) {
        Sample x;
        for (unsigned i = 0; i < lane_count; ++i)
            x.turn(i, sign * .001);
        x.accept();
        assert(x.out.voting_mask == 7u && x.out.moment_hold);
        for (const auto& row : x.out.feedback.lane) {
            assert(row.moments.status == F11_MOMENT_SOLVED);
            assert(row.moments.negative_mask == (sign > 0. ? 4u : 0u));
            assert(row.moments.positive_mask == (sign < 0. ? 4u : 0u));
            assert(row.blocked_rate_axes == 4u && !row.limited);
            assert(std::abs(row.residual[3]) < .01);
        }
        x.reject([](auto& y) { y.moment_hold = false; });
        x.reject([](auto& y) { y.feedback.lane[1].moments.negative_mask ^= 4u; });
        x.reject([](auto& y) { y.feedback.lane[2].moments.positive_nm[2] += .1; });
        x.reject([](auto& y) { y.feedback.lane[0].moments.protected_up_n += .1; });
        auto advancing = x.out;
        advancing.energy_weight = .01;
        assert(!x.before.confirms_moments(x.frame, advancing));
    }
}

void minority()
{
    for (unsigned odd = 0; odd < lane_count; ++odd) {
        const unsigned bit = 1u << odd;
        for (const bool two_short : {false, true}) {
            Sample x;
            for (unsigned i = 0; i < lane_count; ++i)
                if ((i == odd) != two_short)
                    x.turn(i);
            x.accept();
            // The sole mismatching lane may neither force nor release a hold.
            assert(x.out.moment_hold == two_short && x.out.isolated_mask == bit);
            assert(x.out.voting_mask == (7u ^ bit) && x.out.feedback.tracking_mask == (7u ^ bit));
            assert(same_moments(x.out.feedback.lane[odd].moments, {}));
            x.reject([odd](auto& y) { y.feedback.lane[odd].moments.positive_nm[0] = 1.; });
        }
    }
}

void final_pair()
{
    Sample x;
    x.frame.lanes[2].qualified = false;
    x.turn(0);
    x.accept();
    assert(x.out.voting_mask == 3u && x.out.isolated_mask == 4u);
    assert(x.out.moment_hold && x.out.crossing_rule == F11_GATE_MOMENTS);
    assert(x.out.realigned_mask == 2u);
    // Whichever proposal wins, both tracking lanes see exactly the
    // selected split. Their own rate errors and residuals can differ.
    const auto& a = x.out.feedback.lane[0];
    const auto& b = x.out.feedback.lane[1];
    assert(same_moments(a.moments, b.moments));
    assert(a.demand[3] != b.demand[3] && a.residual[3] != b.residual[3]);
    assert(std::abs((a.demand[3] - a.residual[3]) - (b.demand[3] - b.residual[3])) < 1.e-8);
    assert(!moment_short(b.moments) || ((a.blocked_rate_axes & 4u) && !b.blocked_rate_axes));
}

void actual_motion_box()
{
    Sample x;
    x.frame.thrust_limits = ThrustLimits::uniform(station_n);
    x.accept();
    const auto& report = x.out.feedback.lane[x.out.selected_lane];
    assert(!report.limited && report.moments.status == F11_MOMENT_SOLVED);
    assert(x.out.moment_hold && report.moments.negative_mask == 7u &&
           report.moments.positive_mask == 7u);
    for (unsigned i = 0; i < 3u; ++i) {
        assert(report.moments.negative_nm[i] < 1.e-6);
        assert(report.moments.positive_nm[i] < 1.e-6);
    }
    auto no_cap = x.frame;
    no_cap.thrust_limits.reset();
    assert(!x.before.confirms_moments(no_cap, x.out));
    assert(!x.producer.confirms_feedback(no_cap, x.out));
}

void disabled_and_invalid()
{
    Sample legacy;
    legacy.plan.moment_floor = {};
    legacy.turn(0);
    legacy.accept();
    assert(!legacy.out.moment_hold && legacy.out.voting_mask == 7u);
    for (const auto& lane : legacy.out.feedback.lane)
        assert(same_moments(lane.moments, {}));
    legacy.reject([](auto& y) { y.moment_hold = true; });
    for (double floor : {0., -1., .009, 100001., std::numeric_limits<double>::quiet_NaN()}) {
        Sample x;
        x.plan.moment_floor.pitch_nm = floor;
        assert(x.producer.start(aircraft, x.plan, x.previous, 0u, 0u) == StartStatus::InvalidRoute);
        assert(!x.producer.active());
    }
    Sample scalar;
    scalar.plan.min_projected_support = 0.;
    assert(scalar.producer.start(aircraft, scalar.plan, scalar.previous, 0u, 0u) ==
           StartStatus::InvalidRoute);
}

void simultaneous()
{
    const auto load = [](Sample& x, double factor) {
        x.plan.moment_floor = {900. * factor, 325. * factor, 25. * factor, 1u};
        for (auto& lane : x.frame.lanes)
            lane.navigation.angular_rate_rad_s = {.0004, .0003, .0002};
        x.accept();
    };

    Sample clear, held, partial;
    load(clear, 1.);
    const auto& full = clear.out.feedback.lane[0];
    const double scale = full.moments.box.minimum_scale;
    assert(scale > 1.25 && scale < 1.27 && !clear.out.moment_hold);
    assert(!full.moments.box.short_corners && !full.rate_budget.limited_mask);
    assert(full.rate_budget.growth_fraction == 1. && !full.blocked_rate_axes);

    load(held, 2.);
    for (const auto& lane : held.out.feedback.lane) {
        const auto& m = lane.moments;
        assert(m.status == F11_MOMENT_SOLVED && m.box.active);
        assert(!m.negative_mask && !m.positive_mask && !lane.limited);
        assert(std::abs(2. * m.box.minimum_scale - scale) < 1.e-10);
        assert(m.box.short_corners == 255u && held.out.moment_hold);
        assert(lane.rate_budget.growth_fraction == 0. && lane.rate_budget.limited_mask == 7u);
        assert(!lane.rate_budget.unwind_exceeded_mask && lane.blocked_rate_axes == 7u);
    }
    held.reject([](auto& y) { y.feedback.lane[1].moments.box.scale[6] += .001; });
    held.reject([](auto& y) { y.feedback.lane[2].moments.box.floor_nm[2] -= .01; });
    held.reject([](auto& y) { y.feedback.lane[0].moments.box.short_corners = 0u; });
    held.reject([](auto& y) { y.feedback.lane[1].moments.box.minimum_scale = 1.; });

    // Leave a little headroom, but less than the free integrator step.
    // All three additions must use the same fraction, without a hold.
    load(partial, scale / 1.00001);
    const auto& row = partial.out.feedback.lane[0];
    const auto& r = row.rate_budget;
    assert(!partial.out.moment_hold && !row.moments.box.short_corners);
    assert(r.growth_fraction > 0. && r.growth_fraction < .5);
    assert(r.limited_mask == 7u && row.blocked_rate_axes == 7u);
    auto changed = partial.out;
    changed.feedback.lane[2].rate_budget.growth_fraction = 1.;
    assert(!partial.producer.confirms_feedback(partial.frame, changed));
    changed = partial.out;
    changed.feedback.lane[1].rate_budget.unwind_exceeded_mask = 1u;
    assert(!partial.producer.confirms_feedback(partial.frame, changed));
}

void invalid_joint_settings()
{
    for (const auto floor : {OtMomentFloor{0., 0., 0., 1u}, OtMomentFloor{40., 50., 60., 2u}}) {
        Sample x;
        x.plan.moment_floor = floor;
        assert(x.producer.start(aircraft, x.plan, x.previous, 0u, 0u) == StartStatus::InvalidRoute);
    }
}
} // namespace

int main()
{
    direction();
    minority();
    final_pair();
    actual_motion_box();
    disabled_and_invalid();
    simultaneous();
    invalid_joint_settings();
}
