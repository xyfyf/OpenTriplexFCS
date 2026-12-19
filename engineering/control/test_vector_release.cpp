// SPDX-License-Identifier: GPL-3.0-or-later
// 仅以固定观测驱动公开入口，复核方保留上帧状态。
#include "FlightController.hpp"
#include "VectorSupport.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <numeric>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr double weight_n = aircraft.mass_kg * F11_G;
constexpr double hover_n = weight_n / static_cast<double>(F11_STATIONS);

FlightPlan route(double floor)
{
    FlightPlan plan{.count = 2, .cruise_ground_speed_mps = 60., .min_projected_support = floor};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    return plan;
}

struct Release {
    FlightController producer{}, reviewer{};
    SensorFrame frame{};
    Actuators previous{};
    FlightOutput out{};

    explicit Release(double floor = .95, double initial_tilt = .03)
    {
        previous.thrust_newtons.fill(hover_n);
        previous.tilt_radians.fill(initial_tilt);
        for (auto *controller : {&producer, &reviewer})
            assert(controller->start(aircraft, route(floor), previous, 0, 0) == StartStatus::Ready);
        frame.thrust_limits = ThrustLimits::uniform(7000.);
        frame.thrust_limits->upper_n[1] = hover_n + 50.;
        frame.thrust_limits->upper_n[4] = hover_n + 70.;
        for (unsigned i = 0; i < lane_count; ++i) {
            auto& lane = frame.lanes[i];
            lane.qualified = true;
            lane.navigation.position_m.down = -12.;
            lane.air.density_kg_m3 = 1.225;
            lane.measured = previous;
            // Two asymmetric nacelles. Small differences between lanes
            // make the selected readback observable in the report.
            lane.measured.tilt_radians[1] = .013 + .0001 * i;
            lane.measured.tilt_radians[4] = .047;
            lane.measured.thrust_newtons[1] += 25.;
            lane.measured.thrust_newtons[4] -= 10.;
        }
    }

    void produce(unsigned expected_votes = 7u)
    {
        for (auto& lane : frame.lanes) {
            lane.frame = frame.number;
            lane.air.time_us = lane.navigation.time_us = lane.readback_time_us = frame.release_us;
        }
        assert(producer.update(frame, out).accepted());
        assert(out.voting_mask == expected_votes && out.selected_lane < lane_count);
        assert(out.voting_mask & (1u << out.selected_lane));
        assert(out.command.follows(previous, out.mode));
        assert(reviewer.confirms_vector(frame, out));
        assert(reviewer.confirms_slip(frame, out));
        assert(reviewer.confirms_climb(frame, out));
        assert(producer.confirms_feedback(frame, out));
        auto altered = out;
        altered.feedback.lane[out.selected_lane].force.along.requested_n += 1.;
        assert(!producer.confirms_feedback(frame, altered));
        altered = out;
        altered.feedback.lane[(out.selected_lane + 1u) % 3u].climb.ceiling_mps += .1;
        assert(!producer.confirms_feedback(frame, altered));
    }

    void reject_output(auto edit) const
    {
        auto changed = out;
        edit(changed);
        assert(!reviewer.confirms_vector(frame, changed));
    }

    void reject_frame(auto edit) const
    {
        auto changed = frame;
        edit(changed);
        assert(!reviewer.confirms_vector(changed, out));
    }

    void commit()
    {
        FlightOutput checked{};
        assert(reviewer.update(frame, checked).accepted());
        assert(checked.selected_lane == out.selected_lane &&
               checked.voting_mask == out.voting_mask);
        assert(checked.command.thrust_newtons == out.command.thrust_newtons);
        assert(checked.command.tilt_radians == out.command.tilt_radians);
        assert(same_vector_report(checked.thrust_vector, out.thrust_vector));
        assert(!reviewer.confirms_vector(frame, out));
        previous = out.command;
        ++frame.number;
        frame.release_us += FlightController::period_us;
    }
};
// These observations are level and aligned with north. Direct sums using
// the selected readback provide an oracle separate from assess_vector().
void check_forces(const Release& test)
{
    const auto& out = test.out;
    const auto& vector = out.thrust_vector;
    const auto& measured = test.frame.lanes[out.selected_lane].measured;
    const auto& issued = out.command.thrust_newtons;
    assert(vector.flags & OT_VECTOR_ACTIVE);
    assert(vector.previous_tilt_rad == test.previous.tilt_radians[0]);
    assert(vector.total_n == std::accumulate(issued.begin(), issued.end(), 0.));
    assert(vector.course_rad == 0. && vector.floor_fraction == .95);
    double measured_up = 0., measured_along = 0., allocated_up = 0., allocated_along = 0.;
    double allowed_up = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        assert(out.command.tilt_radians[i] == vector.allowed_tilt_rad);
        const double up = std::cos(measured.tilt_radians[i]);
        const double along = std::sin(measured.tilt_radians[i]);
        measured_up += measured.thrust_newtons[i] * up;
        measured_along += measured.thrust_newtons[i] * along;
        allocated_up += issued[i] * up;
        allocated_along += issued[i] * along;
        allowed_up += issued[i] * std::min(up, std::cos(out.command.tilt_radians[i]));
    }
    assert(std::abs(vector.measured_up_n - measured_up) < 1.e-8);
    assert(std::abs(vector.measured_along_n - measured_along) < 1.e-8);
    assert(std::abs(vector.allocated_up_n - allocated_up) < 1.e-8);
    assert(std::abs(vector.allocated_along_n - allocated_along) < 1.e-8);
    assert(std::abs(vector.allowed_up_n - allowed_up) < 1.e-8);
    assert(std::abs(vector.margin_n - (allowed_up - .95 * weight_n)) < 1.e-8);
    assert(vector.margin_n > 0. && !(out.protection_flags & OT_VECTOR_LIMIT));
}

void contradictory_data(const Release& test)
{
    test.reject_output([](auto& x) { x.thrust_vector = {}; });
    test.reject_output([](auto& x) { x.thrust_vector.margin_n += .1; });
    test.reject_output([](auto& x) { x.thrust_vector.max_up_n += .1; });
    test.reject_output([](auto& x) { x.thrust_vector.max_along_n += .1; });
    test.reject_output([](auto& x) { x.thrust_vector.proposed_tilt_rad += .0001; });
    test.reject_output([](auto& x) { x.command.tilt_radians[3] += .0001; });
    test.reject_output([](auto& x) {
        x.thrust_vector.allowed_tilt_rad += .0001;
        x.command.tilt_radians.fill(x.thrust_vector.allowed_tilt_rad);
    });
    test.reject_output([](auto& x) { x.command.thrust_newtons[2] += .1; });
    // Move load between unequal measured angles, preserving total thrust.
    test.reject_output([](auto& x) {
        x.command.thrust_newtons[1] += .1;
        x.command.thrust_newtons[0] -= .1;
    });
    test.reject_output([](auto& x) { x.thrust_bound_n += 1.; });
    test.reject_output([](auto& x) { x.capped_stations ^= 1u; });
    test.reject_output([](auto& x) { x.binding_stations ^= 1u; });
    test.reject_output([](auto& x) { x.wing.measured_rotor_fraction += .01; });
    test.reject_output([](auto& x) { x.wing.combined_support_fraction += .01; });
    test.reject_output(
        [](auto& x) { x.wing.level_support_possible = !x.wing.level_support_possible; });
    test.reject_output([](auto& x) { x.protection_flags |= OT_VECTOR_LIMIT; });
    test.reject_output([](auto& x) { x.selected_lane = (x.selected_lane + 1u) % lane_count; });
    test.reject_output([](auto& x) { x.selected_lane = lane_count; });
    test.reject_output([](auto& x) { x.voting_mask &= ~(1u << x.selected_lane); });
    test.reject_frame([](auto& x) { x.thrust_limits.reset(); });
    test.reject_frame([](auto& x) { x.thrust_limits->upper_n[1] += .5; });
    const auto selected = test.out.selected_lane;
    test.reject_frame([&](auto& x) { x.lanes[selected].qualified = false; });
    test.reject_frame([&](auto& x) { x.lanes[(selected + 1u) % lane_count].qualified = false; });
    test.reject_frame([&](auto& x) { ++x.lanes[(selected + 2u) % lane_count].frame; });
    test.reject_frame(
        [&](auto& x) { x.lanes[(selected + 1u) % lane_count].measured.tilt_radians[4] = 1.6; });
    test.reject_frame([&](auto& x) {
        for (unsigned i = 0; i < lane_count; ++i)
            if (i != selected)
                x.lanes[i].measured.thrust_newtons.fill(.94 * hover_n);
    });
    test.reject_frame([&](auto& x) { x.lanes[selected].measured.tilt_radians[4] += .001; });
    test.reject_frame([&](auto& x) { x.lanes[selected].measured.thrust_newtons[1] -= 1.; });
    test.reject_frame([&](auto& x) { x.lanes[selected].air.wing_support_fraction += .001; });
    test.reject_frame([&](auto& x) {
        x.lanes[selected].navigation.attitude = {std::cos(.001), 0., std::sin(.001), 0.};
    });
    assert(test.reviewer.confirms_vector(test.frame, test.out));
}

void triplex_and_return()
{
    Release test;
    test.produce();
    assert(test.out.capped_stations == ((1u << 1) | (1u << 4)));
    assert(test.out.binding_stations == (1u << 4));
    assert(std::abs(test.out.thrust_bound_n - (weight_n + 4. * F11_THRUST_STEP_N + 120.)) < 1.e-8);
    check_forces(test);
    contradictory_data(test);
    test.commit();

    const unsigned lost = test.out.selected_lane;
    const unsigned pair = 7u ^ (1u << lost);
    test.frame.lanes[lost].qualified = false;
    test.produce(pair);
    assert(test.out.selected_lane != lost);
    check_forces(test);
    test.commit();

    test.frame.request_return = true;
    test.produce(pair);
    assert(test.out.returning && test.out.route_phase >= OT_BRAKE);
    const auto& back = test.out.thrust_vector;
    assert((back.flags & OT_VECTOR_BACK) && !(back.flags & OT_VECTOR_HELD));
    assert(back.allowed_tilt_rad == back.proposed_tilt_rad &&
           back.allowed_tilt_rad < back.previous_tilt_rad);
    check_forces(test);
    test.reject_output([](auto& x) {
        x.thrust_vector.proposed_tilt_rad = x.thrust_vector.previous_tilt_rad + .0001;
    });
    test.commit();
}

void return_across_threshold(double floor, double tilt, double skew)
{
    for (const unsigned low : {0u, 1u}) {
        Release test(floor, tilt);
        test.produce();
        test.commit();
        test.frame.request_return = true;
        test.frame.lanes[2].qualified = false;
        for (unsigned i = 0; i < 2; ++i) {
            auto& feedback = test.frame.lanes[i].measured;
            feedback.tilt_radians.fill(tilt);
            feedback.tilt_radians[1] += skew;
            feedback.tilt_radians[4] -= skew;
            const double projection =
                4. * std::cos(tilt) + std::cos(tilt + skew) + std::cos(tilt - skew);
            feedback.thrust_newtons.fill(floor * weight_n / projection + (i == low ? -2. : 2.));
        }
        test.produce(3u);
        const auto& out = test.out;
        assert(out.selected_lane == low && out.mode == OT_DECELERATE);
        assert(out.protection_flags & OT_ROTOR_SHORTFALL);
        assert(out.wing.combined_support_fraction < floor);
        const auto& v = out.thrust_vector;
        assert(v.flags & OT_VECTOR_ACTIVE);
        assert(v.allowed_tilt_rad <= v.previous_tilt_rad);
        if (skew > 0.) {
            assert((v.flags & OT_VECTOR_SHORT) && (v.flags & OT_VECTOR_TOTAL));
            assert(v.margin_n < 0.);
        } else
            assert(v.margin_n > 0.);
        assert(!(out.wing.reload.flags & OT_RELOAD_RELEASE));
        test.commit();
    }
}

void stationary_return()
{
    for (const unsigned low : {0u, 1u}) {
        Release test(.95, 0.);
        test.frame.request_return = true;
        test.frame.lanes[2].qualified = false;
        for (unsigned i = 0; i < 2; ++i) {
            auto& feedback = test.frame.lanes[i].measured;
            feedback.tilt_radians.fill(0.);
            feedback.thrust_newtons.fill(.95 * hover_n + (i == low ? -2. : 2.));
        }
        // Preserve the conservative hold without inventing a completed
        // rotor takeover. The same pair cannot start forward transfer.
        auto forward = test.frame;
        forward.request_return = false;
        assert(test.producer.update(forward, test.out).status == FrameStatus::NoConsensus);
        test.produce(3u);
        const auto& out = test.out;
        assert(out.selected_lane == low && out.mode == OT_ROTOR);
        assert(out.route_phase == OT_HOLD && !out.wing.reload.flags);
        assert(out.protection_flags & OT_ROTOR_SHORTFALL);
        assert(out.command.tilt_radians[0] == 0. && out.target_ground_speed_mps == 0.);
        test.commit();
    }
}

void supporter_tilt_ceiling()
{
    for (const unsigned strict : {0u, 1u}) {
        Release test;
        constexpr double maximum = .0304;
        test.frame.thrust_limits = ThrustLimits::uniform(hover_n / std::cos(maximum));
        test.frame.lanes[2].qualified = false;
        for (unsigned i = 0; i < 2; ++i) {
            auto& lane = test.frame.lanes[i];
            lane.measured.tilt_radians.fill(.03);
            lane.measured.thrust_newtons.fill(hover_n);
            lane.navigation.velocity_mps.north = -1.;
            lane.navigation.position_m.north = -1.;
            lane.air.wing_support_fraction = i == strict ? 0. : .001;
        }
        test.produce(3u);
        assert(test.out.selected_lane == strict);
        assert(std::abs(test.out.command.tilt_radians[0] - maximum) < 1.e-12);
        test.commit();
    }
}

void unequal_deficits()
{
    // The upper reading needs more total thrust. The lower reading can
    // still improve its split at the same total. Only the latter lane's
    // whole proposal improves the deficit as seen by the other lane.
    for (const unsigned low : {0u, 1u}) {
        Release test(1.);
        for (auto& lane : test.frame.lanes)
            lane.measured.thrust_newtons.fill(.94 * hover_n);
        test.produce();
        test.commit();
        test.frame.request_return = true;
        test.frame.lanes[2].qualified = false;
        for (unsigned i = 0; i < 2; ++i) {
            auto& feedback = test.frame.lanes[i].measured;
            feedback.tilt_radians.fill(.03);
            feedback.tilt_radians[1] = i == low ? .026 : .034;
            feedback.tilt_radians[4] = i == low ? .034 : .026;
            const double projection = 4. * std::cos(.03) + std::cos(.034) + std::cos(.026);
            feedback.thrust_newtons.fill(weight_n / projection + (i == low ? -2. : 2.));
        }
        test.produce(3u);
        const auto& v = test.out.thrust_vector;
        assert(test.out.selected_lane == low && test.out.mode == OT_DECELERATE);
        assert(test.out.protection_flags & OT_ROTOR_SHORTFALL);
        assert((v.flags & OT_VECTOR_SHORT) && (v.flags & OT_VECTOR_SPLIT));
        assert(v.margin_n < 0. && v.margin_n > -.1);
        test.commit();
    }
}

void low_readback_override()
{
    Release test;
    for (auto& lane : test.frame.lanes) {
        lane.measured.tilt_radians.fill(.03);
        lane.measured.thrust_newtons.fill(.94 * hover_n);
    }
    test.produce();
    assert(test.out.protection_flags & OT_ROTOR_SHORTFALL);
    const auto& lane = test.frame.lanes[test.out.selected_lane];
    const auto forged = assess_vector({.attitude = lane.navigation.attitude,
                                       .measured = lane.measured,
                                       .previous = test.previous,
                                       .allocated_thrust_n = test.out.command.thrust_newtons,
                                       .limits = test.frame.thrust_limits,
                                       .course_rad = 0.,
                                       .mass_kg = aircraft.mass_kg,
                                       .floor_fraction = .95,
                                       .proposed_tilt_rad = .031});
    assert(forged && !vector_limited(*forged) && forged->margin_n > 0.);
    for (const double ceiling : {.03, .031})
        test.reject_output([&](auto& x) {
            x.thrust_vector = *forged;
            x.command.tilt_radians.fill(forged->allowed_tilt_rad);
            x.wing.tilt_ceiling_rad = ceiling;
        });
    test.reject_output(
        [](auto& x) { x.wing.tilt_ceiling_rad = std::numeric_limits<double>::quiet_NaN(); });
}

void insufficient_force()
{
    Release limited(1.);
    for (auto& lane : limited.frame.lanes)
        lane.measured.thrust_newtons.fill(hover_n - 30.);
    limited.produce();
    const auto& out = limited.out;
    assert(out.wing.combined_support_fraction < 1.);
    assert(out.protection_flags & OT_ROTOR_SHORTFALL);
    assert(out.protection_flags & OT_VECTOR_LIMIT);
    assert(out.thrust_vector.flags & OT_VECTOR_SHORT);
    assert(out.thrust_vector.flags & OT_VECTOR_TOTAL);
    assert(out.thrust_vector.margin_n < 0.);
    limited.reject_output([](auto& x) { x.energy_weight = .1; });
    limited.reject_output([](auto& x) { x.mode = OT_WING; });
    limited.reject_output([](auto& x) { x.protection_flags &= ~unsigned(OT_ROTOR_SHORTFALL); });
    limited.reject_output([](auto& x) { x.protection_flags &= ~unsigned(OT_VECTOR_LIMIT); });
    limited.reject_output([](auto& x) { x.thrust_vector.flags &= ~unsigned(OT_VECTOR_SHORT); });
}

void forward_limit()
{
    // No external thrust ceilings. Measured support is sufficient but
    // the allocated split has no spare force for the forward proposal.
    Release held(1., 0.);
    held.frame.thrust_limits.reset();
    for (auto& lane : held.frame.lanes) {
        lane.measured.tilt_radians.fill(0.);
        lane.measured.thrust_newtons.fill(hover_n + 30.);
        lane.navigation.velocity_mps.north = -.3;
        lane.navigation.position_m.north = -1.;
    }
    held.produce();
    const auto& v = held.out.thrust_vector;
    assert((v.flags & OT_VECTOR_HELD) && !(v.flags & OT_VECTOR_SHORT));
    assert(v.proposed_tilt_rad > v.allowed_tilt_rad && v.margin_n >= 0.);
    assert(held.out.protection_flags & OT_VECTOR_LIMIT);
    assert(!(held.out.protection_flags & OT_ROTOR_SHORTFALL));
    assert(held.out.wing.tilt_ceiling_rad <= v.allowed_tilt_rad);
    held.reject_output(
        [](auto& x) { x.wing.tilt_ceiling_rad = x.thrust_vector.proposed_tilt_rad; });
    held.reject_output(
        [](auto& x) { x.command.tilt_radians.fill(x.thrust_vector.proposed_tilt_rad); });
}

void cruise_crosswind()
{
    auto plan = route(.90);
    plan.entry = Entry::Cruise;
    plan.waypoints[1].east_m = 1800.;
    const double course = std::atan2(1800., 4500.);
    const double heading = course + .10;
    const double cy = std::cos(.5 * heading), sy = std::sin(.5 * heading);
    const double cp = std::cos(.065), sp = std::sin(.065);
    Actuators previous{};
    previous.thrust_newtons.fill(740.);
    previous.tilt_radians.fill(F11_HALF_PI);
    previous.surface_radians = {0., 0., .11, .11};
    FlightController producer{}, reviewer{};
    for (auto *controller : {&producer, &reviewer})
        assert(controller->start(aircraft, plan, previous, 0, 0) == StartStatus::Ready);
    SensorFrame frame{};
    for (auto& lane : frame.lanes) {
        lane.qualified = true;
        lane.measured = previous;
        lane.navigation.position_m.down = -12.;
        lane.navigation.velocity_mps = {60. * std::cos(course), 60. * std::sin(course), 0.};
        lane.navigation.attitude = {cy * cp, -sy * sp, cy * sp, sy * cp};
        lane.air.density_kg_m3 = 1.225;
        lane.air.wing_support_fraction = .98;
        lane.air.axial_speed_mps = 60. * std::cos(.13);
        lane.air.wind_mps = {60. * (std::cos(course) - std::cos(heading)),
                             60. * (std::sin(course) - std::sin(heading)), 0.};
    }
    FlightOutput out{};
    assert(producer.update(frame, out).accepted());
    assert(out.route_phase == OT_ENROUTE && out.voting_mask == 7u &&
           out.selected_lane < lane_count);
    assert(reviewer.confirms_vector(frame, out));
    assert(reviewer.confirms_slip(frame, out) && reviewer.confirms_climb(frame, out));
    auto forged = out;
    forged.wing.slip.previous_yaw_residual_nm += 1.;
    assert(!reviewer.confirms_slip(frame, forged));
    forged = out;
    forged.wing.measured_protection |= OT_OVERSPEED;
    assert(!reviewer.confirms_climb(frame, forged));
    forged = out;
    forged.wing.energy_error_j_kg += 1.;
    assert(!reviewer.confirms_climb(frame, forged));
    forged = out;
    forged.wing.climb_feed_mps2 += .01;
    assert(!reviewer.confirms_climb(frame, forged));
    forged = out;
    forged.wing.slip.pressure_pa += 1.;
    assert(!reviewer.confirms_slip(frame, forged));
    const auto& v = out.thrust_vector;
    assert(std::abs(v.course_rad - course) < 1.e-12 && v.floor_fraction == .90);
    assert(std::abs(v.allocated_right_n - v.total_n * std::cos(.13) * std::sin(.10)) < 1.e-8);

    // Even a self-consistent report using the crabbed nose direction
    // instead of the compiled tangent must fail the route check.
    const auto& lane = frame.lanes[out.selected_lane];
    const auto wrong = assess_vector({.attitude = lane.navigation.attitude,
                                      .measured = lane.measured,
                                      .previous = previous,
                                      .allocated_thrust_n = out.command.thrust_newtons,
                                      .course_rad = heading,
                                      .mass_kg = aircraft.mass_kg,
                                      .wing_fraction = lane.air.wing_support_fraction,
                                      .floor_fraction = plan.min_projected_support,
                                      .proposed_tilt_rad = v.proposed_tilt_rad});
    assert(wrong && std::abs(wrong->allocated_right_n) < 1.e-8);
    out.wing.path_course_rad = heading;
    out.thrust_vector = *wrong;
    assert(!reviewer.confirms_vector(frame, out));
}

void disabled_and_invalid()
{
    Release disabled(0.);
    disabled.produce();
    assert(same_vector_report(disabled.out.thrust_vector, {}));
    disabled.reject_output([](auto& x) { x.thrust_vector.flags = OT_VECTOR_ACTIVE; });
    disabled.reject_output([](auto& x) { x.thrust_vector.total_n = 1.; });
    disabled.reject_output([](auto& x) { x.protection_flags |= OT_VECTOR_LIMIT; });
    for (double floor : {-.1, .8999, 1.0001, std::numeric_limits<double>::quiet_NaN()}) {
        FlightController controller{};
        assert(controller.start(aircraft, route(floor), disabled.previous, 0, 0) ==
               StartStatus::InvalidRoute);
        assert(!controller.active());
    }
}
} // namespace

int main()
{
    triplex_and_return();
    return_across_threshold(.95, .03, 0.);
    return_across_threshold(.95, 0., 0.);
    return_across_threshold(1., .03, .003);
    unequal_deficits();
    supporter_tilt_ceiling();
    stationary_return();
    low_readback_override();
    insufficient_force();
    forward_limit();
    cruise_crosswind();
    disabled_and_invalid();
}
