// SPDX-License-Identifier: GPL-3.0-or-later
// 固定三路观测 / Only the controller clock advances. There is no airframe model.
#include "FlightController.hpp"
#include "RateSchedule.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr Aircraft aircraft{.mass_kg = 2400.};
constexpr double dt = FlightController::period_us * 1.e-6;
constexpr auto schedule = example_rate_schedule;

void near(double value, double expected)
{
    assert(std::abs(value - expected) <= 1.e-11 * (1. + std::abs(expected)));
}

FlightPlan route(OtRateSchedule config, bool profile)
{
    FlightPlan plan{.count = 2, .cruise_ground_speed_mps = 60., .entry = Entry::Cruise};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
    plan.rate_schedule = config;
    if (profile)
        plan.attitude_limits = {1.2, 1.};
    return plan;
}

double fraction(double measured, double start, double full)
{
    const double x = std::clamp((measured - start) / (full - start), 0., 1.);
    return 3. * x * x - 2. * x * x * x;
}

// Three linear basis functions make it possible to check all five
// coefficients without calling the scheduler or its interpolation code.
void check_gains(const OtRateGains& gains, unsigned axis, double weight)
{
    const double rotor = std::max(0., 1. - 2. * weight);
    const double wing = std::max(0., 2. * weight - 1.);
    const double transfer = 1. - rotor - wing;
    for (auto field : {&OtRateGains::kp, &OtRateGains::ki, &OtRateGains::kd, &OtRateGains::kff,
                       &OtRateGains::cutoff_hz}) {
        const double expected = rotor * (schedule.rotor.axis[axis].*field) +
                                transfer * (schedule.transfer.axis[axis].*field) +
                                wing * (schedule.wing.axis[axis].*field);
        near(gains.*field, expected);
    }
}

void check_schedule(const LaneSample& lane, const FlightOutput& out, const OtRateHistory& last)
{
    const auto& report = out.rates.schedule;
    assert(report.flags & OT_RATE_SCHEDULE_ACTIVE);
    assert(bool(report.flags & OT_RATE_SCHEDULE_RESET) == !last.active);
    assert(same_rate_history(report.origin, last));
    assert(report.issued.active == 1u && report.issued.frame == out.frame);
    const double axial = lane.air.axial_speed_mps;
    const double pressure = .5 * lane.air.density_kg_m3 * axial * axial;
    const auto& tilts = lane.measured.tilt_radians;
    near(report.pressure_pa, pressure);
    near(report.pressure_fraction, fraction(pressure, schedule.start_pa, schedule.full_pa));
    near(report.tilt_fraction, fraction(*std::min_element(tilts.begin(), tilts.end()), .95, 1.46));
    near(report.support_fraction, fraction(lane.air.wing_support_fraction, .55, .85));
    const double authority[3] = {out.bank_weight, out.energy_weight, out.heading_weight};
    const bool held = report.flags & OT_RATE_SCHEDULE_HELD;
    for (unsigned i = 0; i < 3; ++i) {
        const double goal = std::min({authority[i], report.pressure_fraction,
                                      report.support_fraction, report.tilt_fraction});
        near(report.goal[i], goal);
        double weight = held ? 0. : goal;
        if (last.active) {
            const double step = goal - last.weight[i];
            const double rise = held ? 0. : dt * schedule.rise_per_s;
            weight = last.weight[i] + std::clamp(step, -dt * schedule.fall_per_s, rise);
        }
        near(report.issued.weight[i], weight);
        check_gains(report.gains.axis[i], i, weight);
        check_gains(out.rates.axis[i].gains, i, weight);
    }
}

void check_pid(const LaneSample& lane, const FlightOutput& out, const FlightOutput& previous)
{
    constexpr double inertia[3] = {4800., 6200., 8700.};
    const auto& gyro = lane.navigation.angular_rate_rad_s;
    const double omega[3] = {gyro.forward, gyro.right, gyro.down};
    const auto& feedback = out.feedback.lane[out.selected_lane];
    // The schedule follows the previous winner. The integral belongs to
    // this lane, including when a different proposal won the last ballot.
    const auto& prior = previous.feedback.lane[out.selected_lane];
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned j = (i + 1u) % 3u, k = (i + 2u) % 3u;
        const auto& a = out.rates.axis[i];
        const auto& g = a.gains;
        near(a.measured_rad_s, omega[i]);
        const double error = a.target_rad_s - omega[i];
        near(a.proportional_rad_s2, g.kp * error);
        near(a.retained_rad_s2, prior.integral_rad_s2[i] * (1. - dt / 4.));
        near(a.derivative_rad_s2, -g.kd * a.filtered_rad_s2);
        near(a.feedforward_rad_s2, g.kff * a.target_rad_s);
        const double fade = std::min(1., std::abs(error) / (i == 2u ? .24 : .60));
        const double bound = i == 2u ? .04 : .18;
        const double candidate = a.retained_rad_s2 + g.ki * dt * error * (1. - fade * fade);
        near(a.candidate_rad_s2, std::clamp(candidate, -bound, bound));
        near(a.acceleration_rad_s2, a.proportional_rad_s2 + a.retained_rad_s2 +
                                        a.derivative_rad_s2 + a.feedforward_rad_s2);
        near(a.gyroscopic_nm, (inertia[k] - inertia[j]) * omega[j] * omega[k]);
        near(a.demand_nm, inertia[i] * a.acceleration_rad_s2 + a.gyroscopic_nm);
        near(feedback.demand[i + 1u], a.demand_nm);
        if (!(feedback.blocked_rate_axes & (1u << i)))
            near(feedback.integral_rad_s2[i], a.candidate_rad_s2);
    }
}

struct Release {
    FlightController producer{}, reviewer{};
    Actuators trim{};
    SensorFrame frame{};
    FlightOutput out{}, previous{};
    bool enabled{};

    explicit Release(bool scheduled = true, bool profile = false, bool allocation = false)
        : enabled(scheduled)
    {
        trim.tilt_radians.fill(F11_HALF_PI);
        trim.thrust_newtons.fill(740.);
        trim.surface_radians = {0., 0., .11, .11};
        auto plan = route(enabled ? schedule : OtRateSchedule{}, profile);
        plan.schedule_allocation = allocation;
        frame.number = std::numeric_limits<FrameNumber>::max();
        for (auto *controller : {&producer, &reviewer})
            assert(controller->start(aircraft, plan, trim, frame.number, 0) == StartStatus::Ready);
        for (auto& lane : frame.lanes) {
            lane.qualified = true;
            lane.navigation.position_m.down = -12.;
            lane.navigation.velocity_mps.north = 60.;
            lane.navigation.attitude = {std::cos(.065), 0., std::sin(.065), 0.};
            lane.air.axial_speed_mps = 60. * std::cos(.13);
            lane.air.density_kg_m3 = 1.225;
            lane.air.wing_support_fraction = .98;
            lane.measured = trim;
        }
    }

    void produce(unsigned votes = 7u, unsigned reused = 0u)
    {
        for (unsigned i = 0; i < lane_count; ++i) {
            auto& lane = frame.lanes[i];
            lane.frame = frame.number;
            lane.air.time_us = lane.navigation.time_us = frame.release_us;
            if (!(reused & (1u << i)))
                lane.readback_time_us = frame.release_us;
        }
        assert(producer.update(frame, out).accepted());
        assert(out.voting_mask == votes && out.selected_lane < lane_count);
        assert(out.fresh_readback_mask == (votes & ~reused));
        assert(votes & (1u << out.selected_lane));
        assert(out.rates.active == 1u && out.rates.frame == frame.number);
        assert(reviewer.confirms_attitude(frame, out));
        assert(reviewer.confirms_rate(frame, out));
        assert(producer.confirms_feedback(frame, out));
        const auto& sample = frame.lanes[out.selected_lane];
        if (enabled)
            check_schedule(sample, out, previous.rates.schedule.issued);
        else
            assert(same_rate_schedule_report(out.rates.schedule, {}));
        check_pid(sample, out, previous);
    }

    void reject(auto edit) const
    {
        auto forged = out;
        edit(forged);
        assert(!reviewer.confirms_rate(frame, forged));
    }

    void commit()
    {
        FlightOutput checked{};
        assert(reviewer.update(frame, checked).accepted());
        assert(checked.selected_lane == out.selected_lane);
        assert(same_rate_schedule_report(checked.rates.schedule, out.rates.schedule));
        assert(!reviewer.confirms_rate(frame, out));
        previous = out;
        ++frame.number;
        frame.release_us += FlightController::period_us;
    }
};

void reject_corruption(const Release& t)
{
    t.reject([](auto& x) { x.rates.active = 0u; });
    t.reject([](auto& x) { ++x.rates.frame; });
    t.reject([](auto& x) { x.rates.schedule.flags ^= OT_RATE_SCHEDULE_HELD; });
    t.reject([](auto& x) { x.rates.schedule.pressure_pa += 1.; });
    t.reject([](auto& x) { x.rates.schedule.origin.weight[1] += .001; });
    t.reject([](auto& x) { x.rates.schedule.issued.weight[0] -= .001; });
    t.reject([](auto& x) { x.rates.schedule.goal[2] += .001; });
    t.reject([](auto& x) {
        x.rates.schedule.gains.axis[0].kp += .01;
        x.rates.axis[0].gains.kp = x.rates.schedule.gains.axis[0].kp;
    });
    for (unsigned i = 0; i < 3; ++i) {
        t.reject([i](auto& x) { x.rates.axis[i].gains.ki += .01; });
        for (auto field : {&F11RateAxis::command_rad_s, &F11RateAxis::target_rad_s,
                           &F11RateAxis::measured_rad_s, &F11RateAxis::filtered_rad_s2,
                           &F11RateAxis::proportional_rad_s2, &F11RateAxis::retained_rad_s2,
                           &F11RateAxis::derivative_rad_s2, &F11RateAxis::feedforward_rad_s2,
                           &F11RateAxis::candidate_rad_s2, &F11RateAxis::acceleration_rad_s2,
                           &F11RateAxis::gyroscopic_nm, &F11RateAxis::demand_nm})
            t.reject([=](auto& x) { x.rates.axis[i].*field += .001; });
        auto forged = t.out;
        forged.feedback.lane[t.out.selected_lane].integral_rad_s2[i] += .001;
        assert(!t.producer.confirms_feedback(t.frame, forged));
    }
    auto changed = t.frame;
    changed.lanes[t.out.selected_lane].navigation.angular_rate_rad_s.forward += .001;
    assert(!t.reviewer.confirms_rate(changed, t.out));
    changed = t.frame;
    changed.lanes[t.out.selected_lane].air.density_kg_m3 -= .01;
    assert(!t.reviewer.confirms_rate(changed, t.out));
}

void cruise_and_handover()
{
    Release t;
    // Keep exactly the same samples through the normal handover dwell
    // and the midpoint of all three coefficient tables.
    for (unsigned tick = 0; tick < 165u; ++tick) {
        t.produce();
        t.commit();
    }
    assert(t.out.mode == OT_WING && t.out.heading_weight < t.out.bank_weight);
    for (double weight : t.out.rates.schedule.issued.weight)
        assert(weight > .5 && weight < 1.);

    // Separate the three measured limits. Commanded tilt stays near
    // horizontal while one station's measured angle becomes the minimum.
    for (auto& lane : t.frame.lanes)
        lane.air.density_kg_m3 = .7;
    t.produce();
    const auto& r = t.out.rates.schedule;
    assert(r.pressure_fraction > 0. && r.pressure_fraction < t.out.heading_weight);
    for (double goal : r.goal)
        near(goal, r.pressure_fraction);
    t.commit();
    for (auto& lane : t.frame.lanes) {
        lane.air.density_kg_m3 = 1.225;
        lane.air.wing_support_fraction = .66;
    }
    t.produce();
    assert(r.support_fraction > 0. && r.support_fraction < t.out.heading_weight);
    for (double goal : r.goal)
        near(goal, r.support_fraction);
    t.commit();
    for (auto& lane : t.frame.lanes) {
        lane.air.wing_support_fraction = .98;
        lane.measured.tilt_radians[4] = 1.12;
    }
    t.produce();
    assert(t.out.protection_flags & OT_TILT_LAG);
    assert(r.flags & OT_RATE_SCHEDULE_HELD);
    assert(r.tilt_fraction > 0. && r.tilt_fraction < t.out.heading_weight);
    for (double goal : r.goal)
        near(goal, r.tilt_fraction);
    const unsigned winner = t.out.selected_lane;
    t.commit();

    t.frame.lanes[winner].qualified = false;
    for (auto& lane : t.frame.lanes) {
        lane.measured = t.trim;
        lane.navigation.angular_rate_rad_s = {.003, -.002, .001};
    }
    t.produce(7u ^ (1u << winner));
    assert(t.out.selected_lane != winner);
    for (const auto& axis : t.out.rates.axis)
        assert(axis.gyroscopic_nm != 0. && axis.derivative_rad_s2 != 0.);
    reject_corruption(t);
    t.commit();
}

void profile_and_defaults()
{
    for (bool enabled : {false, true}) {
        Release t(enabled, true);
        t.produce();
        assert(t.out.attitude_profile.flags & OT_PROFILE_ACTIVE);
        assert(t.out.attitude_profile.pitch_feed_rad_s != 0.);
        t.reject([](auto& x) { x.attitude_profile.pitch_feed_rad_s = 0.; });
        t.reject([](auto& x) { x.rates.axis[2].gains.kp += .1; });
        if (!enabled) {
            near(t.out.rates.axis[0].gains.kp, 10.);
            near(t.out.rates.axis[1].gains.kp, 10.);
            near(t.out.rates.axis[2].gains.kp, 3.2);
            t.reject([](auto& x) { x.rates.schedule.flags = OT_RATE_SCHEDULE_ACTIVE; });
        }
        t.commit();
        t.produce();
        assert(t.out.frame == 0u);
        t.commit();
    }
}

void repeated_actuator_observations()
{
    Release t;
    for (unsigned tick = 0; tick < 165u; ++tick) {
        t.produce();
        t.commit();
    }

    // Fresh air data and IMU with reused actuator observations. All three
    // PID loops stay in the vote and retain the common scheduling origin.
    t.produce(7u, 7u);
    const auto& held = t.out.rates.schedule;
    const auto expected = OT_RATE_SCHEDULE_ACTIVE | OT_RATE_SCHEDULE_HELD |
                          OT_RATE_SCHEDULE_REUSED_READBACK;
    assert(held.flags == expected);
    assert(t.out.energy_weight == t.previous.energy_weight);
    assert(t.out.bank_weight == t.previous.bank_weight);
    assert(t.out.heading_weight == t.previous.heading_weight);
    for (unsigned station = 0; station < t.trim.tilt_radians.size(); ++station)
        assert(t.out.command.tilt_radians[station] <= t.previous.command.tilt_radians[station]);
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& lane = t.out.feedback.lane[i];
        assert(lane.rate_schedule_flags == expected);
        for (unsigned axis = 0; axis < 3u; ++axis) {
            assert(held.goal[axis] >= held.origin.weight[axis]);
            assert(lane.rate_history.weight[axis] == held.origin.weight[axis]);
        }
    }
    t.reject([](auto& x) { x.rates.schedule.flags ^= OT_RATE_SCHEDULE_REUSED_READBACK; });
    const unsigned peer = (t.out.selected_lane + 1u) % lane_count;
    t.reject([peer](auto& x) {
        x.feedback.lane[peer].rate_schedule_flags ^= OT_RATE_SCHEDULE_REUSED_READBACK;
    });
    auto changed = t.frame;
    changed.lanes[peer].readback_time_us = changed.release_us;
    assert(!t.reviewer.confirms_rate(changed, t.out));
    t.commit();

    t.produce();
    assert(!(t.out.rates.schedule.flags & OT_RATE_SCHEDULE_REUSED_READBACK));
    assert(t.out.energy_weight > t.previous.energy_weight);
    assert(t.out.bank_weight > t.previous.bank_weight);
    assert(t.out.heading_weight > t.previous.heading_weight);
    const auto& resumed = t.out.rates.schedule;
    for (unsigned axis = 0; axis < 3u; ++axis) {
        assert(resumed.issued.weight[axis] > resumed.origin.weight[axis]);
        near(resumed.issued.weight[axis],
             std::min(resumed.goal[axis], resumed.origin.weight[axis] + dt * schedule.rise_per_s));
    }
    t.commit();
}

void mixed_readbacks()
{
    for (bool scheduled : {false, true}) {
        const auto prepare = [](Release& t) {
            for (unsigned k = 0; k < 59u; ++k) {
                t.produce();
                t.commit();
            }
            assert(t.out.mode == OT_TRANSFER);
        };
        for (unsigned i = 0; i < lane_count; ++i) {
            const unsigned bit = 1u << i;
            const unsigned pair = 7u ^ bit;
            for (bool degraded : {false, true}) {
                Release t(scheduled);
                prepare(t);
                const unsigned excluded = 1u << ((i + 1u) % lane_count);
                const unsigned votes = degraded ? (7u ^ excluded) : 7u;
                if (degraded)
                    t.frame.lanes[(i + 1u) % lane_count].qualified = false;
                // The only new observation belongs to lane i. In the degraded
                // case the excluded lane also reports a new timestamp.
                t.produce(votes, votes & pair);
                assert(t.out.protection_flags & OT_READBACK_HOLD);
                if (scheduled) {
                    const auto flags = t.out.feedback.lane[i].rate_schedule_flags;
                    assert(flags & OT_RATE_SCHEDULE_HELD);
                    assert(!(flags & OT_RATE_SCHEDULE_REUSED_READBACK));
                }
                t.reject([](auto& x) { x.fresh_readback_mask = x.voting_mask; });
                t.reject([](auto& x) { x.energy_weight += .001; });
                t.reject([](auto& x) { x.mode = OT_WING; });
                assert(t.out.mode == OT_TRANSFER);
                assert(t.out.energy_weight <= t.previous.energy_weight);
                assert(t.out.bank_weight <= t.previous.bank_weight);
                assert(t.out.heading_weight <= t.previous.heading_weight);
                assert(t.out.command.tilt_radians[0] <= t.previous.command.tilt_radians[0]);
                t.commit();
                t.produce(votes);
                assert(t.out.mode == OT_WING);
                near(t.out.energy_weight, t.previous.energy_weight + .75 * dt);
                t.commit();
            }
            Release t(scheduled);
            prepare(t);
            t.produce(7u, bit);
            assert(t.out.mode == OT_WING && (pair & (1u << t.out.selected_lane)));
            t.reject([](auto& x) { x.protection_flags |= OT_READBACK_HOLD; });
            assert(t.out.energy_weight > t.previous.energy_weight);
            auto missing = t.frame;
            const auto peer = pair ^ (1u << t.out.selected_lane);
            for (unsigned j = 0; j < lane_count; ++j)
                if (peer & (1u << j))
                    missing.lanes[j].readback_time_us -= FlightController::period_us;
            auto forged = t.out;
            forged.fresh_readback_mask ^= peer;
            assert(!t.reviewer.confirms_rate(missing, forged));
            t.commit();
        }
    }
}

void alternating_pair()
{
    for (unsigned missing = 0; missing < lane_count; ++missing) {
        for (unsigned first = 0; first < lane_count; ++first) {
            if (first == missing)
                continue;
            Release t;
            const unsigned votes = 7u ^ (1u << missing);
            const unsigned bit = 1u << first;
            t.frame.lanes[missing].qualified = false;
            t.produce(votes);
            t.commit();
            for (unsigned k = 0; k < 59u; ++k) {
                t.produce(votes, votes ^ bit);
                assert(!t.out.carried_readback_mask && (t.out.protection_flags & OT_READBACK_HOLD));
                assert(t.out.energy_weight == t.previous.energy_weight);
                t.commit();
                t.produce(votes, bit);
                assert(t.out.carried_readback_mask == bit && t.out.selected_lane != first);
                assert(!(t.out.protection_flags & OT_READBACK_HOLD));
                assert(t.out.feedback.lane[first].rate_schedule_flags & OT_RATE_SCHEDULE_REUSED_READBACK);
                near(t.out.energy_weight, t.previous.energy_weight + .75 * dt);
                assert(t.out.mode == (k == 58u ? OT_WING : OT_TRANSFER));
                t.reject([](auto& x) { x.carried_readback_mask = 0u; });
                t.commit();
            }
            t.produce(votes, votes ^ bit);
            t.commit();
            t.produce(votes, votes); // no second update, consumes the window
            assert(!t.out.carried_readback_mask);
            t.commit();
            t.produce(votes, bit);
            assert(!t.out.carried_readback_mask && (t.out.protection_flags & OT_READBACK_HOLD));
        }
    }
}

void coordinated_allocation()
{
    Release t(true, false, true);
    for (unsigned k = 0; k < 165u; ++k) {
        t.produce();
        near(t.out.surface_priority,
             std::min({t.out.heading_weight, t.out.bank_weight, t.out.energy_weight}));
        t.reject([](auto& x) { x.surface_priority += .001; });
        t.commit();
    }
    assert(t.out.surface_priority > .5);
    t.produce(7u, 6u);
    assert(t.out.surface_priority == 0.);
}

void invalid_configuration()
{
    Release disabled(false);
    const auto invalid = [&](auto edit) {
        auto config = schedule;
        edit(config);
        FlightController controller{};
        assert(controller.start(aircraft, route(config, false), disabled.trim, 0, 0) ==
               StartStatus::InvalidRoute);
        assert(!controller.active());
    };
    invalid([](auto& x) { x.start_pa = 0.; });
    invalid([](auto& x) { x.full_pa = x.start_pa + 99.; });
    invalid([](auto& x) { x.rise_per_s = .09; });
    invalid([](auto& x) { x.fall_per_s = 2.01; });
    invalid([](auto& x) { x.rotor.axis[2].kp = 0.; });
    invalid([](auto& x) { x.transfer.axis[1].kd = .076; });
    invalid([](auto& x) { x.wing.axis[0].ki = std::numeric_limits<double>::quiet_NaN(); });
}
} // namespace

int main()
{
    invalid_configuration();
    profile_and_defaults();
    cruise_and_handover();
    repeated_actuator_observations();
    mixed_readbacks();
    alternating_pair();
    coordinated_allocation();
}
