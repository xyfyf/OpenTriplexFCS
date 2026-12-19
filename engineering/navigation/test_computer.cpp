// SPDX-License-Identifier: GPL-3.0-or-later
#include "test_fixtures.hpp"

using namespace fixtures;

namespace
{
void startup()
{
    static FlightComputer computer;
    Alignments initial{};
    initial.fill(alignment());
    FlightOutput output{.frame = 88};
    LaneReports diagnostics{};
    const auto first = frame(0, step);
    assert(!computer.estimate(0));
    assert(!computer.prime(step, first.lanes, diagnostics));
    assert(!computer.update(first, output).accepted());
    assert(output.frame == 88);
    assert(computer.start(aircraft, plan(), hover(), 0, step) == StartStatus::Unaligned);
    assert(computer.align(initial));
    assert(!computer.estimate(3));
    auto broken = initial;
    broken[0].initial.time_us = 6;
    broken[2].reference.p0 = 0;
    assert(!computer.align(broken));
    assert(computer.estimate(0)->now == 0);
    assert(computer.prime(step, first.lanes, diagnostics));
    for (const auto& lane : diagnostics)
        assert(lane.health == NavigationHealth::Ready);
    assert(computer.start(aircraft, plan(), hover(), 1, 2 * step) == StartStatus::Ready);
    assert(!computer.prime(step, first.lanes, diagnostics) && !computer.align(initial));
    assert(!computer.realign(0, initial[0]));
    auto next = frame(1, 2 * step);
    for (auto& lane : next.lanes) {
        lane.feedback.external_wind_mps = NorthEastDown{};
        lane.feedback.external_wind_time_us = step - 1200u;
    }
    const auto report = computer.update(next, output);
    assert(report.accepted() && output.frame == 1 && output.voting_mask == 7);
    const auto& wind = output.wing.wind_response.trend;
    assert((wind.flags & OT_WIND_TREND_WARMUP) && wind.samples == 1u &&
           wind.age_us == step + 1200u);
    assert(report.ready_mask == 7 && output.mode == OT_ACCELERATE);
    for (const auto& lane : report.control.air.lanes) {
        assert(lane.force_checked && std::abs(lane.imu_support_g - 1.) < .01);
        assert(std::abs(lane.force_residual_g) < .01);
    }
    assert(computer.estimate(0)->accepted[EKF_GNSS] == 2);
    assert(computer.update(next, output).control.status == FrameStatus::OutOfSequence);
    computer.reset();
    assert(!computer.active() && !computer.estimate(0));
}

void failed_vote()
{
    static FlightComputer computer;
    Alignments initial{};
    initial.fill(alignment());
    assert(computer.align(initial));
    assert(computer.start(aircraft, plan(), hover(), 0, step) == StartStatus::Ready);
    FlightOutput output{.frame = 91};
    auto first = frame(0, step);
    first.lanes[0].sensors.imu.reset();
    first.lanes[2].sensors.magnetic.reset();
    auto report = computer.update(first, output);
    assert(!report.accepted() && report.ready_mask == 2);
    assert(report.navigation[2].advanced && report.navigation[1].advanced);
    assert(output.frame == 91 && computer.expected_frame() == 0);
    for (unsigned i = 0; i < lane_count; ++i)
        assert(computer.estimate(i)->now == 0);
    const auto retry = frame(0, step);
    assert(computer.update(retry, output).accepted());
    assert(output.voting_mask == 7 && output.frame == 0);
    for (unsigned i = 0; i < lane_count; ++i) {
        assert(computer.estimate(i)->now == step);
        assert(computer.estimate(i)->accepted[EKF_GNSS] == 1);
    }
    auto next = frame(1, 2 * step);
    next.release_us += 1001;
    report = computer.update(next, output);
    assert(report.control.status == FrameStatus::OutsideReleaseWindow);
    assert(output.frame == 0 && !report.navigation[0].advanced);
    next.release_us = 2 * step;
    next.lanes[0].feedback.measured.thrust_newtons[4] = NAN;
    next.lanes[1].feedback.measured.tilt_radians[1] = 2.;
    assert(!computer.update(next, output).accepted());
    assert(computer.expected_frame() == 1 && computer.estimate(1)->now == step);
}

void computed_support()
{
    static FlightComputer computer;
    Alignments initial{};
    initial.fill(alignment());
    assert(computer.align(initial));
    auto route = plan();
    route.min_projected_support = .95;
    auto previous = hover();
    previous.tilt_radians.fill(.03);
    assert(computer.start(aircraft, route, previous, 0, step) == StartStatus::Ready);
    FlightOutput output{};
    auto input = frame(0, step);
    for (auto& lane : input.lanes) {
        lane.feedback.measured = previous;
        lane.feedback.measured.tilt_radians[2] = .025;
        lane.feedback.measured.tilt_radians[4] = .035;
    }
    assert(computer.update(input, output).accepted());
    assert(output.thrust_vector.flags & OT_VECTOR_ACTIVE);
    assert(output.thrust_vector.allowed_tilt_rad == output.command.tilt_radians[0]);
    assert(output.thrust_vector.margin_n > 0. && output.voting_mask == 7u);
    const auto selected = output.selected_lane;
    auto next = frame(1, 2 * step);
    next.request_return = true;
    next.lanes[selected].sensors.imu.reset();
    for (auto& lane : next.lanes)
        lane.feedback.measured = previous;
    assert(computer.update(next, output).accepted());
    assert(output.selected_lane != selected && output.voting_mask == (7u ^ (1u << selected)));
    assert(output.thrust_vector.flags & OT_VECTOR_BACK);
    assert(output.thrust_vector.allowed_tilt_rad < output.thrust_vector.previous_tilt_rad);
    assert(computer.expected_frame() == 2u);
}

void steering_margin_from_measurements()
{
    static FlightComputer computer;
    Alignments initial{};
    initial.fill(alignment());
    assert(computer.align(initial));
    auto route = plan();
    route.min_projected_support = .95;
    route.moment_floor = {100., 100., 80., 1u};
    assert(computer.start(aircraft, route, hover(), 0, step) == StartStatus::Ready);
    FlightOutput output{};
    assert(computer.update(frame(0, step), output).accepted());
    assert(output.moment_hold && output.voting_mask == 7u && !output.returning);
    for (const auto& lane : output.feedback.lane) {
        const auto& r = lane.moments;
        assert(!lane.limited && r.status == F11_MOMENT_SOLVED);
        assert(r.negative_mask == 4u && r.positive_mask == 4u);
        assert(r.box.active && r.box.short_corners && r.box.minimum_scale < 1.);
        assert(r.protected_up_n > r.required_up_n && r.negative_nm[2] > 60.);
    }
    // Losing a sensor cannot turn a missing margin into takeover evidence.
    auto next = frame(1, 2 * step);
    next.lanes[0].sensors.imu.reset();
    assert(computer.update(next, output).accepted());
    assert(output.voting_mask == 6u && output.feedback.tracking_mask == 6u && output.moment_hold);
    assert(output.feedback.lane[0].moments.status == F11_MOMENT_OFF);
}

void restart_isolated_lane()
{
    static FlightComputer computer;
    Alignments initial{};
    initial.fill(alignment());
    assert(computer.align(initial));
    assert(computer.start(aircraft, plan(), hover(), 0, step) == StartStatus::Ready);
    FlightOutput output{};
    assert(computer.update(frame(0, step), output).accepted());
    for (unsigned i = 1; i <= 2; ++i) {
        auto incomplete = frame(i, step * (i + 1));
        incomplete.lanes[2].sensors.imu.reset();
        assert(computer.update(incomplete, output).accepted());
        assert(output.isolated_mask == 4 && output.voting_mask == 3);
    }
    auto stale = computer.update(frame(3, 4 * step), output);
    assert(stale.accepted() && stale.ready_mask == 3);
    assert(stale.navigation[2].health == NavigationHealth::InvalidEpoch);
    assert(!computer.realign(0, alignment(4 * step)));
    assert(!computer.realign(3, alignment(4 * step)));
    assert(computer.realign(2, alignment(4 * step)));
    for (unsigned k = 4; k <= 23; ++k) {
        const auto report = computer.update(frame(k, (k + 1) * step), output);
        assert(report.accepted() && report.ready_mask == 7);
        assert(output.voting_mask == (k < 23 ? 3u : 7u));
    }
    assert(output.isolated_mask == 0 && !computer.realign(2, alignment()));
}
} // namespace

int main()
{
    startup();
    failed_vote();
    computed_support();
    steering_margin_from_measurements();
    restart_isolated_lane();
}
