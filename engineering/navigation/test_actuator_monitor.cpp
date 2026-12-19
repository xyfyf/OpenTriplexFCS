// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed command and readback tables. No plant or scheduler needed.
#include "ActuatorMonitor.hpp"
#include <cassert>
#include <limits>
#include <type_traits>

namespace
{
using namespace opentriplex;
constexpr Microseconds period = FlightController::period_us;
constexpr double invalid = std::numeric_limits<double>::quiet_NaN();
static_assert(std::is_trivially_copyable_v<ActuatorMonitor>);

Actuators initial()
{
    Actuators command{};
    command.thrust_newtons.fill(1200.);
    command.tilt_radians.fill(.50);
    return command;
}

MeasurementFrame sample(FrameNumber number, Microseconds release, Actuators measured)
{
    MeasurementFrame frame{.number = number, .release_us = release};
    for (auto& lane : frame.lanes)
        lane.feedback = {.qualified = true, .time_us = release, .measured = measured};
    return frame;
}

void initialization()
{
    ActuatorMonitor monitor;
    const auto command = initial();
    const auto first = sample(0, 0, command);
    assert(monitor.inspect(first).status == TrackingStatus::Inactive);
    assert(!monitor.record(command, 0));
    auto broken = command;
    broken.tilt_radians[5] = invalid;
    assert(!monitor.start({}, broken, 0));
    TrackingLimits limits{};
    limits.thrust_n.lag_us = ActuatorMonitor::max_lag_us + 1;
    assert(!monitor.start(limits, command, 0));
    limits = {};
    limits.tilt_rad.lane_tolerance = -.001;
    assert(!monitor.start(limits, command, 0));
    limits = {};
    limits.surface_rad.tolerance = invalid;
    assert(!monitor.start(limits, command, 0));
    limits = {};
    limits.confirmation_samples = 1;
    assert(!monitor.start(limits, command, 0));
    assert(monitor.start({}, command, 0));
    assert(!monitor.start({}, command, 0));
    assert(!monitor.record(command, 3200));
    assert(monitor.inspect(first).accepted());
    assert(monitor.inspect(first).status == TrackingStatus::AwaitingPublication);
    assert(!monitor.record(command, UINT32_MAX));
    assert(!monitor.record(command, period));
    assert(!monitor.record(broken, 3200));
    assert(monitor.record(command, 3200));
    assert(!monitor.record(command, 3200));
    assert(monitor.inspect(first).status == TrackingStatus::WrongFrame);
    monitor.reset();
    assert(monitor.inspect(first).status == TrackingStatus::Inactive);
    assert(monitor.start({}, command, 0));
}

void wrap_and_history()
{
    ActuatorMonitor monitor;
    const auto command = initial();
    const Microseconds epoch = UINT32_MAX - 2499u;
    TrackingLimits limits{};
    limits.tilt_rad.lag_us = ActuatorMonitor::max_lag_us;
    assert(monitor.start(limits, command, epoch));
    auto early = sample(UINT32_MAX, epoch - 1001u, command);
    assert(monitor.inspect(early).status == TrackingStatus::InvalidTime);
    auto first = sample(UINT32_MAX, epoch - 1000u, command);
    for (auto& lane : first.lanes)
        lane.feedback.time_us -= FlightController::max_readback_age_us;
    const auto report = monitor.inspect(first);
    assert(report.accepted() && !report.suspect_axes && report.fresh_lanes == 7);
    assert(monitor.record(command, epoch + 3499u));
    auto late = sample(0, epoch + period + 1001u, command);
    assert(monitor.inspect(late).status == TrackingStatus::InvalidTime);
    // Cross both serial number wrap points, then overwrite the whole ring.
    for (unsigned n = 1; n <= 72; ++n) {
        const auto nominal = epoch + n * period;
        const auto release = n % 2 == 1 ? nominal + 1000u : nominal - 1000u;
        auto samples = sample(n - 1, release, command);
        for (auto& lane : samples.lanes)
            lane.feedback.time_us -= 10000u;
        const auto result = monitor.inspect(samples);
        assert(result.accepted() && !result.suspect_axes && result.usable_lanes == 7);
        assert(monitor.record(command, nominal + (n % 2 == 1 ? 3200u : 3499u)));
    }
}

void complete_vectors()
{
    const auto steady = initial();
    ActuatorMonitor monitor;
    assert(monitor.start({}, steady, 0));
    auto frame = sample(0, 0, steady);
    frame.lanes[0].feedback.measured.thrust_newtons[0] += 500.;
    frame.lanes[1].feedback.measured.tilt_radians[1] += .08;
    frame.lanes[2].feedback.measured.surface_radians[2] += .06;
    // A component-wise median would look normal, but no pair agrees.
    auto result = monitor.inspect(frame);
    assert(!result.accepted() && result.status == TrackingStatus::NoAgreement);
    assert(!result.usable_lanes && result.disagreement_lanes == 7);
    frame = sample(0, 0, steady);
    frame.lanes[0].feedback.measured.thrust_newtons[5] -= 80.;
    frame.lanes[2].feedback.measured.thrust_newtons[5] += 80.;
    result = monitor.inspect(frame);
    assert(!result.accepted() && result.status == TrackingStatus::AmbiguousAgreement);
    assert(!monitor.record(steady, 3200));
    frame.lanes[0].feedback.measured.thrust_newtons[5] -= 1.;
    result = monitor.inspect(frame);
    assert(result.accepted() && result.usable_lanes == 6 && result.disagreement_lanes == 1);
    assert(!result.suspect_axes);
    assert(monitor.record(steady, 3200));

    frame = sample(1, period, steady);
    frame.lanes[1].feedback.measured.surface_radians[3] = invalid;
    frame.lanes[0].feedback.qualified = false;
    result = monitor.inspect(frame);
    assert(result.status == TrackingStatus::InsufficientReadback && result.invalid_lanes == 3);
    frame.lanes[0].feedback.qualified = true;
    result = monitor.inspect(frame);
    assert(result.accepted() && result.usable_lanes == 5 && result.invalid_lanes == 2);
    assert(monitor.record(steady, period + 3200));
}

void sample_timestamps()
{
    const auto command = initial();
    ActuatorMonitor monitor;
    assert(monitor.start({}, command, 0));
    assert(monitor.inspect(sample(0, 0, command)).accepted());
    assert(monitor.record(command, 3200));
    auto data = sample(1, period, command);
    data.lanes[0].feedback.time_us = UINT32_MAX; // backwards, but age would be acceptable
    data.lanes[1].feedback.time_us = period + 1u;
    data.lanes[2].feedback.time_us = period - 10001u;
    auto result = monitor.inspect(data);
    assert(result.status == TrackingStatus::InsufficientReadback && result.stale_lanes == 7);
    data = sample(1, period, command);
    data.lanes[0].feedback.time_us = 0;
    data.lanes[0].feedback.measured.thrust_newtons[0] += 1.;
    data.lanes[1].feedback.time_us = 0;
    // 80 N static agreement plus 200 N for the 5 ms timestamp skew.
    data.lanes[2].feedback.measured.thrust_newtons[1] += 270.;
    result = monitor.inspect(data);
    assert(result.accepted() && result.invalid_lanes == 1 && result.usable_lanes == 6);
    assert(result.fresh_lanes == 4 && !result.suspect_axes);
}

void acquisition_time_not_arrival_time()
{
    TrackingLimits limits{};
    limits.thrust_n.lag_us = 0;
    limits.thrust_n.tolerance = 10.;
    const auto previous = initial();
    auto published = previous;
    published.thrust_newtons[1] += 180.;
    ActuatorMonitor original;
    assert(original.start(limits, previous, 0));
    assert(original.inspect(sample(0, 0, previous)).accepted());
    assert(original.record(published, 3200));
    // A sample received in the next frame may predate the new publication.
    for (unsigned i = 0; i < 4; ++i) {
        auto monitor = original;
        auto frame = sample(1, period, (i & 1u) ? published : previous);
        for (auto& lane : frame.lanes)
            lane.feedback.time_us = i < 2 ? 3199u : 3200u;
        const auto result = monitor.inspect(frame);
        assert(result.accepted());
        assert(result.suspect_axes == (i == 1 || i == 2 ? 2u : 0u));
    }
}

void reversal_and_expiry()
{
    TrackingLimits limits{};
    limits.thrust_n.lag_us = 12000;
    limits.thrust_n.tolerance = 10.;
    ActuatorMonitor monitor;
    auto command = initial();
    assert(monitor.start(limits, command, 0));
    // Only already published commands are used. A 12 ms interval at
    // t=15 ms includes the held value 1200 N and the 1500 N reversal peak.
    constexpr double requests[] = {1300., 1500., 1380., 1380., 1380.};
    constexpr double observed[] = {1200., 1200., 1200., 1280., 1280.};
    for (unsigned i = 0; i < 5; ++i) {
        auto measured = initial();
        measured.thrust_newtons[0] = observed[i];
        measured.thrust_newtons[5] = i >= 2 ? 1490. : 1200.;
        const auto result = monitor.inspect(sample(i, period * i, measured));
        assert(result.accepted());
        assert(result.suspect_axes == (i == 4 ? 1u : 0u));
        command.thrust_newtons[0] = command.thrust_newtons[5] = requests[i];
        assert(monitor.record(command, period * i + 3200));
    }
}

void distinct_evidence()
{
    TrackingLimits limits{};
    limits.confirmation_samples = 3;
    const auto published = initial();
    auto bad = published;
    bad.thrust_newtons[5] += 450.;
    bad.tilt_radians[0] -= .04;
    bad.surface_radians[3] += .05;
    const unsigned mask = (1u << 5) | (1u << 6) | (1u << 15);
    ActuatorMonitor monitor;
    assert(monitor.start(limits, published, 0));
    constexpr Microseconds first[] = {0, 0, 10000, 10000, 20000, 20000};
    constexpr Microseconds second[] = {0, 0, 0, 15000, 15000, 25000};
    constexpr unsigned expected[] = {1, 1, 1, 2, 2, 3};
    for (unsigned i = 0; i < 6; ++i) {
        auto frame = sample(i, i * period, bad);
        frame.lanes[0].feedback.time_us = first[i];
        frame.lanes[1].feedback.time_us = second[i];
        frame.lanes[2].feedback.measured = published;
        const auto result = monitor.inspect(frame);
        assert(result.suspect_axes == mask && result.usable_lanes == 3);
        assert(result.disagreement_lanes == 4);
        for (unsigned axis = 0; axis < tracked_axis_count; ++axis)
            assert(result.consecutive[axis] == ((mask & (1u << axis)) ? expected[i] : 0u));
        if (i < 5) {
            assert(result.accepted() && !result.failed_axes);
            assert(monitor.record(published, period * i + 3200));
        } else {
            assert(!result.accepted() && result.status == TrackingStatus::TrackingFailure);
            assert(result.failed_axes == mask);
            assert(!monitor.record(published, period * i + 3200));
        }
    }
}

void clear_on_recovery_or_reversal()
{
    ActuatorMonitor monitor;
    const auto command = initial();
    assert(monitor.start({}, command, 0));
    constexpr double offsets[] = {.08, .08, -.08, 0., .08, .08};
    constexpr unsigned counts[] = {1, 2, 1, 0, 1, 2};
    for (unsigned i = 0; i < 6; ++i) {
        auto measured = command;
        measured.surface_radians[0] += offsets[i];
        const auto report = monitor.inspect(sample(i, period * i, measured));
        assert(report.accepted() && report.consecutive[12] == counts[i]);
        assert(monitor.record(command, period * i + 3200));
    }
}

void independent_release_and_reset()
{
    TrackingLimits limits{};
    limits.thrust_n.lag_us = 0;
    limits.thrust_n.tolerance = 10.;
    limits.confirmation_samples = 2;
    const auto steady = initial();
    auto step = steady;
    step.thrust_newtons[0] += 180.;
    ActuatorMonitor committed;
    assert(committed.start(limits, steady, 0));
    assert(committed.inspect(sample(0, 0, steady)).accepted());
    assert(committed.record(steady, 3200));

    // A discarded copy must not leak its observations, expected frame,
    // residual count or prospective publication into the live monitor.
    auto tentative = committed;
    const auto proposed = tentative.inspect(sample(1, period, step));
    assert(proposed.accepted() && proposed.consecutive[0] == 1);
    assert(tentative.record(step, period + 3200));
    const auto actual = committed.inspect(sample(1, period, steady));
    assert(actual.accepted() && actual.fresh_lanes == 7 && !actual.suspect_axes);
    assert(committed.record(steady, period + 3200));
    const auto following = sample(2, 2 * period, step);
    const auto expected = tentative.inspect(following);
    const auto unexpected = committed.inspect(following);
    assert(expected.accepted() && !expected.suspect_axes);
    assert(unexpected.accepted() && unexpected.consecutive[0] == 1);

    // Restart while a publication is pending, reusing a sample time
    // with a different value. History from the old session is invalid.
    committed.reset();
    assert(!committed.record(step, 2 * period + 3200));
    assert(committed.start(limits, steady, 2 * period));
    step.thrust_newtons[0] += 1.;
    const auto restart = committed.inspect(sample(99, 2 * period, step));
    assert(restart.accepted() && restart.fresh_lanes == 7 && restart.consecutive[0] == 1);
}
} // namespace

int main()
{
    initialization();
    wrap_and_history();
    complete_vectors();
    sample_timestamps();
    acquisition_time_not_arrival_time();
    reversal_and_expiry();
    distinct_evidence();
    clear_on_recovery_or_reversal();
    independent_release_and_reset();
}
