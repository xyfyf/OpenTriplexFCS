// SPDX-License-Identifier: GPL-3.0-or-later
// A handful of exact time samples, no dynamics or motion generator.
#include "test_fixtures.hpp"
#include <cstring>
#include <limits>

using namespace fixtures;

namespace
{
void compare(const EkfState& a, const EkfState& b)
{
    assert(a.now == b.now && a.fresh == b.fresh && a.last_tow == b.last_tow);
    assert(!std::memcmp(a.p, b.p, sizeof a.p));
    assert(!std::memcmp(a.v, b.v, sizeof a.v));
    assert(!std::memcmp(a.q, b.q, sizeof a.q));
    assert(!std::memcmp(a.cov, b.cov, sizeof a.cov));
    assert(!std::memcmp(a.accepted, b.accepted, sizeof a.accepted));
    assert(!std::memcmp(a.rejected, b.rejected, sizeof a.rejected));
    assert(!std::memcmp(a.seen, b.seen, sizeof a.seen));
}

void invalid_inputs()
{
    NavigationLane lane;
    LaneSample output{.frame = 123};
    auto batch = readings(step, 5);
    assert(lane.update(1, step, batch, output).health == NavigationHealth::Unaligned);
    auto bad = alignment();
    bad.initial.attitude.w = 0.;
    assert(!lane.align(bad));
    assert(lane.align(alignment()));
    assert(!lane.align(bad)); // preserve an existing good alignment
    auto before = lane.estimate();
    batch.sensors.imu.reset();
    assert(lane.update(1, step, batch, output).health == NavigationHealth::MissingImu);
    batch = readings(step, 5);
    batch.sensors.imu->a[0] = NAN;
    assert(lane.update(1, step, batch, output).health == NavigationHealth::InvalidImu);
    batch.sensors.imu->a[0] = 0.f;
    assert(lane.update(1, step - 1, batch, output).health == NavigationHealth::InvalidEpoch);
    batch.sensors.imu->us = 10001;
    assert(lane.update(1, 10001, batch, output).health == NavigationHealth::InvalidEpoch);
    compare(before, lane.estimate());
    assert(output.frame == 123);
    const auto report = lane.update(1, step, readings(step, 5), output);
    assert(report.advanced && report.health == NavigationHealth::Ready);
    assert(output.qualified && output.frame == 1 && output.navigation.time_us == step);
    assert(std::abs(output.navigation.position_m.down + 12.) < .001);
    assert(report.reason[EKF_BARO] == EKF_OK && report.age_us[EKF_BARO] == 0);
    assert(report.reason[EKF_PITOT] == (OT_NAV_DIM == 24 ? EKF_INHIBITED : EKF_UNSUPPORTED));
}

void delayed_barometer()
{
    // Compare in-order and delayed arrival across a timer rollover.
    // Include a partial slide of the six-sample history.
    const Microseconds epoch = UINT32_MAX - 7u * step;
    NavigationLane ordered, delayed;
    assert(ordered.align(alignment(epoch)));
    assert(delayed.align(alignment(epoch)));
    LaneSample first{}, second{};
    Pressure saved{};
    for (unsigned k = 1; k <= 10; ++k) {
        const auto stamp = epoch + k * step;
        auto a = readings(stamp, k * 5);
        if (k != 1 && k != 5)
            a.sensors.barometer.reset();
        if (k == 5) {
            a.sensors.barometer->pa += 2.f;
            saved = *a.sensors.barometer;
        }
        auto b = a;
        if (k == 5)
            b.sensors.barometer.reset();
        if (k == 10)
            b.sensors.barometer = saved;
        const auto normal = ordered.update(k, stamp, a, first);
        const auto corrected = delayed.update(k, stamp, b, second);
        assert(normal.health == NavigationHealth::Ready);
        assert(corrected.health == NavigationHealth::Ready);
        if (k == 10) {
            assert(corrected.corrected_steps == 5);
            assert(corrected.age_us[EKF_BARO] == 25000);
            compare(ordered.estimate(), delayed.estimate());
        }
    }
    const auto now = epoch + 11u * step;
    auto sample = readings(now, 55);
    sample.sensors.barometer = saved;
    sample.sensors.magnetic->us = now + 1;
    sample.sensors.pitot->differential.us -= step;
    sample.sensors.gnss->local_us -= 1020;
    const auto report = delayed.update(11, now, sample, second);
    assert(report.late == (1u << EKF_BARO) && report.duplicates == (1u << EKF_PITOT));
    assert(report.unaligned == (1u << EKF_MAG));
    assert(report.gnss_alignment_us == 1020 && report.reason[EKF_GNSS] == EKF_OK);
    assert(report.corrected_steps == 0);
}

void readiness()
{
    NavigationLane lane;
    assert(lane.align(alignment()));
    LaneSample output{};
    auto report = lane.update(1, step, readings(step, 5, false), output);
    assert(report.advanced && report.health == NavigationHealth::WaitingForAids);
    assert(report.missing_aids == 7 && !output.qualified);
    auto sample = readings(2 * step, 10);
    sample.feedback.qualified = false;
    report = lane.update(2, 2 * step, sample, output);
    assert(report.health == NavigationHealth::FeedbackUnavailable && report.advanced);
    sample = readings(3 * step, 15);
    sample.sensors.pitot->differential.pa = 61.25f;
    report = lane.update(3, 3 * step, sample, output);
    assert(report.health == NavigationHealth::Ready && output.air.axial_speed_mps == 10.);
    sample = readings(4 * step, 20);
    sample.sensors.pitot->density_kg_m3 = NAN;
    report = lane.update(4, 4 * step, sample, output);
    assert(report.rejected & (1u << EKF_PITOT));
    assert(output.air.time_us == 3 * step); // invalid pressure cannot renew freshness
    for (unsigned i = 5; i <= 24; ++i) {
        report = lane.update(i, i * step, readings(i * step, 5 * i, false), output);
        if (i == 8)
            assert(report.health == NavigationHealth::Ready);
        if (i >= 9)
            assert(report.health == NavigationHealth::AirDataUnavailable);
    }
    report = lane.update(25, 25 * step, readings(25 * step, 125, false), output);
    assert(report.health == NavigationHealth::WaitingForAids);
    assert(report.missing_aids == (1u << EKF_BARO));
    assert(output.frame == 8);
    sample = readings(26 * step, 130);
    sample.feedback.external_wind_mps.reset();
    report = lane.update(26, 26 * step, sample, output);
    assert(report.health ==
           (OT_NAV_DIM == 24 ? NavigationHealth::Ready : NavigationHealth::AirDataUnavailable));
}

void measurement_ownership()
{
    NavigationLane lane;
    assert(lane.align(alignment()));
    LaneSample out{};
    auto first = readings(step, 5);
    first.sensors.gnss.reset();
    first.sensors.range = SlantRange{step, 12.};
    assert(lane.update(1, step, first, out).health == NavigationHealth::WaitingForAids);
    auto second = readings(2 * step, 5);
    second.sensors.gnss->local_us = step + 2500; // tie belongs to older IMU epoch
    second.sensors.magnetic->us -= 1;
    auto report = lane.update(2, 2 * step, second, out);
    assert(report.health == NavigationHealth::Ready);
    assert(report.gnss_alignment_us == 2500 && report.corrected_steps == 1);
    assert(report.age_us[EKF_GNSS] == step && lane.estimate().accepted[EKF_GNSS] == 1);
    assert(report.unaligned == (1u << EKF_MAG));
    auto third = readings(3 * step, 15);
    third.sensors.gnss->local_us = step;
    third.sensors.barometer->pa = 70000.f;
    report = lane.update(3, 3 * step, third, out);
    assert(report.reason[EKF_BARO] == EKF_OUTLIER && report.age_us[EKF_BARO] == step);
    assert(report.duplicates == (1u << EKF_GNSS) && lane.estimate().accepted[EKF_GNSS] == 1);
}
} // namespace

int main()
{
    invalid_inputs();
    delayed_barometer();
    readiness();
    measurement_ownership();
}
