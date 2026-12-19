// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed register-equivalent samples and analytical filter checks.
#include "InertialSampler.hpp"
#include "test_fixtures.hpp"
#include <limits>
#include <numbers>

using namespace fixtures;
namespace
{
ImuData stationary(Microseconds time)
{
    return {.a = {0.f, 0.f, -9.80665f}, .temp_c = 21.f, .us = time};
}

void timing()
{
    InertialSampler sampler;
    InertialBlock block{};
    block.last.us = 13;
    assert(sampler.push({}, block) == S_CONFIG);
    assert(!sampler.start({.orders = {2, 2}}));
    assert(!sampler.start({.lowpass_hz = 100.}));
    assert(!sampler.start({.quality = std::numeric_limits<double>::quiet_NaN()}));
    assert(sampler.start({}) && !sampler.start({}));
    const Microseconds base = UINT32_MAX - 2500;
    for (unsigned i = 1; i <= 5; ++i) {
        const auto data = stationary(base + 1000 * i);
        assert(sampler.push(data, block) == (i == 5 ? S_OK : S_WAIT));
        assert(sampler.push(data, block) == S_STALE);
        assert(sampler.report().collected == i);
        if (i < 5)
            assert(block.last.us == 13);
    }
    assert(block.last.us == base + step);
    for (unsigned i = 0; i < 4; ++i) {
        assert(block.earlier[i].us == base + 1000 * (i + 1));
        assert(block.earlier[i].a[2] == block.last.a[2]);
    }
    assert(sampler.push(stationary(base + 6001), block) == S_OVERRUN);
    assert(!sampler.report().collected);
    auto bad = stationary(base + 7000);
    bad.w[0] = 9.f;
    assert(sampler.push(bad, block) == S_BAD);
    bad.us += 1000;
    bad.w[0] = std::numeric_limits<float>::quiet_NaN();
    assert(sampler.push(bad, block) == S_BAD);
    assert(block.last.us == base + step);
    sampler.reset();
    assert(sampler.push({}, block) == S_CONFIG);
}

void transfer_function()
{
    InertialSampler s;
    assert(!s.response(0.));
    assert(s.start({.orders = {1, 0}}));
    assert(!s.response(-1.) && !s.response(501.));
    assert(!s.response(std::numeric_limits<double>::quiet_NaN()));
    const auto dc = s.response(0.);
    const auto corner = s.response(60.);
    const auto nyquist = s.response(500.);
    assert(dc && dc->phase_defined && std::abs(dc->gain - 1.) < 1.e-12);
    assert(dc->group_delay_us > 6800. && dc->group_delay_us < 6900.);
    assert(corner && std::abs(corner->gain - std::sqrt(.5)) < 1.e-11);
    assert(nyquist && !nyquist->phase_defined && nyquist->gain == 0.);
    InertialSampler fast;
    assert(fast.start({.lowpass_hz = 70., .filter = InertialFilter::TwoPoleWithFoldNotches}));
    assert(fast.response(5.)->group_delay_us < 4000.);
    assert(fast.response(5.)->gain > .99);
    assert(fast.response(100.)->gain > s.response(100.)->gain);
    assert(fast.response(200.)->gain == 0. && fast.response(400.)->gain == 0.);
    assert(fast.response(195.)->gain < .025 && fast.response(405.)->gain < .01);
    const double base = s.response(40.)->gain;
    assert(s.observe(0, {0, 2400.}, 0) == S_OK);
    InertialBlock block{};
    for (unsigned i = 1; i <= 25; ++i) {
        assert(s.push(stationary(1000 * i), block) == (i % 5 ? S_WAIT : S_OK));
        const auto notch = s.response(40.);
        assert(notch && std::abs(notch->gain - (1. - i / 25.) * base) < 1.e-12);
        assert(notch->phase_defined == (i < 25));
    }
    const auto low = s.response(5.);
    const auto left = s.response(4.999);
    const auto right = s.response(5.001);
    const double derivative = (right->phase_rad - left->phase_rad) / (.002 * 2. * std::numbers::pi);
    assert(std::abs(low->group_delay_us + derivative * 1.e6) < .001);
}

void harmonic_tracking()
{
    InertialSampler s;
    InertialBlock block{};
    assert(s.start({.orders = {1, 5}, .quality = 5., .max_rpm_age_us = 30000}));
    assert(s.observe(6, {0, 1200.}, 0) == S_CONFIG);
    assert(s.observe(0, {1, 1200.}, 0) == S_STALE);
    assert(s.observe(0, {0, -1.}, 0) == S_BAD);
    assert(s.observe(0, {0, 1200.}, 0) == S_OK);
    assert(s.observe(0, {0, 1400.}, 1) == S_STALE);
    assert(s.observe(1, {0, 1250.}, 0) == S_OK);
    assert(s.observe(2, {0, 1800.}, 0) == S_OK);
    assert(s.observe(3, {0, 6000.}, 0) == S_OK); // duplicates order five of station 0
    assert(s.observe(4, {0, 500.}, 0) == S_OK);
    assert(s.observe(5, {0, 12000.}, 0) == S_OK);
    for (unsigned i = 1; i <= 25; ++i)
        assert(s.push(stationary(1000 * i), block) == (i % 5 ? S_WAIT : S_OK));
    const auto& r = s.report();
    assert(r.current_stations == 63 && !r.expired_stations);
    assert(r.center_hz[0] == 20. && r.depth[0] == 1. && r.center_hz[8] == 150.);
    assert((r.merged_orders & (1u << 1)) && (r.merged_orders & (1u << 6)));
    assert((r.disabled_orders & (1u << 4)) && (r.disabled_orders & (1u << 11)));
    assert(s.observe(0, {25500, 1260.}, 25600) == S_OK);
    assert(s.push(stationary(26000), block) == S_WAIT);
    assert(std::abs(r.center_hz[0] - 20.3) < 1.e-10);
    assert(s.observe(0, {26100, 3900.}, 26500) == S_OK);
    assert(s.push(stationary(27000), block) == S_WAIT);
    assert((r.fading_orders & 1) && r.depth[0] == .96);
    for (unsigned i = 28; i <= 57; ++i)
        assert(s.push(stationary(i * 1000), block) == (i % 5 ? S_WAIT : S_OK));
    assert(r.expired_stations == 63 && !r.current_stations);
    assert(s.observe(0, {56999, 1800.}, 57000) == S_OK);
    assert(s.push(stationary(58000), block) == S_WAIT);
    assert(r.expired_stations == 62 && r.current_stations == 1);
}

// Known discrete tones check the notch and the anti-alias low pass
// independently. RMS uses only the final 100 samples after initialization.
double response(double hz, bool tracked)
{
    InertialSampler sampler;
    assert(sampler.start({.orders = {1, 0}, .quality = 4., .max_rpm_age_us = 250000}));
    if (tracked)
        assert(sampler.observe(0, {0, 2400.}, 0) == S_OK);
    double square = 0.;
    InertialBlock block{};
    for (unsigned i = 1; i <= 250; ++i) {
        auto sample = stationary(i * 1000);
        sample.w[1] = static_cast<float>(std::sin(2. * std::numbers::pi * hz * .001 * i));
        assert(sampler.push(sample, block) == (i % 5 ? S_WAIT : S_OK));
        if (i <= 150 || i % 5)
            continue;
        for (const auto& prior : block.earlier)
            square += prior.w[1] * prior.w[1];
        square += block.last.w[1] * block.last.w[1];
        assert(block.last.a[2] == sample.a[2] && block.last.w[0] == 0.f);
    }
    return std::sqrt(2. * square / 100.);
}

LaneObservations block_at(Microseconds now, bool aids)
{
    auto data = readings(now, now / 1000, aids);
    ImuSubsamples prefix{};
    for (unsigned i = 0; i < prefix.size(); ++i) {
        prefix[i] = stationary(now - 4000 + i * 1000);
        prefix[i].w[i % 3] = .25f;
        prefix[i].a[(i + 1) % 3] += .125f;
    }
    data.sensors.earlier_imu = prefix;
    return data;
}

void compare(const EkfState& left, const EkfState& right)
{
    assert(left.now == right.now);
    for (unsigned i = 0; i < 3; ++i) {
        assert(left.p[i] == right.p[i] && left.v[i] == right.v[i]);
        assert(left.bg[i] == right.bg[i] && left.ba[i] == right.ba[i]);
    }
    for (unsigned i = 0; i < 4; ++i)
        assert(left.q[i] == right.q[i]);
    for (unsigned i = 0; i < OT_NAV_DIM; ++i)
        for (unsigned j = 0; j < OT_NAV_DIM; ++j)
            assert(left.cov[i][j] == right.cov[i][j]);
}

void navigation()
{
    NavigationLane batch, direct, delayed;
    auto initial = alignment();
    assert(direct.align(initial));
    initial.imu_schedule = ImuSchedule::FiveAt1kHz;
    assert(batch.align(initial) && delayed.align(initial));
    LaneSample result{};
    auto data = block_at(step, true);
    assert(direct.update(0, step, data, result).health == NavigationHealth::InvalidEpoch);
    auto bad = data;
    bad.sensors.earlier_imu.reset();
    assert(batch.update(0, step, bad, result).health == NavigationHealth::InvalidEpoch);
    bad = data;
    (*bad.sensors.earlier_imu)[1].us++;
    assert(batch.update(0, step, bad, result).health == NavigationHealth::InvalidEpoch);
    bad = data;
    (*bad.sensors.earlier_imu)[2].a[2] = 41.f;
    assert(batch.update(0, step, bad, result).health == NavigationHealth::InvalidImu);
    assert(batch.estimate().now == 0);
    auto late = data;
    late.sensors.barometer.reset();
    assert(delayed.update(0, step, late, result).advanced);
    const auto first = batch.update(0, step, data, result);
    assert(first.health == NavigationHealth::Ready && first.inertial_samples == 5);
    for (const auto& reading : *data.sensors.earlier_imu) {
        LaneObservations one{};
        one.sensors.imu = reading;
        assert(direct.update(0, reading.us, one, result).advanced);
    }
    auto end = data;
    end.sensors.earlier_imu.reset();
    assert(direct.update(0, step, end, result).health == NavigationHealth::Ready);
    compare(direct.estimate(), batch.estimate());
    assert(batch.estimate().accepted[EKF_BARO] == 1 && batch.estimate().accepted[EKF_GNSS] == 1);
    auto next = block_at(2 * step, false);
    assert(batch.update(1, 2 * step, next, result).health == NavigationHealth::Ready);
    next.sensors.barometer = data.sensors.barometer;
    const auto report = delayed.update(1, 2 * step, next, result);
    assert(report.health == NavigationHealth::Ready && report.corrected_steps == 1);
    assert(report.inertial_samples == 5 && report.replayed_inertial_samples == 5);
    assert(report.age_us[EKF_BARO] == step);
    compare(batch.estimate(), delayed.estimate());
}

void triplex()
{
    static FlightComputer computer;
    Alignments initial{};
    initial.fill(alignment());
    for (auto& lane : initial)
        lane.imu_schedule = ImuSchedule::FiveAt1kHz;
    assert(computer.align(initial));
    assert(computer.start(aircraft, plan(), hover(), 5, step) == StartStatus::Ready);
    auto sensors = frame(5, step);
    sensors.lanes.fill(block_at(step, true));
    sensors.lanes[1].sensors.earlier_imu.reset();
    FlightOutput output{};
    const auto report = computer.update(sensors, output);
    assert(report.accepted() && report.ready_mask == 5 && output.voting_mask == 5);
    assert(report.navigation[1].health == NavigationHealth::InvalidEpoch);
    assert(computer.estimate(1)->now == 0 && computer.estimate(0)->now == step);
}
} // namespace

int main()
{
    timing();
    transfer_function();
    harmonic_tracking();
    assert(response(40., false) > .95);
    assert(response(40., true) < .025);
    assert(response(10., true) > .97);
    assert(response(200., false) < .01);
    navigation();
    triplex();
}
