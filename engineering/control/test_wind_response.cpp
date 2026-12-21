// SPDX-License-Identifier: GPL-3.0-or-later
// 单通道风观测 / Exercise the public wing law with fixed readings and two clocks.
#include "wing.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>

namespace
{
constexpr uint32_t period = 5000u;
constexpr double yaw_step = .0003;

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) < 1.e-10);
}

struct Lane {
    OtWing state{.frame = 100u,
                 .started = 1u,
                 .mode = OT_WING,
                 .stable = 60u,
                 .blend = 1.,
                 .lateral_blend = 1.,
                 .heading_blend = 1.};
    OtWingInput x{.request = {.intent = OT_CRUISE, .path = {.kind = OT_LINE}},
                  .track = {.lateral_budget = 1.4},
                  .altitude = 12.,
                  .height_sp = 12.,
                  .density = 1.225,
                  .mass = 2400.,
                  .support = 1.,
                  .tilt_min = 1.55,
                  .tilt_max = 1.55,
                  .tilt_command = 1.55,
                  .gyro_valid = 1u};
    OtWingCommand y{};

    void step(unsigned frames = 1u)
    {
        x.request.frame = state.frame + frames;
        assert(ot_wing_step(&state, &x, &y));
        const auto& r = y.wind_response;
        assert(state.frame == x.request.frame && state.wind_history.samples == r.trend.samples);
        assert(state.wind_correction_rad_s == r.correction_rad_s);
        near(y.track.yaw_rate, r.base_yaw_rad_s + r.correction_rad_s);
        near(y.slip.base_rad_s, y.track.yaw_rate);
        near(y.rate_ff, y.slip.output_rad_s);
        assert(std::abs(y.track.yaw_rate) <= .09 && std::abs(r.correction_rad_s) <= .015);
        const double loss = std::min({0., r.tas_axial_rate_mps2, r.axial_rate_mps2});
        near(r.forecast_rate_mps2, loss);
        near(y.load.forecast_axial_mps, std::max(0., x.airspeed + .75 * loss));
    }

    // 200 Hz control, one independent wind word every 75 ms. The fifth
    // word is staged for the caller at exactly 300 ms, across clock wrap.
    Lane(double speed, double north_rate, double east_rate, double down_rate = 0.)
    {
        state.tas = x.airspeed = x.track.ground_speed = speed;
        constexpr uint32_t start = UINT32_MAX - 180000u;
        for (uint32_t i = 0; i <= 60u; ++i) {
            const uint32_t sample = i / 15u * 15u;
            const double time = (static_cast<double>(sample) - 60.) * .005;
            x.wind_stamp = {1u, start + sample * period, start + i * period};
            x.track.wind_n = north_rate * time;
            x.track.wind_e = east_rate * time;
            x.wind_down = down_rate * time;
            x.track.vn = speed + x.track.wind_n;
            if (i == 60u)
                break;
            step();
            const auto& trend = y.wind_response.trend;
            assert(trend.flags & OT_WIND_TREND_WARMUP);
            assert(bool(trend.flags & OT_WIND_TREND_REPEAT) == (i != sample));
            assert(trend.samples == 1u + i / 15u && trend.age_us == (i - sample) * period);
            assert(y.wind_response.correction_rad_s == 0. && y.wind_response.axial_rate_mps2 == 0.);
        }
    }

    void repeat()
    {
        x.wind_stamp.release_us += period;
        step();
        assert(y.wind_response.trend.flags & OT_WIND_TREND_REPEAT);
    }

    void reject(auto edit) const
    {
        Lane trial = *this;
        trial.x.request.frame = trial.state.frame + 1u;
        trial.x.wind_stamp.release_us += period;
        edit(trial);
        unsigned char saved[sizeof trial];
        std::memcpy(saved, &trial, sizeof trial);
        assert(!ot_wing_step(&trial.state, &trial.x, &trial.y));
        assert(std::memcmp(saved, &trial, sizeof trial) == 0);
    }
};

void transfer()
{
    Lane tail(55., 4., 0.);
    auto& s = tail.state;
    s.mode = OT_TRANSFER;
    s.stable = 59u;
    s.blend = s.lateral_blend = s.heading_blend = .5;
    s.energy_guard = {};
    tail.x.request.intent = OT_OUTBOUND;
    auto unknown = tail;
    unknown.x.wind_stamp = {};
    unknown.step();
    assert(!unknown.y.wind_response.trend.flags && !unknown.state.wind_history.samples);
    assert(unknown.y.mode == OT_WING && unknown.state.stable == 60u);

    tail.step();
    const auto& y = tail.y;
    const auto& r = y.wind_response;
    assert(r.trend.flags == OT_WIND_TREND_ACTIVE);
    assert(r.trend.samples == 5u && r.trend.span_us == 300000u);
    near(r.trend.rate_mps2[0], 4.);
    near(r.axial_rate_mps2, -4.);
    near(y.load.forecast_axial_mps, 52.);
    assert(y.reserve >= 1.18 && y.load.forecast_reserve < 1.08);
    assert((y.flags & OT_LIFT_FORECAST) && y.mode == OT_TRANSFER && !s.stable);
    assert(y.blend <= .5 && y.tilt_ceiling <= tail.x.tilt_command);
}

void gust_energy_and_turn()
{
    Lane gust(55., 4., 0.);
    gust.x.request.path.kind = OT_TANGENT;
    gust.x.request.path.curvature = 1. / 3000.;
    auto baseline = gust;
    baseline.x.wind_stamp = {};
    baseline.step();
    gust.step();
    const auto& y = gust.y;
    near(y.wind_response.gust_reserve_mps, 3.);
    near(y.load.tas_floor_mps - baseline.y.load.tas_floor_mps, 3.);
    assert(y.tas_sp > baseline.y.tas_sp && y.thrust_accel > baseline.y.thrust_accel);
    assert(y.lateral_limit < baseline.y.lateral_limit);
    assert(std::abs(y.track.lateral) <= y.lateral_limit && y.roll_rate_ff == 0.);
    assert(y.climb_demand <= baseline.y.climb_demand);
    auto measured = Lane(55., 3., 0.);
    measured.state.accel = -4.;
    measured.step();
    near(measured.y.wind_response.gust_reserve_mps, 0.);
    Lane head(55., -3., 0.);
    head.step();
    near(head.y.wind_response.gust_reserve_mps, 0.);
    Lane ample(65., 4., 0.);
    ample.step();
    near(ample.y.wind_response.gust_reserve_mps, 0.);
}

void pressure_and_wind()
{
    Lane head(60., -3., 0.);
    head.step();
    near(head.y.wind_response.axial_rate_mps2, 3.);
    near(head.y.load.forecast_axial_mps, 60.);
    near(head.y.load.forecast_reserve, head.y.reserve);
    // A favorable wind estimate must not cancel measured airspeed loss.
    head.state.accel = -2.;
    head.repeat();
    near(head.y.wind_response.forecast_rate_mps2, head.state.accel);
    assert(head.y.load.forecast_axial_mps < 60.);

    const Lane tail(60., 3., 0.);
    for (double measured : {-2., -5.}) {
        auto t = tail;
        t.state.accel = measured;
        t.step();
        const auto& r = t.y.wind_response;
        near(r.axial_rate_mps2, -3.);
        near(r.tas_axial_rate_mps2, measured * 50. / 51.);
        near(r.forecast_rate_mps2, std::min(-3., t.state.accel));
        assert(r.forecast_rate_mps2 > r.tas_axial_rate_mps2 + r.axial_rate_mps2);
    }
    // The pressure axis is fixed to the aircraft, not the route. Positive
    // pitch projects a growing downdraft onto increasing axial airspeed.
    Lane banked(60., 1., 2., 1.5);
    banked.x.heading_rad = .5 * std::numbers::pi;
    banked.x.pitch = .15;
    banked.x.bank = .2;
    banked.step();
    near(banked.y.wind_response.axial_rate_mps2, 1.5 * std::sin(.15) - 2. * std::cos(.15));
}

void crosswind()
{
    for (double side : {-1., 1.}) {
        Lane t(60., 0., side * .6);
        t.x.request.path.kind = OT_TANGENT;
        t.x.request.path.curvature = 1. / 3000.;
        t.step();
        const auto& r = t.y.wind_response;
        near(r.trend.rate_mps2[1], side * .6);
        near(r.base_yaw_rad_s, 1.2 / 60.);
        near(r.requested_yaw_rad_s, -side * .6 / 60.);
        near(r.correction_rad_s, -side * yaw_step);
        t.repeat();
        assert(r.trend.samples == 5u && (r.trend.flags & OT_WIND_TREND_ACTIVE));
        near(r.correction_rad_s, -side * 2. * yaw_step);
        // Shrinking the correction must not leave a larger stale command.
        t.state.wind_correction_rad_s = -side * .014;
        t.repeat();
        near(r.correction_rad_s, r.requested_yaw_rad_s);
        t.state.wind_correction_rad_s = side * .01;
        t.repeat();
        near(r.correction_rad_s, -side * yaw_step);
    }
}

void withdraw()
{
    Lane t(60., 0., .6);
    t.step();
    assert(t.state.wind_correction_rad_s < 0.);
    const auto inhibit = [&](auto edit) {
        auto sample = t;
        edit(sample.x);
        sample.repeat();
        const auto& r = sample.y.wind_response;
        assert(r.trend.flags & OT_WIND_TREND_ACTIVE);
        assert(r.requested_yaw_rad_s == 0. && r.correction_rad_s == 0.);
    };
    inhibit([](auto& x) { x.gyro_valid = 0u; });
    inhibit([](auto& x) { x.request.heading_limit = .6; });
    inhibit([](auto& x) { x.request.heading_selected = 1u; });
    inhibit([](auto& x) { x.request.wind_blocked = 1u; });
    inhibit([](auto& x) { x.request.intent = OT_INBOUND; });
    inhibit([](auto& x) { x.track.east = 250.; });
    inhibit([](auto& x) { x.thrust_deficit = 151.; });
    inhibit([](auto& x) {
        x.request.intent = OT_OUTBOUND;
        x.request.pause_transfer = 1u;
    });
    inhibit([](auto& x) { x.alpha = .24; });

    auto disabled = t;
    disabled.x.wind_stamp = {};
    disabled.step();
    assert(!disabled.state.wind_history.last.valid && disabled.state.wind_correction_rad_s == 0.);
    assert(!disabled.y.wind_response.trend.flags);
    auto gap = t;
    gap.x.wind_stamp.release_us += 2u * period;
    gap.x.wind_stamp.time_us = gap.x.wind_stamp.release_us;
    gap.step(2u);
    assert((gap.y.flags & OT_FRAME_GAP) && gap.state.wind_correction_rad_s == 0.);
    assert((gap.y.wind_response.trend.flags & OT_WIND_TREND_RESET) &&
           gap.state.wind_history.samples == 1u);

    // An off-trend observation between anchors must immediately cancel
    // the correction. It cannot wait for the next anchor slot.
    auto noisy = t;
    noisy.x.wind_stamp.release_us += period;
    noisy.x.wind_stamp.time_us = noisy.x.wind_stamp.release_us;
    noisy.x.track.wind_e += .4;
    noisy.step();
    assert(noisy.y.wind_response.trend.flags & OT_WIND_TREND_NOISY);
    assert(noisy.state.wind_history.samples == 5u && noisy.state.wind_correction_rad_s == 0.);

    for (unsigned i = 1u; i <= 20u; ++i) {
        t.repeat();
        assert(t.y.wind_response.trend.flags & OT_WIND_TREND_ACTIVE);
        assert(t.y.wind_response.trend.age_us == i * period);
    }
    t.repeat();
    assert(t.y.wind_response.trend.flags & OT_WIND_TREND_STALE);
    assert(!t.state.wind_history.samples && t.state.wind_correction_rad_s == 0.);
    t.x.wind_stamp.release_us += period;
    t.x.wind_stamp.time_us = t.x.wind_stamp.release_us;
    t.step();
    assert((t.y.wind_response.trend.flags & OT_WIND_TREND_WARMUP) &&
           t.state.wind_history.samples == 1u && t.state.wind_correction_rad_s == 0.);
}

void rejected_samples()
{
    Lane t(60., 0., -.6);
    t.step();
    t.reject([](auto& v) { v.x.wind_stamp.valid = 2u; });
    t.reject([](auto& v) { v.x.wind_stamp.valid = 0u; });
    t.reject([](auto& v) { v.x.request.heading_selected = 2u; });
    t.reject([](auto& v) { --v.x.wind_stamp.time_us; });
    t.reject([](auto& v) { v.x.wind_stamp.time_us = v.x.wind_stamp.release_us + 1u; });
    t.reject([](auto& v) { v.x.track.wind_e += .01; }); // changed sample under same stamp
    t.reject([](auto& v) { v.x.heading_rad = std::numeric_limits<double>::quiet_NaN(); });
    t.reject([](auto& v) { v.state.wind_history.samples = OT_WIND_TREND_POINTS + 1u; });
    t.reject([](auto& v) { v.state.wind_correction_rad_s = .02; });
}
} // namespace

int main()
{
    transfer();
    pressure_and_wind();
    gust_energy_and_turn();
    crosswind();
    withdraw();
    rejected_samples();
}
