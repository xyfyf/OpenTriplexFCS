// SPDX-License-Identifier: GPL-3.0-or-later
// Analytical NED wind traces. No plant, actuator or route integration.
#include "WindTrend.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
#include <type_traits>

namespace
{
using namespace opentriplex;
using Wind = double[3];
constexpr Wind calm{};
static_assert(std::is_standard_layout_v<OtWindStamp>);
static_assert(std::is_trivially_copyable_v<OtWindHistory>);
static_assert(std::is_standard_layout_v<OtWindTrend>);

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) < 1.e-12);
}

OtWindTrend read(OtWindHistory& h, uint32_t time, const Wind& wind = calm, uint32_t age = 0u,
                 bool gap = false)
{
    const OtWindStamp stamp{1u, time, time + age};
    OtWindTrend y{};
    assert(wind_trend(h, stamp, wind, gap, y));
    assert(valid_wind_trend(y) && same_wind_trend(y, y));
    assert(h.last.valid && h.last.time_us == stamp.time_us);
    assert(h.last.release_us == stamp.release_us);
    assert(y.samples == h.samples && y.age_us == age);
    double square = 0.;
    for (unsigned i = 0; i < 3; ++i) {
        assert(h.last_wind_mps[i] == wind[i]);
        square += y.rate_mps2[i] * y.rate_mps2[i];
        if (!(y.flags & OT_WIND_TREND_ACTIVE))
            assert(y.rate_mps2[i] == 0.);
    }
    assert(square <= 16.);
    return y;
}

OtWindTrend linear(OtWindHistory& h, uint32_t start, uint32_t elapsed, uint32_t age)
{
    const double seconds = static_cast<double>(elapsed) / 1.e6;
    const Wind wind{6. + 1.25 * seconds, -3. - .7 * seconds, -.5 + .3 * seconds};
    const auto y = read(h, start + elapsed, wind, age);
    if (y.flags & OT_WIND_TREND_ACTIVE) {
        near(y.rate_mps2[0], 1.25);
        near(y.rate_mps2[1], -.7);
        near(y.rate_mps2[2], .3);
        near(y.error_mps, 0.);
    }
    return y;
}

void acquisition_time()
{
    // Clock wrap, release jitter and both sensor-rate endpoints.
    for (uint32_t period : {5000u, 20000u, 50000u, 75000u, 100000u}) {
        OtWindHistory h{};
        const uint32_t spacing = (50000u + period - 1u) / period * period;
        for (uint32_t i = 0; i * period <= 1000000u; ++i) {
            const uint32_t elapsed = i * period;
            const auto y = linear(h, UINT32_MAX - 187500u, elapsed, 3000u + 500u * (i % 3u));
            const unsigned count = std::min(9u, elapsed / spacing + 1u);
            assert(y.samples == count && y.span_us == (count - 1u) * spacing);
            const bool qualified = count >= 5u && y.span_us >= 300000u;
            assert(bool(y.flags & OT_WIND_TREND_ACTIVE) == qualified);
            assert(bool(y.flags & OT_WIND_TREND_WARMUP) == !qualified);
            assert(bool(y.flags & OT_WIND_TREND_RESET) == (i == 0u));
        }
        assert(h.samples == OT_WIND_TREND_POINTS);
    }
    // Nonuniform times and a release cadence that differs from observation time.
    OtWindHistory h{};
    for (uint32_t elapsed : {0u, 52000u, 146000u, 225000u, 300000u}) {
        const auto y = linear(h, 0u, elapsed, 30000u - elapsed / 10u);
        assert(bool(y.flags & OT_WIND_TREND_ACTIVE) == (elapsed == 300000u));
    }
    assert(h.samples == 5u);
    // Repeated frames must neither add observations nor dilute a nonzero slope.
    auto expected = linear(h, 0u, 305000u, 0u);
    expected.flags |= OT_WIND_TREND_REPEAT;
    expected.age_us = 75000u;
    assert(same_wind_trend(linear(h, 0u, 305000u, 75000u), expected));
    assert(h.samples == 5u);
}

OtWindTrend establish(OtWindHistory& h, uint32_t age = 0u)
{
    for (uint32_t time : {0u, 75000u, 150000u, 225000u})
        assert(read(h, time, calm, age).flags & OT_WIND_TREND_WARMUP);
    const auto ready = read(h, 300000u, calm, age);
    assert(ready.flags == OT_WIND_TREND_ACTIVE);
    return ready;
}

void held_samples()
{
    OtWindHistory h{};
    for (uint32_t time : {0u, 100000u, 200000u, 300000u})
        read(h, time);
    // 四个锚点覆盖 300 ms 仍不足。发布帧增加不能替代观测。
    for (uint32_t age = 0u; age <= 90000u; age += 5000u) {
        const auto y = read(h, 300000u, calm, age);
        assert(y.flags == (OT_WIND_TREND_REPEAT | OT_WIND_TREND_WARMUP));
        assert(y.samples == 4u && y.span_us == 300000u);
    }
    auto expected = read(h, 400000u);
    assert(expected.flags == OT_WIND_TREND_ACTIVE);
    expected.flags |= OT_WIND_TREND_REPEAT;
    expected.age_us = 100000u;
    assert(same_wind_trend(read(h, 400000u, calm, 100000u), expected));
    const auto stale = read(h, 400000u, calm, 100001u);
    assert(stale.flags == (OT_WIND_TREND_STALE | OT_WIND_TREND_RESET | OT_WIND_TREND_REPEAT));
    assert(!stale.samples && !stale.span_us);
    const auto restarted = read(h, 500002u);
    assert(restarted.samples == 1u && (restarted.flags & OT_WIND_TREND_RESET));
}

void outages()
{
    OtWindHistory h{};
    establish(h);
    auto copy = h;
    assert(read(copy, 450000u).flags == OT_WIND_TREND_ACTIVE);
    for (unsigned event = 0u; event < 3u; ++event) {
        copy = h;
        const auto y = read(copy, event == 0u ? 450001u : 400000u, calm, event == 1u ? 50001u : 0u,
                            event == 2u);
        assert(y.flags == (OT_WIND_TREND_RESET | OT_WIND_TREND_WARMUP));
        assert(y.samples == 1u && !y.span_us);
    }
    const auto lost = read(h, 300000u, calm, 5000u, true);
    assert(lost.flags == (OT_WIND_TREND_RESET | OT_WIND_TREND_WARMUP | OT_WIND_TREND_REPEAT));
    assert(!lost.samples);
    assert(read(h, 310000u).samples == 1u);
    OtWindTrend report = read(h, 350000u);
    assert(wind_trend(h, {}, calm, false, report));
    assert(valid_wind_trend(report) && same_wind_trend(report, {}));
    assert(!h.last.valid && !h.samples && !h.last.release_us && !h.last.time_us);
    assert(read(h, 0u).samples == 1u); // epoch 0 is valid when explicitly stamped
}

void noisy_observations()
{
    OtWindHistory h{};
    establish(h);
    // A fresh non-anchor must withdraw authority immediately when its
    // vector residual exceeds 0.2 m/s, even if no component does.
    constexpr Wind spike{.15, 0., -.15};
    const auto between = read(h, 305000u, spike);
    assert(between.flags == OT_WIND_TREND_NOISY && between.samples == 5u);
    near(between.error_mps, std::hypot(.15, .15));
    const auto repeated = read(h, 305000u, spike, 1000u);
    assert(repeated.flags == (OT_WIND_TREND_NOISY | OT_WIND_TREND_REPEAT));
    assert(read(h, 310000u).flags == OT_WIND_TREND_ACTIVE);

    // A single corrupted anchor cannot tilt the median line. Large
    // errors keep the whole trend unavailable until that point expires.
    for (double error : {.125, .20, std::nextafter(.20, 1.), 30.}) {
        h = {};
        read(h, 0u);
        read(h, 75000u);
        read(h, 150000u, {0., error, 0.});
        read(h, 225000u);
        const auto y = read(h, 300000u);
        assert(y.flags == (error > .20 ? OT_WIND_TREND_NOISY : OT_WIND_TREND_ACTIVE));
        near(y.error_mps, error);
        for (double rate : y.rate_mps2)
            assert(rate == 0.);
        for (uint32_t i = 5u; i <= 10u; ++i)
            assert(read(h, i * 75000u).flags == y.flags);
        assert(read(h, 825000u).flags == OT_WIND_TREND_ACTIVE);
    }
}

void rate_limit()
{
    for (double sign : {-1., 1.}) {
        OtWindHistory on_edge{}, too_fast{};
        for (uint32_t t : {0u, 75000u, 150000u, 225000u, 300000u}) {
            const double dt = static_cast<double>(t) * 1.e-6;
            const auto edge = read(on_edge, t, {30., -30., sign * (30. - 4. * dt)});
            const auto fast = read(too_fast, t, {3. * dt, sign * 3. * dt, 0.});
            if (t == 300000u) {
                assert(edge.flags == OT_WIND_TREND_ACTIVE);
                near(edge.rate_mps2[2], -sign * 4.);
                assert(fast.flags == OT_WIND_TREND_FAST);
                near(fast.error_mps, 0.);
            }
        }
    }
}

void reject(OtWindHistory h, OtWindStamp stamp, const Wind& wind = calm)
{
    OtWindTrend y{.flags = 123u, .samples = 8u, .age_us = 3u, .error_mps = .012};
    OtWindHistory before{};
    OtWindTrend original{};
    std::memcpy(&before, &h, sizeof h);
    std::memcpy(&original, &y, sizeof y);
    assert(!wind_trend(h, stamp, wind, true, y)); // a gap cannot excuse malformed data
    assert(!std::memcmp(&h, &before, sizeof h));
    assert(!std::memcmp(&y, &original, sizeof y));
}

void invalid_samples()
{
    OtWindHistory h{};
    establish(h, 2000u);
    const OtWindStamp next{1u, 305000u, 307000u};
    reject(h, {2u, 305000u, 307000u});
    reject(h, {0u, 305000u, 307000u});
    reject(h, {1u, 305000u, 304999u});
    reject(h, {1u, 299999u, 307000u});
    reject(h, {1u, 300000u, 301999u});
    reject(h, {1u, 300100u, 302000u});
    reject(h, {1u, 300000u, 307000u}, {0., 0., .001});
    reject(h, {1u, 300000u + UINT32_C(0x80000000), 302000u + UINT32_C(0x80000000)});
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double inf = std::numeric_limits<double>::infinity();
    for (double bad : {nan, inf, -inf, std::nextafter(30., inf), std::nextafter(-30., -inf)}) {
        reject(h, next, {bad, 0., 0.});
        reject(h, next, {0., bad, 0.});
        reject(h, next, {0., 0., bad});
    }
    const auto faulty = [&](auto corrupt) {
        auto broken = h;
        corrupt(broken);
        reject(broken, next);
    };
    faulty([](auto& x) { x.samples = 10u; });
    faulty([](auto& x) { x.last.valid = 2u; });
    faulty([](auto& x) { x.last.time_us -= 1u; });
    faulty([](auto& x) { x.anchor[4].wind_mps[1] = .1; });
    faulty([](auto& x) { x.anchor[8].time_us = 1u; });
    faulty([](auto& x) { x.anchor[2].time_us = x.anchor[1].time_us; });
    faulty([](auto& x) { x.anchor[1].wind_mps[0] = 31.; });
    faulty([&](auto& x) { x.last_wind_mps[2] = nan; });
    auto malformed = h;
    malformed.samples = 100u;
    OtWindTrend report{.flags = OT_WIND_TREND_ACTIVE};
    assert(wind_trend(malformed, {}, calm, false, report));
    assert(!malformed.samples && !malformed.last.valid && same_wind_trend(report, {}));
    auto recent = h;
    read(recent, 305000u, {0., 0., .01});
    reject(recent, {1u, 305000u, 310000u}, {0., 0., .02});
    read(h, 300000u, calm, 100001u);
    reject(h, {1u, 300000u, 401000u}, {1., 0., 0.}); // stale high-water mark
}

void report_checks()
{
    OtWindHistory h{};
    const auto ready = establish(h);
    const auto corrupt = [&](auto edit) {
        auto y = ready;
        edit(y);
        assert(!same_wind_trend(ready, y) && !valid_wind_trend(y));
    };
    corrupt([](auto& y) { y.flags = 0u; });
    corrupt([](auto& y) { y.flags |= OT_WIND_TREND_RESET; });
    corrupt([](auto& y) { y.flags |= OT_WIND_TREND_FAST; });
    corrupt([](auto& y) { y.flags |= 128u; });
    corrupt([](auto& y) { y.samples = 4u; });
    corrupt([](auto& y) { y.age_us = 100001u; });
    corrupt([](auto& y) { y.span_us = 299999u; });
    corrupt([](auto& y) { y.span_us = 800000u; });
    corrupt([](auto& y) { y.error_mps = .201; });
    corrupt([](auto& y) { y.rate_mps2[2] = std::numeric_limits<double>::quiet_NaN(); });
    corrupt([](auto& y) { y.rate_mps2[0] = y.rate_mps2[1] = 3.; });
    corrupt([](auto& y) {
        y.flags = OT_WIND_TREND_NOISY;
        y.error_mps = .25;
        y.rate_mps2[0] = .1;
    });
}
} // namespace

int main()
{
    acquisition_time();
    held_samples();
    outages();
    noisy_observations();
    rate_limit();
    invalid_samples();
    report_checks();
}
