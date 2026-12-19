// SPDX-License-Identifier: GPL-3.0-or-later
// Bounded Theil-Sen fit for local wind along the observed flight path.
#include "WindTrend.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr uint32_t half_clock = UINT32_C(0x80000000);
constexpr uint32_t spacing_us = 50000u, max_gap_us = 150000u, max_age_us = 100000u;
constexpr uint32_t min_span_us = 300000u;
constexpr unsigned min_samples = 5u, capacity = OT_WIND_TREND_POINTS;
constexpr double max_rate = 4., max_error = .20; // hypotheses for the reference model
constexpr unsigned all_flags = OT_WIND_TREND_ACTIVE | OT_WIND_TREND_REPEAT | OT_WIND_TREND_RESET |
                               OT_WIND_TREND_NOISY | OT_WIND_TREND_STALE | OT_WIND_TREND_FAST |
                               OT_WIND_TREND_WARMUP;
using Vector = double[3];
using Scratch = std::array<double, capacity *(capacity - 1u) / 2u>;

bool equal(const Vector& a, const Vector& b) noexcept
{
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
}

bool bounded(const Vector& v, double limit) noexcept
{
    for (double value : v)
        if (!(std::abs(value) <= limit))
            return false;
    return true;
}

double square_norm(const Vector& v) noexcept
{
    return v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
}

bool valid_history(const OtWindHistory& h) noexcept
{
    if (h.last.valid > 1u || h.samples > capacity || !bounded(h.last_wind_mps, 30.))
        return false;
    if (!h.last.valid &&
        (h.last.time_us || h.last.release_us || h.samples || !bounded(h.last_wind_mps, 0.)))
        return false;
    const uint32_t age = h.last.release_us - h.last.time_us;
    if (age >= half_clock || (age > max_age_us && h.samples))
        return false;
    for (unsigned i = 0; i < capacity; ++i) {
        const auto& p = h.anchor[i];
        if (i >= h.samples) {
            if (p.time_us || !bounded(p.wind_mps, 0.))
                return false;
            continue;
        }
        if (!bounded(p.wind_mps, 30.))
            return false;
        if (i) {
            const uint32_t delta = p.time_us - h.anchor[i - 1u].time_us;
            // The preceding unretained observation was less than one
            // spacing past its anchor and the next sample cannot skip a gap.
            if (delta < spacing_us || delta >= spacing_us + max_gap_us)
                return false;
        }
    }
    if (!h.samples)
        return true;
    const auto& latest = h.anchor[h.samples - 1u];
    const uint32_t since_anchor = h.last.time_us - latest.time_us;
    return since_anchor < spacing_us && (since_anchor || equal(latest.wind_mps, h.last_wind_mps));
}

void append(OtWindHistory& h, uint32_t time_us, const Vector& wind) noexcept
{
    if (h.samples && time_us - h.anchor[h.samples - 1u].time_us < spacing_us)
        return;
    if (h.samples == capacity) {
        for (unsigned i = 1; i < capacity; ++i)
            h.anchor[i - 1u] = h.anchor[i];
        --h.samples;
    }
    auto& point = h.anchor[h.samples++];
    point.time_us = time_us;
    std::copy_n(wind, 3, point.wind_mps);
}

// At most 36 slopes, no heap and no data-dependent recursion.
double median(Scratch& values, unsigned count) noexcept
{
    for (unsigned i = 1; i < count; ++i) {
        const double value = values[i];
        unsigned j = i;
        while (j && values[j - 1u] > value) {
            values[j] = values[j - 1u];
            --j;
        }
        values[j] = value;
    }
    const unsigned middle = count / 2u;
    return count % 2u ? values[middle] : .5 * (values[middle - 1u] + values[middle]);
}

struct Line {
    Vector origin{}, slope{};
};

double elapsed_s(uint32_t time_us, uint32_t start_us) noexcept
{
    return static_cast<double>(time_us - start_us) * 1.e-6;
}

Line estimate(const OtWindHistory& h) noexcept
{
    // 按观测时刻计算每对样本的斜率，取中位数。五点中若只有一点
    // 受扰，十对斜率中仍有六对完全来自其余四点。
    Line line{};
    Scratch work{};
    for (unsigned axis = 0; axis < 3; ++axis) {
        unsigned count = 0u;
        for (unsigned i = 0; i < h.samples; ++i) {
            const auto& a = h.anchor[i];
            for (unsigned j = i + 1u; j < h.samples; ++j) {
                const auto& b = h.anchor[j];
                const uint32_t delta_us = b.time_us - a.time_us;
                work[count++] = (b.wind_mps[axis] - a.wind_mps[axis]) * 1.e6 / delta_us;
            }
        }
        line.slope[axis] = median(work, count);
        for (unsigned i = 0; i < h.samples; ++i) {
            const auto& p = h.anchor[i];
            const double dt = elapsed_s(p.time_us, h.anchor[0].time_us);
            work[i] = p.wind_mps[axis] - line.slope[axis] * dt;
        }
        line.origin[axis] = median(work, h.samples);
    }
    return line;
}

double peak_error(const OtWindHistory& h, const Line& line) noexcept
{
    const auto error_squared = [&](uint32_t time_us, const Vector& wind) {
        const double dt = elapsed_s(time_us, h.anchor[0].time_us);
        Vector delta{};
        for (unsigned i = 0; i < 3; ++i)
            delta[i] = wind[i] - (line.origin[i] + dt * line.slope[i]);
        return square_norm(delta);
    };
    // 新读数即使尚未成为锚点，也可立即撤销控制权。
    double peak = error_squared(h.last.time_us, h.last_wind_mps);
    for (unsigned i = 0; i < h.samples; ++i)
        peak = std::max(peak, error_squared(h.anchor[i].time_us, h.anchor[i].wind_mps));
    return std::sqrt(peak);
}

void evaluate(const OtWindHistory& h, OtWindTrend& y) noexcept
{
    y.samples = h.samples;
    if (h.samples)
        y.span_us = h.anchor[h.samples - 1u].time_us - h.anchor[0].time_us;
    if (h.samples < min_samples || y.span_us < min_span_us) {
        y.flags |= OT_WIND_TREND_WARMUP;
        return;
    }
    const auto line = estimate(h);
    y.error_mps = peak_error(h, line);
    if (y.error_mps > max_error)
        y.flags |= OT_WIND_TREND_NOISY;
    const double norm = std::sqrt(square_norm(line.slope));
    if (norm > max_rate + 1.e-11)
        y.flags |= OT_WIND_TREND_FAST;
    if (y.flags & (OT_WIND_TREND_NOISY | OT_WIND_TREND_FAST))
        return;
    // Normalize last-bit noise at exactly the rate boundary. A physically
    // excessive trend was rejected above and receives no clipped credit.
    const double scale =
        square_norm(line.slope) > max_rate * max_rate ? (max_rate - 1.e-14) / norm : 1.;
    for (unsigned i = 0; i < 3; ++i)
        y.rate_mps2[i] = line.slope[i] * scale;
    y.flags |= OT_WIND_TREND_ACTIVE;
}
} // namespace

bool same_wind_trend(const OtWindTrend& a, const OtWindTrend& b) noexcept
{
    return a.flags == b.flags && a.samples == b.samples && a.age_us == b.age_us &&
           a.span_us == b.span_us && equal(a.rate_mps2, b.rate_mps2) && a.error_mps == b.error_mps;
}

bool valid_wind_trend(const OtWindTrend& y) noexcept
{
    if (!y.flags)
        return same_wind_trend(y, {});
    // The maximum component slope is 60 m/s per 50 ms. Even a rejected
    // fit spans less than 1.65 s including the latest unretained point.
    if ((y.flags & ~all_flags) || y.samples > capacity || y.age_us >= half_clock ||
        !(y.error_mps >= 0. && y.error_mps <= 3600.) || !bounded(y.rate_mps2, max_rate) ||
        square_norm(y.rate_mps2) > max_rate * max_rate)
        return false;
    const bool active = (y.flags & OT_WIND_TREND_ACTIVE) != 0u;
    if (!active && !bounded(y.rate_mps2, 0.))
        return false;
    const unsigned flags = y.flags & ~static_cast<unsigned>(OT_WIND_TREND_REPEAT);
    if (y.age_us > max_age_us)
        return flags == (OT_WIND_TREND_STALE | OT_WIND_TREND_RESET) && y.samples == 0u &&
               y.span_us == 0u && y.error_mps == 0.;
    if (y.flags & OT_WIND_TREND_STALE)
        return false;
    if (!y.samples)
        return y.flags == (OT_WIND_TREND_REPEAT | OT_WIND_TREND_RESET | OT_WIND_TREND_WARMUP) &&
               !y.span_us && y.error_mps == 0.;
    if (y.samples == 1u) {
        if (y.span_us)
            return false;
    } else {
        const unsigned gaps = y.samples - 1u;
        if (y.span_us < gaps * spacing_us || y.span_us > gaps * (spacing_us + max_gap_us - 1u) ||
            (flags & OT_WIND_TREND_RESET))
            return false;
    }
    if (y.samples < min_samples || y.span_us < min_span_us)
        return y.error_mps == 0. && (flags == OT_WIND_TREND_WARMUP ||
                                     flags == (OT_WIND_TREND_WARMUP | OT_WIND_TREND_RESET));
    if ((flags & (OT_WIND_TREND_WARMUP | OT_WIND_TREND_RESET)) ||
        bool(flags & OT_WIND_TREND_NOISY) != (y.error_mps > max_error))
        return false;
    return active == !(flags & (OT_WIND_TREND_NOISY | OT_WIND_TREND_FAST));
}

bool wind_trend(OtWindHistory& state, const OtWindStamp& stamp, const Vector& wind_mps,
                bool frame_gap, OtWindTrend& report) noexcept
{
    if (!stamp.valid && !stamp.time_us && !stamp.release_us) {
        state = {};
        report = {};
        return true;
    }
    const uint32_t age = stamp.release_us - stamp.time_us;
    if (stamp.valid != 1u || age >= half_clock || !bounded(wind_mps, 30.) || !valid_history(state))
        return false;

    const uint32_t sample_step = stamp.time_us - state.last.time_us;
    const uint32_t release_step = stamp.release_us - state.last.release_us;
    const bool repeat = state.last.valid && sample_step == 0u;
    if (state.last.valid &&
        (sample_step >= half_clock || release_step >= half_clock || (!release_step && !repeat) ||
         (repeat && !equal(wind_mps, state.last_wind_mps))))
        return false;

    // 在所有重置路径上保留时间戳和原始风值，避免时间倒退或同戳改值。
    const bool stale = age > max_age_us;
    const bool reset = frame_gap || !state.samples || stale || sample_step > max_gap_us ||
                       release_step > max_gap_us;
    auto next = reset ? OtWindHistory{} : state;
    next.last = stamp;
    std::copy_n(wind_mps, 3, next.last_wind_mps);
    OtWindTrend y{.age_us = age};
    if (repeat)
        y.flags |= OT_WIND_TREND_REPEAT;
    if (reset)
        y.flags |= OT_WIND_TREND_RESET;
    if (stale)
        y.flags |= OT_WIND_TREND_STALE;
    else {
        if (!repeat)
            append(next, stamp.time_us, wind_mps);
        evaluate(next, y);
    }
    if (!valid_wind_trend(y))
        return false;
    state = next;
    report = y;
    return true;
}
} // namespace opentriplex
