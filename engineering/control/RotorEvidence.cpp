// SPDX-License-Identifier: GPL-3.0-or-later
// 悬停准入 / Check the measured hover before admitting vertical motion.
#include "RotorDirector.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
bool within(double value, double limit) noexcept
{
    return value >= -limit && value <= limit;
}

bool rotor_borne(const LaneSample& sample) noexcept
{
    const auto& q = sample.navigation.attitude;
    const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!(norm >= .9999 && norm <= 1.0001) || 2. * (q.x * q.x + q.y * q.y) > .025 * norm ||
        !within(sample.air.wing_support_fraction, .20) || !sample.measured.within_limits())
        return false;
    for (double angle : sample.measured.tilt_radians)
        if (angle > .08)
            return false;
    return true;
}

bool credible_clearance(const LaneSample& lane, const GroundClearance& range, Microseconds now,
                        double pad) noexcept
{
    const auto& nav = lane.navigation;
    const double down = std::max(nav.velocity_mps.down, 0.);
    const double age = 1.e-6 * (now - range.time_us);
    const double expected = -nav.position_m.down - pad;
    // Reserve time skew and a constant-acceleration stop at 0.5 m/s².
    // This gate is local to a known, flat approach area.
    const double stop = down * down + down * (.25 + age);
    return now - range.time_us <= RotorDirector::max_range_age_us && range.vertical_m > 2. + stop &&
           range.vertical_m <= 40. &&
           within(range.vertical_m - expected, .65 + age * std::abs(nav.velocity_mps.down));
}

unsigned agreeing_ranges(const std::array<GroundClearance, lane_count>& ranges,
                         unsigned credible) noexcept
{
    unsigned pairs = 0, group = 0;
    for (unsigned i = 0; i < lane_count; ++i)
        for (unsigned j = i + 1; j < lane_count; ++j) {
            const unsigned bits = (1u << i) | (1u << j);
            if ((bits & credible) != bits)
                continue;
            const auto& a = ranges[i];
            const auto& b = ranges[j];
            const double skew = 1.e-6 * std::min(a.time_us - b.time_us, b.time_us - a.time_us);
            if (std::abs(a.vertical_m - b.vertical_m) <= .35 + 1.5 * skew) {
                group |= bits;
                ++pairs;
            }
        }
    return pairs == 1u || pairs == 3u ? group : 0u;
}
} // namespace

void RotorDirector::qualify(const SensorFrame& frame, unsigned eligible, bool arrival,
                            RotorReport& report) noexcept
{
    const auto& anchor = arrival ? destination_ : origin_;
    std::array<GroundClearance, lane_count> ranges{};
    unsigned credible = 0;
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& lane = frame.lanes[i];
        const auto& nav = lane.navigation;
        const unsigned bit = 1u << i;
        auto& evidence = evidence_[i];
        if (!(eligible & bit) || !lane.qualified || lane.frame != frame.number ||
            !rotor_borne(lane)) {
            evidence.count = 0;
            continue;
        }

        const double distance =
            std::hypot(nav.position_m.north - anchor.north, nav.position_m.east - anchor.east);
        const double groundspeed = std::hypot(nav.velocity_mps.north, nav.velocity_mps.east);
        const double height_error = -nav.position_m.down - height_;
        const double climb_error = -nav.velocity_mps.down - climb_;
        const bool tracking = distance <= 3. && groundspeed <= 1.25 && within(height_error, 1.) &&
                              within(climb_error, .75);
        if (tracking)
            report.tracking_lanes |= bit;
        const bool stable = tracking && distance <= 1. && groundspeed <= .40 &&
                            within(height_error, .35) && within(nav.velocity_mps.down, .25) &&
                            within(nav.angular_rate_rad_s.forward, .10) &&
                            within(nav.angular_rate_rad_s.right, .10) &&
                            within(nav.angular_rate_rad_s.down, .12) && climb_ == 0.;
        const auto elapsed = lane.readback_time_us - evidence.readback_us;
        const bool fresh = !evidence.seen || (elapsed && elapsed < 0x80000000u);
        if (!stable)
            evidence.count = 0;
        else if (fresh && evidence.count < stabilization_samples)
            ++evidence.count;
        evidence.seen = true;
        evidence.readback_us = lane.readback_time_us;
        report.stable_samples[i] = evidence.count;
        if (evidence.count == stabilization_samples)
            report.stable_lanes |= bit;

        if (!arrival || !tracking || !nav.clearance)
            continue;
        const auto& range = *nav.clearance;
        if (!credible_clearance(lane, range, frame.release_us,
                                procedure_.arrival->surface_height_m))
            continue;
        // A repeated epoch is allowed for slower instruments. Its
        // payload cannot change while it supports an approach.
        if (evidence.range) {
            const auto delta = range.time_us - evidence.range->time_us;
            if (delta >= 0x80000000u || (!delta && range.vertical_m != evidence.range->vertical_m))
                continue;
        }
        evidence.range = ranges[i] = range;
        credible |= bit;
    }
    if (arrival)
        report.range_lanes = agreeing_ranges(ranges, credible);
}
} // namespace opentriplex
