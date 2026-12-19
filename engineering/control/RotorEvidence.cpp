// SPDX-License-Identifier: GPL-3.0-or-later
// 悬停准入 / Check the measured hover before admitting vertical motion.
#include "RotorDirector.hpp"
#include "FlightController.hpp"
#include "RotorSupport.hpp"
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

bool rotor_borne(const LaneSample& sample, double mass_kg) noexcept
{
    const auto& q = sample.navigation.attitude;
    const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (2. * (q.x * q.x + q.y * q.y) > .025 * norm ||
        !within(sample.air.wing_support_fraction, .20))
        return false;
    for (double angle : sample.measured.tilt_radians)
        if (angle > .08)
            return false;

    // 测得的垂直分力才是悬停证据。推力上界只能约束下一条指令。
    // These research thresholds apply to fractions of aircraft weight.
    const auto rotor = measured_rotor_fraction(sample, mass_kg);
    if (!rotor || *rotor < .85)
        return false;
    const double combined = *rotor + sample.air.wing_support_fraction;
    return combined >= .94 && combined <= 1.15;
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

bool RotorDirector::Evidence::accept(const LaneSample& lane, Microseconds now, bool& fresh) noexcept
{
    const auto elapsed = lane.readback_time_us - readback_us;
    if (now - lane.readback_time_us > FlightController::max_readback_age_us ||
        (seen && elapsed >= 0x80000000u))
        return false;
    fresh = !seen || elapsed != 0u;
    if (!fresh) {
        // A held packet cannot earn another dwell sample. A previous
        // voter may contribute its original evidence for one more frame.
        return lane.air.wing_support_fraction == wing_fraction &&
               lane.measured.thrust_newtons == measured.thrust_newtons &&
               lane.measured.tilt_radians == measured.tilt_radians &&
               lane.measured.surface_radians == measured.surface_radians;
    }
    readback_us = lane.readback_time_us;
    measured = lane.measured;
    wing_fraction = lane.air.wing_support_fraction;
    seen = true;
    return true;
}

unsigned RotorDirector::qualify(const SensorFrame& frame, unsigned eligible, bool arrival,
                                RotorReport& report) noexcept
{
    const auto& anchor = arrival ? destination_ : origin_;
    std::array<GroundClearance, lane_count> ranges{};
    unsigned credible = 0, fresh_stable = 0;
    for (unsigned i = 0; i < lane_count; ++i) {
        const auto& lane = frame.lanes[i];
        const auto& nav = lane.navigation;
        const unsigned bit = 1u << i;
        auto& evidence = evidence_[i];
        if (!(eligible & bit) || !lane.qualified || lane.frame != frame.number) {
            evidence.count = 0;
            continue;
        }
        bool fresh = false;
        if (!evidence.accept(lane, frame.release_us, fresh)) {
            report.reasons |= static_cast<unsigned>(RotorReason::Readback);
            evidence.count = 0;
            continue;
        }
        if (!rotor_borne(lane, mass_kg_)) {
            report.reasons |= static_cast<unsigned>(RotorReason::MeasuredSupport);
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
        if (!stable)
            evidence.count = 0;
        else if (fresh && evidence.count < stabilization_samples)
            ++evidence.count;
        report.stable_samples[i] = evidence.count;
        if (evidence.count == stabilization_samples) {
            report.stable_lanes |= bit;
            if (fresh)
                fresh_stable |= bit;
        }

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
    return fresh_stable;
}

// 两条交错的 100 Hz 总线可在相邻的 200 Hz 帧各提供一次新反馈。
// Do not count a repetition as fresh. A held readback can only complete
// the same request, on the very next frame, after the first frame won.
unsigned RotorDirector::release_pair(const SensorFrame& frame, RotorAction action,
                                     RotorReport& report) noexcept
{
    const auto prior = pending_;
    pending_ = {};
    const unsigned stable = action == RotorAction::Descend
                                ? report.stable_lanes & report.range_lanes
                                : report.stable_lanes;
    const unsigned fresh = stable & report.fresh_stable_lanes;
    const bool edge = action != RotorAction::Depart || !release_held_;
    if (!fresh || !(stable & (stable - 1u)))
        return 0u;
    if (edge && (fresh & (fresh - 1u)))
        return fresh;

    if (prior.committed && prior.action == action && prior.frame + 1u == frame.number &&
        frame.rotor.issued_frame - prior.issued < 0x80000000u) {
        const unsigned held = prior.fresh & stable & ~fresh;
        const unsigned complement = fresh & prior.eligible;
        if (complement & (complement - 1u))
            return complement;
        if (held && complement) {
            report.carried_lanes = held;
            return held | complement;
        }
    }
    // A continuously held Depart button cannot re-arm the window.
    // Climb and Descend are level commands and can make another attempt.
    if (edge) {
        pending_ = {action, frame.number, frame.rotor.issued_frame, fresh, stable, false};
        report.reasons |= static_cast<unsigned>(RotorReason::AwaitingPeer);
    }
    return 0u;
}
} // namespace opentriplex
