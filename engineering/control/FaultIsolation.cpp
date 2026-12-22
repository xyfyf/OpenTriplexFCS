// SPDX-License-Identifier: GPL-3.0-or-later
#include "FaultIsolation.hpp"
#include "FlightCodec.hpp"
#include <algorithm>
#include <bit>
#include <cmath>

namespace opentriplex
{
namespace
{
// A stationary surface at trim is unobservable. Require motion in the
// reference model before considering a jam, including after a reversal.
bool immobile(double before, double expected, double actual, double excitation) noexcept
{
    return std::abs(expected - before) >= excitation &&
           std::abs(actual - before) < .12 * std::abs(expected - before);
}

unsigned discrepancies(const F11Actuators& before, const F11Actuators& expected,
                       const F11Actuators& measured, const F11Actuators& command,
                       double gain) noexcept
{
    unsigned axes{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        // The innovation of a power loss is approximately gain*command.
        // Require both a deficit and actual spin-down or persistently low output.
        if (command.thrust[i] >= 200. &&
            expected.thrust[i] - measured.thrust[i] > std::max(3., .45 * gain * command.thrust[i]) &&
            (measured.thrust[i] < (1. - .4 * gain) * before.thrust[i] ||
             measured.thrust[i] < .15 * command.thrust[i]))
            axes |= 1u << i;
        if (immobile(before.tilt[i], expected.tilt[i], measured.tilt[i], .0003))
            axes |= 1u << (6u + i);
    }
    for (unsigned i = 0; i < F11_SURFACES; ++i)
        if (immobile(before.surface[i], expected.surface[i], measured.surface[i], .0004))
            axes |= 1u << (12u + i);
    return axes;
}
} // namespace

bool FaultIsolation::start(FrameNumber first, Microseconds release, ActuatorResponse model) noexcept
{
    if (active_ || !model.valid())
        return false;
    model_ = model;
    next_ = first;
    release_ = release;
    active_ = true;
    return true;
}

FaultEvidence FaultIsolation::inspect(const SensorFrame& f, const Actuators& previous) noexcept
{
    if (!active_ || next_ != f.number || release_ != f.release_us || !previous.within_limits())
        return {};
    auto staged = lanes_;
    const auto issued = codec::pack(previous);
    unsigned usable{}, suspects{};
    std::array<unsigned, 16> votes{};
    for (unsigned i = 0; i < lane_count; ++i) {
        auto& lane = staged[i];
        const auto& sample = f.lanes[i];
        if (!sample.qualified || sample.frame != f.number ||
            sample.readback_time_us != f.release_us || !sample.measured.within_limits()) {
            lane = {};
            continue;
        }
        usable |= 1u << i;
        const auto measured = codec::pack(sample.measured);
        if (lane.valid) {
            const auto expected = model_.predict(F11Sense{.feedback = lane.measured}, issued);
            if (!expected)
                return {};
            const unsigned axes = discrepancies(lane.measured, *expected, measured, issued,
                                                -std::expm1(-F11_DT / model_.thrust_tau));
            suspects |= axes;
            for (unsigned j = 0; j < votes.size(); ++j) {
                auto& count = lane.evidence[j];
                count = (axes & (1u << j)) ? std::min(3u, count + 1u) : 0u;
                if (count == 3u)
                    votes[j] |= 1u << i;
            }
        }
        lane.valid = true;
        lane.measured = measured;
    }
    if (std::popcount(usable) < 2)
        return {};
    unsigned confirmed = latched_;
    for (unsigned j = 0; j < votes.size(); ++j)
        if (std::popcount(votes[j]) >= 2)
            confirmed |= 1u << j;
    unsigned group = latched_ ? witnesses_ & usable :
                           confirmed ? votes[static_cast<unsigned>(std::countr_zero(confirmed))] : usable;
    for (unsigned j = 0; j < votes.size(); ++j)
        if ((confirmed & ~latched_) & (1u << j))
            group &= votes[j];
    if (std::popcount(group) < 2)
        return {};
    latched_ = confirmed;
    witnesses_ = group;
    lanes_ = staged;
    ++next_;
    release_ += 5000u;
    FaultEvidence report{.frame = f.number, .voters = group, .suspect_axes = suspects,
                         .confirmed_axes = confirmed};
    if (confirmed && confirmed < 64u)
        report.joint_motor_witnesses = group;
    if (std::popcount(confirmed) > 1)
        report.state = IsolationState::Ambiguous;
    else if (confirmed) {
        report.state = IsolationState::Confirmed;
        report.motor_off = confirmed & 63u;
        report.tilt_jam = (confirmed >> 6u) & 63u;
        report.surface_lock = confirmed >> 12u;
    } else
        report.state = suspects ? IsolationState::Suspect : IsolationState::Monitoring;
    return report;
}
} // namespace opentriplex
