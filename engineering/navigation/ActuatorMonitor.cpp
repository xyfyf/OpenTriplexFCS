// SPDX-License-Identifier: GPL-3.0-or-later
#include "ActuatorMonitor.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr Microseconds half_range = 0x80000000u;
constexpr Microseconds period = FlightController::period_us;
constexpr Microseconds jitter = FlightController::allowed_release_error_us;
constexpr Microseconds readback_age = FlightController::max_readback_age_us;
constexpr unsigned all_lanes = (1u << lane_count) - 1u;
static_assert(lane_count == 3 && tracked_axis_count == 16);

bool valid(double value, double low, double high) noexcept
{
    return value >= low && value <= high;
}

bool valid_band(const TrackingBand& band, double range) noexcept
{
    return band.lag_us <= ActuatorMonitor::max_lag_us && valid(band.tolerance, 0., range) &&
           band.tolerance < range && valid(band.lane_tolerance, 0., range) &&
           band.lane_tolerance < range &&
           valid(band.rate_per_s, 0., range * 1000000. / readback_age);
}

bool identical(const Actuators& a, const Actuators& b) noexcept
{
    return a.thrust_newtons == b.thrust_newtons && a.tilt_radians == b.tilt_radians &&
           a.surface_radians == b.surface_radians;
}

const TrackingBand& band_at(const TrackingLimits& limits, unsigned axis) noexcept
{
    if (axis < F11_STATIONS)
        return limits.thrust_n;
    if (axis < 2 * F11_STATIONS)
        return limits.tilt_rad;
    return limits.surface_rad;
}

double value_at(const Actuators& vector, unsigned axis) noexcept
{
    if (axis < F11_STATIONS)
        return vector.thrust_newtons[axis];
    if (axis < 2 * F11_STATIONS)
        return vector.tilt_radians[axis - F11_STATIONS];
    return vector.surface_radians[axis - 2 * F11_STATIONS];
}

bool pair(unsigned mask) noexcept
{
    return mask == 3u || mask == 5u || mask == 6u || mask == all_lanes;
}

bool agree(const TrackingLimits& limits, const AirframeFeedback& a,
           const AirframeFeedback& b) noexcept
{
    const auto skew_us = std::min(a.time_us - b.time_us, b.time_us - a.time_us);
    const double seconds = static_cast<double>(skew_us) * 1.e-6;
    for (unsigned axis = 0; axis < tracked_axis_count; ++axis) {
        const auto& band = band_at(limits, axis);
        const double difference = value_at(a.measured, axis) - value_at(b.measured, axis);
        if (std::abs(difference) > band.lane_tolerance + band.rate_per_s * seconds)
            return false;
    }
    return true;
}

// Require a single mutually compatible set. Two overlapping pairs with
// incompatible outer lanes cannot select a trustworthy complete vector.
TrackingStatus consensus(const TrackingLimits& limits, const MeasurementFrame& frame,
                         unsigned candidates, TrackingReport& result) noexcept
{
    if (!pair(candidates))
        return TrackingStatus::InsufficientReadback;
    unsigned pairs = 0, members = 0;
    for (unsigned left = 0; left < lane_count; ++left) {
        for (unsigned right = left + 1; right < lane_count; ++right) {
            const unsigned mask = (1u << left) | (1u << right);
            if ((candidates & mask) != mask)
                continue;
            if (!agree(limits, frame.lanes[left].feedback, frame.lanes[right].feedback))
                continue;
            ++pairs;
            members |= mask;
        }
    }
    if (pairs == 0 || pairs == 2) {
        result.disagreement_lanes = candidates;
        return pairs == 0 ? TrackingStatus::NoAgreement : TrackingStatus::AmbiguousAgreement;
    }
    result.usable_lanes = members;
    result.disagreement_lanes = candidates & ~members;
    return TrackingStatus::Accepted;
}
} // namespace

bool ActuatorMonitor::start(const TrackingLimits& limits, const Actuators& previous,
                            Microseconds initial_release_us) noexcept
{
    if (size_ || !previous.within_limits() || !valid_band(limits.thrust_n, 7000.) ||
        !valid_band(limits.tilt_rad, F11_HALF_PI) || !valid_band(limits.surface_rad, 1.2) ||
        limits.confirmation_samples < 2u || limits.confirmation_samples > 255u)
        return false;

    // Seed the command active before the oldest possible first readback.
    limits_ = limits;
    expected_release_us_ = initial_release_us;
    publications_[0] = {initial_release_us - max_lag_us - readback_age - jitter, previous};
    size_ = 1;
    return true;
}

bool ActuatorMonitor::residuals(const AirframeFeedback& reading, Outside& outside) const noexcept
{
    // The earliest possible sample still has history back to the lag
    // boundary when the buffer is full, including opposing release jitter.
    static_assert((capacity - 1u) * period >= max_lag_us + readback_age + 2u * jitter);
    const auto& oldest = publications_[(head_ + capacity + 1u - size_) % capacity];
    const auto coverage = reading.time_us - oldest.time_us;
    if (coverage >= half_range)
        return false;

    // Search backwards in publication time, skipping every command
    // newer than the readback. Include the zero-order-held command
    // already active when the lag interval opened, even if its original
    // publication predates the interval. Reversals need both extrema.
    for (unsigned axis = 0; axis < tracked_axis_count; ++axis) {
        const auto& band = band_at(limits_, axis);
        if (coverage < band.lag_us)
            return false;
        const double measured = value_at(reading.measured, axis);
        bool within_lower = false, within_upper = false;
        for (unsigned offset = 0; offset < size_; ++offset) {
            const auto& command = publications_[(head_ + capacity - offset) % capacity];
            const auto age = reading.time_us - command.time_us;
            if (age >= half_range)
                continue;
            const double requested = value_at(command.value, axis);
            within_lower |= measured >= requested - band.tolerance;
            within_upper |= measured <= requested + band.tolerance;
            // Once the reading is bracketed, older demands can only
            // widen the envelope. Steady commands usually stop here.
            if ((within_lower && within_upper) || age >= band.lag_us)
                break;
        }
        if (!within_lower)
            outside.low |= 1u << axis;
        if (!within_upper)
            outside.high |= 1u << axis;
    }
    return true;
}

TrackingReport ActuatorMonitor::inspect(const MeasurementFrame& frame) noexcept
{
    TrackingReport result{};
    if (!size_)
        return result;
    if (pending_) {
        result.status = TrackingStatus::AwaitingPublication;
        return result;
    }
    if (numbered_ && frame.number != expected_frame_) {
        result.status = TrackingStatus::WrongFrame;
        return result;
    }
    const auto now = frame.release_us;
    if ((now - expected_release_us_ > jitter && expected_release_us_ - now > jitter) ||
        now - publications_[head_].time_us >= half_range) {
        result.status = TrackingStatus::InvalidTime;
        return result;
    }

    unsigned candidates = 0, fresh = 0;
    for (unsigned lane = 0; lane < lane_count; ++lane) {
        const unsigned mask = 1u << lane;
        const auto& sample = frame.lanes[lane].feedback;
        if (!sample.qualified || !sample.measured.within_limits()) {
            result.invalid_lanes |= mask;
            continue;
        }
        if (now - sample.time_us > readback_age) {
            result.stale_lanes |= mask;
            continue;
        }
        const auto& last = observations_[lane];
        const bool previous = (seen_lanes_ & mask) && now - last.time_us <= readback_age;
        if (previous && sample.time_us - last.time_us >= half_range) {
            result.stale_lanes |= mask;
            continue;
        }
        if (previous && sample.time_us == last.time_us) {
            // A held bus may repeat bytes, never change the payload
            // without advancing the timestamp.
            if (!identical(last.value, sample.measured)) {
                result.invalid_lanes |= mask;
                continue;
            }
        } else
            fresh |= mask;
        candidates |= mask;
    }

    result.status = consensus(limits_, frame, candidates, result);
    if (result.status != TrackingStatus::Accepted)
        return result;
    result.fresh_lanes = fresh & result.usable_lanes;
    std::array<Outside, lane_count> errors{};
    for (unsigned lane = 0; lane < lane_count; ++lane) {
        if (!(result.usable_lanes & (1u << lane)))
            continue;
        if (!residuals(frame.lanes[lane].feedback, errors[lane])) {
            result.status = TrackingStatus::HistoryUnavailable;
            return result;
        }
    }

    // Each confirmation consumes a distinct pair of measurements.
    // Staggered buses can contribute in separate frames. A held reading
    // can maintain a suspicion but cannot be counted twice. Changing the
    // direction of an error or losing the matching pair breaks its run.
    auto next = evidence_;
    for (unsigned axis = 0; axis < tracked_axis_count; ++axis) {
        const unsigned bit = 1u << axis;
        unsigned high = 0, low = 0;
        for (unsigned lane = 0; lane < lane_count; ++lane) {
            if (errors[lane].high & bit)
                high |= 1u << lane;
            if (errors[lane].low & bit)
                low |= 1u << lane;
        }
        auto& evidence = next[axis];
        const int direction = pair(high) ? 1 : pair(low) ? -1 : 0;
        if (direction != evidence.direction)
            evidence = {};
        if (direction == 0)
            continue;
        result.suspect_axes |= bit;
        evidence.direction = direction;
        const unsigned witnesses = direction > 0 ? high : low;
        evidence.unused_lanes = (evidence.unused_lanes | result.fresh_lanes) & witnesses;
        if (pair(evidence.unused_lanes)) {
            ++evidence.count;
            evidence.unused_lanes = 0;
        }
        result.consecutive[axis] = evidence.count;
        if (evidence.count >= limits_.confirmation_samples)
            result.failed_axes |= bit;
    }
    if (result.failed_axes) {
        result.status = TrackingStatus::TrackingFailure;
        return result;
    }

    for (unsigned lane = 0; lane < lane_count; ++lane) {
        const unsigned mask = 1u << lane;
        if (now - observations_[lane].time_us > readback_age)
            seen_lanes_ &= ~mask;
        if (!(fresh & mask))
            continue;
        const auto& sample = frame.lanes[lane].feedback;
        observations_[lane] = {sample.time_us, sample.measured};
        seen_lanes_ |= mask;
    }
    evidence_ = next;
    expected_frame_ = frame.number + 1;
    numbered_ = true;
    pending_release_us_ = now;
    pending_ = true;
    return result;
}

bool ActuatorMonitor::record(const Actuators& published, Microseconds publication_us) noexcept
{
    if (!pending_ || !published.within_limits() || publication_us - pending_release_us_ >= period ||
        publication_us == publications_[head_].time_us ||
        publication_us - publications_[head_].time_us >= half_range)
        return false;
    head_ = (head_ + 1u) % capacity;
    publications_[head_] = {publication_us, published};
    if (size_ < capacity)
        ++size_;
    expected_release_us_ += period;
    pending_ = false;
    return true;
}

void ActuatorMonitor::reset() noexcept
{
    // Invalidate history in place. Constructing a second 64-command
    // ring for assignment would put the entire buffer on the stack.
    head_ = size_ = seen_lanes_ = 0;
    evidence_.fill({});
    numbered_ = pending_ = false;
    expected_release_us_ = pending_release_us_ = 0;
    expected_frame_ = 0;
}
} // namespace opentriplex
