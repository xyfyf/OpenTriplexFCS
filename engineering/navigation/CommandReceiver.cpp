// SPDX-License-Identifier: GPL-3.0-or-later
// 同一整帧必须经两路一致送达，接收端追踪自己的上一帧。
// A matched pair becomes consumable once, before the next input window.
#include "ActuatorWire.hpp"

namespace opentriplex
{
static_assert(FlightExecutive::closes_us + CommandReceiver::max_delivery_us <=
              CommandReceiver::cutoff_us);

LinkStatus CommandReceiver::start(const ExecutiveConfig& schedule,
                                  const Actuators& previous) noexcept
{
    if (status_ != LinkStatus::Inactive)
        return LinkStatus::Busy;
    if (!wire::new_epoch(schedule.epoch, expected_.epoch) || !previous.valid_command())
        return LinkStatus::InvalidStart;
    first_frame_ = schedule.first_frame;
    expected_ = {schedule.epoch, first_frame_};
    nominal_us_ = schedule.first_release_us;
    last_us_ = nominal_us_ - wire::jitter;
    previous_ = previous;
    status_ = LinkStatus::Open;
    return status_;
}

LinkStatus CommandReceiver::inhibit(LinkStatus reason) noexcept
{
    status_ = reason;
    paths_ = 0;
    candidate_ = {};
    return reason;
}

LinkStatus CommandReceiver::tick(Microseconds now) noexcept
{
    if (status_ == LinkStatus::Inactive)
        return status_;
    if (status_ != LinkStatus::Open && status_ != LinkStatus::Waiting &&
        status_ != LinkStatus::Paired)
        return LinkStatus::Inhibited;
    if (now - last_us_ >= wire::half_range)
        return inhibit(LinkStatus::ClockReversed);
    last_us_ = now;
    if (now - (nominal_us_ + cutoff_us) < wire::half_range ||
        (paths_ && now - candidate_.published_us > max_delivery_us))
        return inhibit(LinkStatus::Deadline);
    return LinkStatus::Open;
}

LinkStatus CommandReceiver::receive(LinkPath path, PacketBytes bytes, Microseconds now) noexcept
{
    const auto clock = tick(now);
    if (clock != LinkStatus::Open)
        return clock;
    DeliveredCommand command{};
    const auto decoded = wire::decode_command(path, bytes, expected_, command);
    if (decoded != LinkStatus::Open)
        return decoded;
    if (!wire::valid_release(nominal_us_, command.published_us) ||
        now - command.published_us > max_delivery_us)
        return LinkStatus::WrongTime;
    if (!command.requested.follows(previous_, command.mode))
        return inhibit(LinkStatus::MotionRejected);

    const auto result = wire::pair(path, bytes, first_, paths_);
    if (result == LinkStatus::Conflict)
        return inhibit(result);
    if (result != LinkStatus::Duplicate) {
        status_ = result;
        candidate_ = command;
    }
    return result;
}

LinkStatus CommandReceiver::take(Microseconds now, DeliveredCommand& result) noexcept
{
    const auto clock = tick(now);
    if (clock != LinkStatus::Open)
        return clock;
    if (paths_ != wire::both)
        return LinkStatus::Waiting;

    candidate_.received_us = now;
    result = candidate_;
    previous_ = candidate_.requested;
    nominal_us_ += wire::period;
    ++expected_.frame;
    // One frame-number wrap is permitted, reuse of a ticket is not.
    status_ = expected_.frame == first_frame_ ? LinkStatus::EpochExhausted : LinkStatus::Open;
    paths_ = 0;
    candidate_ = {};
    return LinkStatus::Delivered;
}

void CommandReceiver::stop() noexcept
{
    // Preserve the epoch so restarting cannot reopen the same ticket.
    paths_ = 0;
    first_ = {};
    candidate_ = {};
    previous_ = {};
    status_ = LinkStatus::Inactive;
}
} // namespace opentriplex
