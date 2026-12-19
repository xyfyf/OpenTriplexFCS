// SPDX-License-Identifier: GPL-3.0-or-later
// 接收回读时不从上一帧指令推算任何测量值。
// The same two sources must confirm the applied command and its time.
#include "ActuatorWire.hpp"
#include <bit>

namespace opentriplex
{
LinkStatus ReadbackCollector::start(const ExecutiveConfig& schedule) noexcept
{
    if (status_ != LinkStatus::Inactive)
        return LinkStatus::Busy;
    if (!wire::new_epoch(schedule.epoch, expected_.ticket.epoch))
        return LinkStatus::InvalidStart;
    first_frame_ = schedule.first_frame;
    expected_ = {{schedule.epoch, first_frame_}, 0};
    nominal_us_ = schedule.first_release_us;
    last_us_ = nominal_us_ - wire::jitter;
    status_ = LinkStatus::AwaitingPublication;
    return status_;
}

LinkStatus ReadbackCollector::expect(const Publication& publication) noexcept
{
    if (status_ == LinkStatus::Inactive)
        return status_;
    if (status_ != LinkStatus::AwaitingPublication)
        return status_ == LinkStatus::Open ? LinkStatus::Busy : LinkStatus::Inhibited;
    if (publication.ticket.epoch != expected_.ticket.epoch)
        return LinkStatus::WrongEpoch;
    if (publication.ticket.frame != expected_.ticket.frame)
        return LinkStatus::WrongFrame;
    if (!wire::valid_release(nominal_us_, publication.time_us) ||
        publication.time_us - last_us_ >= wire::half_range)
        return LinkStatus::WrongTime;

    ActuatorPacket packet{};
    const auto encoded = encode_command(publication, LinkPath::A, packet);
    if (encoded != LinkStatus::Encoded)
        return encoded;
    expected_.content_crc = wire::command_crc(packet);
    published_us_ = last_us_ = publication.time_us;
    conflicts_ = 0;
    for (auto& lane : lanes_)
        lane.paths = 0;
    status_ = LinkStatus::Open;
    return status_;
}

LinkStatus ReadbackCollector::tick(Microseconds now) noexcept
{
    if (status_ == LinkStatus::Inactive || status_ == LinkStatus::AwaitingPublication)
        return status_;
    if (status_ != LinkStatus::Open)
        return LinkStatus::Inhibited;
    if (now - last_us_ >= wire::half_range)
        status_ = LinkStatus::ClockReversed;
    else if (now - nominal_us_ > wire::period + wire::jitter)
        status_ = LinkStatus::Deadline;
    last_us_ = now;
    return status_;
}

LinkStatus ReadbackCollector::receive(unsigned lane, LinkPath path, PacketBytes bytes,
                                      Microseconds now) noexcept
{
    const auto clock = tick(now);
    if (clock != LinkStatus::Open)
        return clock;
    if (lane >= lane_count)
        return LinkStatus::WrongSource;
    const unsigned mask = 1u << lane;
    if (conflicts_ & mask)
        return LinkStatus::Conflict;

    ActuatorReadback sample{};
    const auto decoded = wire::decode_readback(lane, path, bytes, expected_, sample);
    if (decoded == LinkStatus::WrongCommand || decoded == LinkStatus::InvalidVector)
        conflicts_ |= mask;
    if (decoded != LinkStatus::Open)
        return decoded;

    // Chronology is measured from this publication. It remains valid
    // when the microsecond counter wraps between any two of these events.
    const auto applied = sample.applied_us - published_us_;
    const auto sampled = sample.sampled_us - published_us_;
    if (applied > CommandReceiver::max_delivery_us || sampled < applied ||
        sampled > now - published_us_)
        return LinkStatus::WrongTime;

    auto& reading = lanes_[lane];
    const auto result = wire::pair(path, bytes, reading.first, reading.paths);
    if (result == LinkStatus::Conflict)
        conflicts_ |= mask;
    else if (result != LinkStatus::Duplicate)
        reading.observation = sample;
    return result;
}

ReadbackReport ReadbackCollector::assemble(const AerodynamicSamples& environment) const noexcept
{
    ReadbackReport report{.status = LinkStatus::MissingFeedback, .conflicts = conflicts_};
    unsigned eligible = 0;
    for (unsigned lane = 0; lane < lane_count; ++lane) {
        const auto& reading = lanes_[lane];
        const unsigned mask = 1u << lane;
        if (reading.paths & wire::path_bit(LinkPath::A))
            report.path_a |= mask;
        if (reading.paths & wire::path_bit(LinkPath::B))
            report.path_b |= mask;
        if (reading.paths != wire::both || (conflicts_ & mask))
            continue;
        const auto& sample = reading.observation;
        report.faulty_axes[lane] = sample.faulty_axes;
        if (sample.faulty_axes)
            report.faulty_lanes |= mask;
        if (!environment[lane].qualified || environment[lane].sampled_us != sample.sampled_us)
            report.missing_air |= mask;
        if (!((report.faulty_lanes | report.missing_air) & mask))
            eligible |= mask;
    }

    // Each observer samples independently but must identify the same
    // application event. Never combine individual axes from different lanes.
    if (std::popcount(eligible) < 2)
        return report;
    for (unsigned i = 0; i < lane_count; ++i)
        for (unsigned j = i + 1; j < lane_count; ++j) {
            const unsigned members = (1u << i) | (1u << j);
            if ((eligible & members) == members &&
                lanes_[i].observation.applied_us == lanes_[j].observation.applied_us)
                report.attached_lanes |= members;
        }
    report.incoherent_time = eligible & ~report.attached_lanes;
    if (report.attached_lanes)
        report.status = LinkStatus::Attached;
    return report;
}

ReadbackReport ReadbackCollector::attach(MeasurementFrame& next,
                                         const AerodynamicSamples& environment) noexcept
{
    // Leave measurements unchanged on any refusal. Never call prepare()
    // with this input unless the report explicitly says Attached.
    const auto clock = tick(next.release_us);
    if (clock != LinkStatus::Open)
        return {.status = clock};
    if (next.number != expected_.ticket.frame + 1u)
        return {.status = LinkStatus::WrongFrame};
    if (next.release_us - nominal_us_ < wire::period - wire::jitter)
        return {.status = LinkStatus::WrongTime};

    const auto report = assemble(environment);
    if (!report.attached()) {
        status_ = report.status;
        return report;
    }
    for (unsigned i = 0; i < lane_count; ++i) {
        auto& output = next.lanes[i].feedback;
        output = {};
        if (!(report.attached_lanes & (1u << i)))
            continue;
        const auto& sample = lanes_[i].observation;
        const auto& air = environment[i];
        output = {.qualified = true,
                  .time_us = sample.sampled_us,
                  .measured = sample.measured,
                  .wing_support_fraction = air.wing_support_fraction,
                  .wind_down_mps = air.wind_down_mps,
                  .external_wind_mps = air.external_wind_mps,
                  .external_wind_time_us = air.external_wind_time_us};
    }
    nominal_us_ += wire::period;
    ++expected_.ticket.frame;
    status_ = expected_.ticket.frame == first_frame_ ? LinkStatus::EpochExhausted
                                                     : LinkStatus::AwaitingPublication;
    return report;
}

void ReadbackCollector::stop() noexcept
{
    for (auto& lane : lanes_)
        lane = {};
    conflicts_ = 0;
    status_ = LinkStatus::Inactive;
}
} // namespace opentriplex
