// SPDX-License-Identifier: GPL-3.0-or-later
#include "ActuatorLink.hpp"
#include "test_fixtures.hpp"
#include <bit>
#include <limits>

using namespace fixtures;

namespace
{
constexpr auto A = LinkPath::A;
constexpr auto B = LinkPath::B;
constexpr ExecutiveConfig schedule{.epoch = 3, .first_frame = 20, .first_release_us = 9000};
constexpr Microseconds t = schedule.first_release_us + 3300;

Publication command(ExecutiveConfig clock = schedule)
{
    Publication data{.ticket = {clock.epoch, clock.first_frame},
                     .time_us = clock.first_release_us + 3300};
    auto& out = data.flight;
    out.frame = data.ticket.frame;
    out.command = hover();
    out.command.surface_radians[2] = -.013;
    out.selected_lane = 2;
    out.voting_mask = 5;
    out.isolated_mask = 2;
    out.mode = OT_ROTOR;
    return data;
}

ActuatorPacket pack(LinkPath path, const Publication& publication = command())
{
    ActuatorPacket packet{};
    assert(encode_command(publication, path, packet) == LinkStatus::Encoded);
    return packet;
}

// Independent bitwise reference checks packet order and CRC field order.
void seal(ActuatorPacket& packet)
{
    std::uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < 160; ++i) {
        crc ^= packet[i];
        for (int count = 0; count < 8; ++count)
            crc = (crc >> 1) ^ (crc % 2 ? 0x82f63b78u : 0u);
    }
    for (unsigned i = 0; i < 4; ++i)
        packet[163 - i] = static_cast<std::uint8_t>(~crc >> (8 * i));
}

void format()
{
    CommandReceiver receiver;
    DeliveredCommand untouched{.published_us = 17};
    assert(receiver.take(t, untouched) == LinkStatus::Inactive);
    assert(receiver.start({}, hover()) == LinkStatus::InvalidStart);
    assert(receiver.start(schedule, hover()) == LinkStatus::Open);
    assert(receiver.start(schedule, hover()) == LinkStatus::Busy);

    auto sample = command();
    sample.flight.command.thrust_newtons[0] = 4096.;
    const auto expected = pack(A, sample);
    auto packet = expected;
    seal(packet);
    assert(packet == expected);
    assert(packet[0] == 'O' && packet[3] == 'L' && packet[4] == 1 && packet[5] == 1 &&
           packet[6] == 0 && packet[7] == 2 && packet[11] == 3 && packet[15] == 20 &&
           packet[20] == 5 && packet[21] == 2 && packet[32] == 0x40 && packet[33] == 0xb0);
    assert(receiver.receive(A, {}, t) == LinkStatus::WrongSize);
    assert(receiver.receive(A, PacketBytes{packet}.first(163), t) == LinkStatus::WrongSize);
    assert(receiver.receive(B, expected, t) == LinkStatus::WrongPath);
    assert(receiver.receive(static_cast<LinkPath>(5), expected, t) == LinkStatus::WrongPath);
    packet[52] ^= 1u;
    assert(receiver.receive(A, packet, t) == LinkStatus::BadCrc);
    for (auto offset : {0u, 4u, 5u, 23u, 24u, 31u}) {
        packet = expected;
        packet[offset] ^= 1u;
        seal(packet);
        assert(receiver.receive(A, packet, t) == LinkStatus::BadFormat);
    }
    packet = expected;
    packet[32] = 0x7f;
    packet[33] = 0xf0;
    packet[39] = 1;
    seal(packet);
    assert(receiver.receive(A, packet, t) == LinkStatus::InvalidVector);
    packet = expected;
    packet[20] = 3;
    seal(packet);
    assert(receiver.receive(A, packet, t) == LinkStatus::InvalidVote);
    assert(receiver.paths() == 0 && untouched.published_us == 17);

    packet = expected;
    sample.flight.frame++;
    assert(encode_command(sample, A, packet) == LinkStatus::WrongFrame);
    sample = command();
    sample.flight.voting_mask = 1;
    assert(encode_command(sample, A, packet) == LinkStatus::InvalidVote);
    sample = command();
    sample.flight.command.tilt_radians[4] = .001;
    assert(encode_command(sample, A, packet) == LinkStatus::InvalidVector);
    sample.flight.command.thrust_newtons[2] = std::numeric_limits<double>::quiet_NaN();
    assert(encode_command(sample, A, packet) == LinkStatus::InvalidVector);
    assert(packet == expected);
}

DeliveredCommand deliver(const ExecutiveConfig& config = schedule)
{
    CommandReceiver receiver;
    const auto value = command(config);
    const auto now = value.time_us;
    const auto a = pack(A, value), b = pack(B, value);
    assert(receiver.start(config, hover()) == LinkStatus::Open);
    assert(receiver.receive(B, b, now) == LinkStatus::Waiting);
    assert(receiver.receive(B, b, now) == LinkStatus::Duplicate);
    DeliveredCommand output{.published_us = 123};
    assert(receiver.take(now + 25, output) == LinkStatus::Waiting && output.published_us == 123);
    assert(receiver.receive(A, a, now + 40) == LinkStatus::Paired);
    assert(receiver.take(now + 50, output) == LinkStatus::Delivered);
    assert(output.stamp.ticket == value.ticket && output.selected_lane == 2 &&
           output.voting_mask == 5 && output.isolated_mask == 2 &&
           output.requested.surface_radians == value.flight.command.surface_radians);
    assert(output.published_us == now && output.received_us == now + 50);
    assert(receiver.take(now + 200, output) == LinkStatus::Waiting);
    assert(receiver.receive(A, a, now + 201) == LinkStatus::WrongFrame);
    assert(receiver.expected().frame == config.first_frame + 1u);
    return output;
}

void conflicts_and_motion()
{
    auto altered = command();
    altered.flight.command.surface_radians[1] = -0.;
    for (LinkPath path : {A, B}) {
        CommandReceiver rx;
        assert(rx.start(schedule, hover()) == LinkStatus::Open);
        assert(rx.receive(A, pack(A), t) == LinkStatus::Waiting);
        assert(rx.receive(path, pack(path, altered), t) == LinkStatus::Conflict);
        assert(rx.receive(B, pack(B), t) == LinkStatus::Inhibited);
        DeliveredCommand result{.published_us = 123};
        assert(rx.take(t, result) == LinkStatus::Inhibited && result.published_us == 123);
        rx.stop();
        assert(rx.start(schedule, hover()) == LinkStatus::InvalidStart);
    }
    for (unsigned fault = 0; fault < 4; ++fault) {
        CommandReceiver rx;
        assert(rx.start(schedule, hover()) == LinkStatus::Open);
        altered = command();
        auto& out = altered.flight;
        if (fault == 0)
            out.command.thrust_newtons[5] += 201.;
        if (fault == 1)
            out.command.surface_radians[3] = -.01401;
        if (fault == 2)
            out.command.tilt_radians.fill(.00171);
        if (fault == 3) {
            out.mode = OT_RELOAD;
            out.command.tilt_radians.fill(.0001);
        }
        assert(rx.receive(B, pack(B, altered), t) == LinkStatus::MotionRejected);
        assert(rx.receive(A, pack(A), t) == LinkStatus::Inhibited);
    }
}

void outage_and_wrap()
{
    CommandReceiver rx;
    DeliveredCommand result{};
    assert(rx.start(schedule, hover()) == LinkStatus::Open);
    assert(rx.receive(A, pack(A), t - 1) == LinkStatus::WrongTime);
    assert(rx.receive(A, pack(A), t) == LinkStatus::Waiting);
    assert(rx.take(t + 500, result) == LinkStatus::Waiting);
    assert(rx.take(t + 501, result) == LinkStatus::Deadline);
    assert(rx.status() == LinkStatus::Deadline);
    rx.stop();
    auto config = schedule;
    config.epoch++;
    assert(rx.start(config, hover()) == LinkStatus::Open);
    assert(rx.receive(A, pack(A), t) == LinkStatus::WrongEpoch);
    assert(rx.take(t - 1, result) == LinkStatus::ClockReversed);
    rx.stop();
    config.epoch++;
    assert(rx.start(config, hover()) == LinkStatus::Open);
    assert(rx.take(config.first_release_us + CommandReceiver::cutoff_us, result) ==
           LinkStatus::Deadline);

    CommandReceiver wrap;
    config = {
        .epoch = UINT32_MAX, .first_frame = UINT32_MAX, .first_release_us = UINT32_MAX - 3350};
    assert(wrap.start(config, hover()) == LinkStatus::Open);
    for (unsigned i = 0; i < 2; ++i) {
        auto data = command(config);
        data.flight.command.thrust_newtons[0] += 200. * (i + 1);
        assert(wrap.receive(B, pack(B, data), data.time_us + 40) == LinkStatus::Waiting);
        assert(wrap.receive(A, pack(A, data), data.time_us + 70) == LinkStatus::Paired);
        assert(wrap.take(data.time_us + 500, result) == LinkStatus::Delivered);
        ++config.first_frame;
        config.first_release_us += step;
    }
    wrap.stop();
    config.epoch = 1;
    assert(wrap.start(config, hover()) == LinkStatus::Open);
}

ActuatorReadback observation(const DeliveredCommand& cmd, unsigned lane)
{
    ActuatorReadback sample{.applied = cmd.stamp,
                            .applied_us = cmd.published_us + 100,
                            .sampled_us = cmd.published_us + 1000,
                            .lane = lane};
    sample.measured.thrust_newtons.fill(3900. + lane);
    sample.measured.tilt_radians[lane] = .0001;
    return sample;
}

ActuatorPacket feedback(const ActuatorReadback& sample, LinkPath path)
{
    ActuatorPacket packet{};
    assert(encode_readback(sample, path, packet) == LinkStatus::Encoded);
    return packet;
}

AerodynamicSamples environment(Microseconds sampled)
{
    AerodynamicSamples result{};
    result.fill({.qualified = true,
                 .sampled_us = sampled,
                 .wing_support_fraction = .01,
                 .wind_down_mps = -.125,
                 .external_wind_mps = NorthEastDown{.north = 1.5},
                 .external_wind_time_us = sampled - 7100u});
    return result;
}

void paired_feedback(const ExecutiveConfig& config)
{
    const auto emitted = command(config);
    const auto delivered = deliver(config);
    const auto now = emitted.time_us;
    ReadbackCollector box;
    assert(box.start(config) == LinkStatus::AwaitingPublication);
    assert(box.expect(emitted) == LinkStatus::Open);
    assert(box.expect(emitted) == LinkStatus::Busy);
    assert(box.receive(0, A, pack(A, emitted), now + 100) == LinkStatus::BadFormat);

    for (unsigned i = 0; i < lane_count; ++i) {
        auto sample = observation(delivered, i);
        auto a = feedback(sample, A);
        assert(box.receive((i + 1) % 3, A, a, now + 1000) == LinkStatus::WrongSource);
        assert(box.receive(i, B, a, now + 1000) == LinkStatus::WrongPath);
        assert(box.receive(i, A, a, now + 1000) == LinkStatus::Waiting);
        assert(box.receive(i, A, a, now + 1000) == LinkStatus::Duplicate);
        if (i == 1)
            sample.measured.surface_radians[0] = .01;
        assert(box.receive(i, B, feedback(sample, B), now + 1000) ==
               (i == 1 ? LinkStatus::Conflict : LinkStatus::Paired));
    }
    MeasurementFrame next = frame(config.first_frame + 1, config.first_release_us + step);
    const auto air = environment(now + 1000);
    const auto report = box.attach(next, air);
    assert(report.attached() && report.attached_lanes == 5 && report.conflicts == 2);
    assert(report.path_a == 7 && report.path_b == 5);
    assert(!next.lanes[1].feedback.qualified);
    const auto& reading = next.lanes[2].feedback;
    assert(reading.qualified && reading.measured.thrust_newtons[0] == 3902. &&
           reading.measured.surface_radians[2] == 0. && reading.time_us == now + 1000 &&
           reading.wing_support_fraction == .01 && reading.wind_down_mps == -.125 &&
           reading.external_wind_mps->north == 1.5 && reading.external_wind_time_us == now - 6100u);
    assert(box.attach(next, air).status == LinkStatus::AwaitingPublication);
    assert(box.expect(emitted) == LinkStatus::WrongFrame);
    auto following = config;
    ++following.first_frame;
    following.first_release_us += step;
    assert(box.expect(command(following)) == LinkStatus::Open);
    assert(box.receive(0, A, feedback(observation(delivered, 0), A), now + step) ==
           LinkStatus::WrongFrame);
    assert(box.receive(0, A, {}, following.first_release_us + 6001) == LinkStatus::Deadline);
    box.stop();
    assert(box.start(config) == LinkStatus::InvalidStart);
}

void insufficient_feedback()
{
    const auto delivered = deliver();
    for (unsigned cause = 0; cause < 4; ++cause) {
        ReadbackCollector box;
        assert(box.start(schedule) == LinkStatus::AwaitingPublication);
        assert(box.expect(command()) == LinkStatus::Open);
        auto air = environment(t + 1000);
        for (unsigned lane = 0; lane < 3; ++lane) {
            auto sample = observation(delivered, lane);
            if (cause == 0 && lane != 0)
                sample.faulty_axes = 1u << 15;
            if (cause == 1)
                sample.applied_us += lane;
            if (cause == 2 && lane != 0)
                air[lane].sampled_us++;
            assert(box.receive(lane, A, feedback(sample, A), t + 1150) == LinkStatus::Waiting);
            if (cause != 3 || lane == 1)
                assert(box.receive(lane, B, feedback(sample, B), t + 1150) == LinkStatus::Paired);
        }
        auto next = frame(21, schedule.first_release_us + step);
        const auto result = box.attach(next, air);
        assert(!result.attached() && result.status == LinkStatus::MissingFeedback);
        assert(next.lanes[0].feedback.measured.thrust_newtons == hover().thrust_newtons);
        assert(box.attach(next, air).status == LinkStatus::Inhibited);
        if (cause == 0)
            assert(result.faulty_lanes == 6 && result.faulty_axes[1] == 32768);
        if (cause == 1)
            assert(result.incoherent_time == 7);
        if (cause == 2)
            assert(result.missing_air == 6);
        if (cause == 3)
            assert(result.path_a == 7 && result.path_b == 2);
    }
}

void mismatched_receipt()
{
    ReadbackCollector box;
    assert(box.start(schedule) == LinkStatus::AwaitingPublication);
    assert(box.expect(command()) == LinkStatus::Open);
    auto sample = observation(deliver(), 0);
    const auto a = feedback(sample, A);
    assert(box.receive(0, A, a, t + 999) == LinkStatus::WrongTime);
    sample.applied_us = t + 501;
    assert(box.receive(0, A, feedback(sample, A), t + 1000) == LinkStatus::WrongTime);
    sample.applied_us = t + 100;
    sample.applied.content_crc ^= 1u;
    assert(box.receive(0, A, feedback(sample, A), t + 1000) == LinkStatus::WrongCommand);
    assert(box.receive(0, A, a, t + 1000) == LinkStatus::Conflict);
    assert(box.receive(1, A, a, t + 999) == LinkStatus::ClockReversed);
    sample.sampled_us = t + 99;
    ActuatorPacket packet{};
    assert(encode_readback(sample, A, packet) == LinkStatus::WrongTime);
}
} // namespace

int main()
{
    format();
    conflicts_and_motion();
    outage_and_wrap();
    paired_feedback(schedule);
    paired_feedback(
        {.epoch = UINT32_MAX, .first_frame = UINT32_MAX, .first_release_us = UINT32_MAX - 3350});
    insufficient_feedback();
    mismatched_receipt();
}
