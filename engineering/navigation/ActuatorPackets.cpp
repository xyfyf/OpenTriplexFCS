// SPDX-License-Identifier: GPL-3.0-or-later
// OTAL v1. Keep every wire offset here, independent of the host ABI.
#include "ActuatorWire.hpp"
#include <algorithm>
#include <bit>
#include <limits>

namespace opentriplex
{
namespace
{
constexpr std::array<std::uint8_t, 4> magic{'O', 'T', 'A', 'L'};
constexpr std::uint8_t version = 1;
enum class Kind : std::uint8_t { Command = 1, Readback = 2 };
constexpr unsigned path_offset = 6;
constexpr unsigned payload_offset = 32;
constexpr unsigned crc_offset = payload_offset + tracked_axis_count * 8;
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
static_assert(crc_offset + 4 == ActuatorPacket{}.size() && tracked_axis_count == 16);

constexpr auto crc_table = [] {
    std::array<std::uint32_t, 256> table{};
    for (unsigned i = 0; i < table.size(); ++i) {
        std::uint32_t word = i;
        for (unsigned bit = 0; bit < 8; ++bit)
            word = (word >> 1) ^ ((word & 1u) ? 0x82f63b78u : 0u);
        table[i] = word;
    }
    return table;
}();

std::uint32_t checksum(PacketBytes bytes, bool normalize_path = false) noexcept
{
    std::uint32_t crc = 0xffffffffu;
    for (unsigned i = 0; i < crc_offset; ++i) {
        const unsigned value = normalize_path && i == path_offset ? 0u : bytes[i];
        crc = (crc >> 8) ^ crc_table[(crc ^ value) & 255u];
    }
    return ~crc;
}

void put32(ActuatorPacket& packet, unsigned offset, std::uint32_t word) noexcept
{
    for (unsigned i = 0; i < 4; ++i)
        packet[offset + i] = static_cast<std::uint8_t>(word >> (24 - i * 8));
}

std::uint32_t get32(PacketBytes bytes, unsigned offset) noexcept
{
    std::uint32_t word = 0;
    for (unsigned i = 0; i < 4; ++i)
        word = (word << 8) | bytes[offset + i];
    return word;
}

ActuatorPacket header(Kind kind, LinkPath path, unsigned source, ReleaseTicket ticket,
                      Microseconds timestamp) noexcept
{
    ActuatorPacket packet{};
    std::copy(magic.begin(), magic.end(), packet.begin());
    packet[4] = version;
    packet[5] = static_cast<std::uint8_t>(kind);
    packet[path_offset] = static_cast<std::uint8_t>(path);
    packet[7] = static_cast<std::uint8_t>(source);
    put32(packet, 8, ticket.epoch);
    put32(packet, 12, ticket.frame);
    put32(packet, 16, timestamp);
    return packet;
}

LinkStatus inspect(PacketBytes bytes, Kind kind, LinkPath path, ReleaseTicket ticket) noexcept
{
    if (bytes.size() != ActuatorPacket{}.size())
        return LinkStatus::WrongSize;
    if (checksum(bytes) != get32(bytes, crc_offset))
        return LinkStatus::BadCrc;
    if (!std::equal(magic.begin(), magic.end(), bytes.begin()) || bytes[4] != version ||
        bytes[5] != static_cast<std::uint8_t>(kind))
        return LinkStatus::BadFormat;
    if (!wire::path_bit(path) || bytes[path_offset] != static_cast<std::uint8_t>(path))
        return LinkStatus::WrongPath;
    if (bytes[7] >= lane_count)
        return LinkStatus::WrongSource;
    if (get32(bytes, 8) != ticket.epoch)
        return LinkStatus::WrongEpoch;
    if (get32(bytes, 12) != ticket.frame)
        return LinkStatus::WrongFrame;
    return LinkStatus::Open;
}

void finish(ActuatorPacket& packet, const Actuators& values) noexcept
{
    unsigned offset = payload_offset;
    const auto write = [&](const auto& group) {
        for (double value : group) {
            const auto bits = std::bit_cast<std::uint64_t>(value);
            put32(packet, offset, static_cast<std::uint32_t>(bits >> 32));
            put32(packet, offset + 4, static_cast<std::uint32_t>(bits));
            offset += 8;
        }
    };
    write(values.thrust_newtons);
    write(values.tilt_radians);
    write(values.surface_radians);
    put32(packet, crc_offset, checksum(packet));
}

bool unpack(PacketBytes bytes, Actuators& values) noexcept
{
    unsigned offset = payload_offset;
    const auto read = [&](auto& group) {
        for (double& value : group) {
            const auto high = get32(bytes, offset);
            // Reject signaling NaNs, quiet NaNs and infinity before a
            // floating-point operation can consume the representation.
            if ((high & 0x7ff00000u) == 0x7ff00000u)
                return false;
            const std::uint64_t bits =
                (static_cast<std::uint64_t>(high) << 32) | get32(bytes, offset + 4);
            value = std::bit_cast<double>(bits);
            offset += 8;
        }
        return true;
    };
    return read(values.thrust_newtons) && read(values.tilt_radians) &&
           read(values.surface_radians) && values.within_limits();
}

bool valid_vote(unsigned lane, unsigned voters, unsigned isolated, unsigned mode) noexcept
{
    return lane < lane_count && (voters == 3 || voters == 5 || voters == 6 || voters == 7) &&
           (voters & (1u << lane)) && isolated <= 7 && !(isolated & voters) && mode < OT_FALLBACK;
}
} // namespace

LinkStatus encode_command(const Publication& publication, LinkPath path,
                          ActuatorPacket& packet) noexcept
{
    const auto& flight = publication.flight;
    if (!wire::path_bit(path))
        return LinkStatus::WrongPath;
    if (!publication.ticket.epoch)
        return LinkStatus::WrongEpoch;
    if (publication.ticket.frame != flight.frame)
        return LinkStatus::WrongFrame;
    if (!valid_vote(flight.selected_lane, flight.voting_mask, flight.isolated_mask, flight.mode) ||
        (flight.protection_flags & OT_NO_AUTHORITY))
        return LinkStatus::InvalidVote;
    if (!flight.command.valid_command())
        return LinkStatus::InvalidVector;

    packet =
        header(Kind::Command, path, flight.selected_lane, publication.ticket, publication.time_us);
    packet[20] = static_cast<std::uint8_t>(flight.voting_mask);
    packet[21] = static_cast<std::uint8_t>(flight.isolated_mask);
    packet[22] = static_cast<std::uint8_t>(flight.mode);
    finish(packet, flight.command);
    return LinkStatus::Encoded;
}

LinkStatus encode_readback(const ActuatorReadback& observation, LinkPath path,
                           ActuatorPacket& packet) noexcept
{
    if (!wire::path_bit(path))
        return LinkStatus::WrongPath;
    if (!observation.applied.ticket.epoch)
        return LinkStatus::WrongEpoch;
    if (observation.lane >= lane_count)
        return LinkStatus::WrongSource;
    if (observation.sampled_us - observation.applied_us >= wire::period)
        return LinkStatus::WrongTime;
    if (observation.faulty_axes >= (1u << tracked_axis_count) ||
        !observation.measured.within_limits())
        return LinkStatus::InvalidVector;

    packet = header(Kind::Readback, path, observation.lane, observation.applied.ticket,
                    observation.sampled_us);
    put32(packet, 20, observation.applied_us);
    put32(packet, 24, observation.applied.content_crc);
    put32(packet, 28, observation.faulty_axes);
    finish(packet, observation.measured);
    return LinkStatus::Encoded;
}

namespace wire
{
std::uint32_t command_crc(PacketBytes bytes) noexcept
{
    return checksum(bytes, true);
}

LinkStatus decode_command(LinkPath path, PacketBytes bytes, ReleaseTicket expected,
                          DeliveredCommand& command) noexcept
{
    const auto format = inspect(bytes, Kind::Command, path, expected);
    if (format != LinkStatus::Open)
        return format;
    if (bytes[23] || get32(bytes, 24) || get32(bytes, 28))
        return LinkStatus::BadFormat;
    if (!valid_vote(bytes[7], bytes[20], bytes[21], bytes[22]))
        return LinkStatus::InvalidVote;
    command = {.stamp = {expected, command_crc(bytes)},
               .published_us = get32(bytes, 16),
               .selected_lane = bytes[7],
               .voting_mask = bytes[20],
               .isolated_mask = bytes[21],
               .mode = bytes[22]};
    return unpack(bytes, command.requested) ? LinkStatus::Open : LinkStatus::InvalidVector;
}

LinkStatus decode_readback(unsigned lane, LinkPath path, PacketBytes bytes, CommandStamp expected,
                           ActuatorReadback& measured) noexcept
{
    const auto format = inspect(bytes, Kind::Readback, path, expected.ticket);
    if (format != LinkStatus::Open)
        return format;
    if (bytes[7] != lane)
        return LinkStatus::WrongSource;
    if (get32(bytes, 24) != expected.content_crc)
        return LinkStatus::WrongCommand;
    if (get32(bytes, 28) >= (1u << tracked_axis_count))
        return LinkStatus::BadFormat;
    measured = {.applied = expected,
                .applied_us = get32(bytes, 20),
                .sampled_us = get32(bytes, 16),
                .lane = lane,
                .faulty_axes = get32(bytes, 28)};
    return unpack(bytes, measured.measured) ? LinkStatus::Open : LinkStatus::InvalidVector;
}

LinkStatus pair(LinkPath path, PacketBytes bytes, ActuatorPacket& first, unsigned& paths) noexcept
{
    if (!paths)
        std::copy(bytes.begin(), bytes.end(), first.begin());
    else {
        // Compare the actual bytes, including signed zeros. Ignore only
        // the path identifier and its dependent CRC. A repeated path
        // with a changed payload is as serious as disagreement across paths.
        for (unsigned i = 0; i < crc_offset; ++i)
            if (i != path_offset && bytes[i] != first[i])
                return LinkStatus::Conflict;
    }
    if (paths & path_bit(path))
        return LinkStatus::Duplicate;
    paths |= path_bit(path);
    return paths == both ? LinkStatus::Paired : LinkStatus::Waiting;
}
} // namespace wire
} // namespace opentriplex
