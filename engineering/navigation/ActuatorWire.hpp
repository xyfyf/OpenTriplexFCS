// SPDX-License-Identifier: GPL-3.0-or-later
// Internal wire primitives used only by the two receiving endpoints.
#pragma once
#include "ActuatorLink.hpp"

namespace opentriplex::wire
{
constexpr Microseconds half_range = 0x80000000u;
constexpr Microseconds period = FlightExecutive::period_us;
constexpr Microseconds jitter = FlightController::allowed_release_error_us;
constexpr unsigned both = 3;

constexpr bool new_epoch(std::uint32_t candidate, std::uint32_t last) noexcept
{
    return candidate && (!last || (candidate != last && candidate - last < half_range));
}

constexpr bool valid_release(Microseconds nominal, Microseconds published) noexcept
{
    return published - nominal >= FlightExecutive::opens_us &&
           published - nominal < FlightExecutive::closes_us;
}

constexpr unsigned path_bit(LinkPath path) noexcept
{
    return path == LinkPath::A ? 1u : path == LinkPath::B ? 2u : 0u;
}

// Parsed fields must pass both structural checks and the caller's
// time window before this copy can contribute to a pair.
[[nodiscard]] LinkStatus decode_command(LinkPath path, PacketBytes bytes, ReleaseTicket expected,
                                        DeliveredCommand& command) noexcept;
[[nodiscard]] LinkStatus decode_readback(unsigned lane, LinkPath path, PacketBytes bytes,
                                         CommandStamp expected,
                                         ActuatorReadback& measured) noexcept;
[[nodiscard]] LinkStatus pair(LinkPath path, PacketBytes bytes, ActuatorPacket& first,
                              unsigned& paths) noexcept;
[[nodiscard]] std::uint32_t command_crc(PacketBytes bytes) noexcept;
} // namespace opentriplex::wire
