// SPDX-License-Identifier: GPL-3.0-or-later
// 激光测距 / Garmin LIDAR-Lite v3. Register protocol in the v3 manual,
// pp. 4, 6–9. No polling loop and no stale result after a lost trigger.
#include "EnvironmentSensors.hpp"
#include <array>

namespace opentriplex
{
namespace
{
constexpr std::uint8_t address = 0x62;
constexpr unsigned busy = 0x01, overflow = 0x04, invalid = 0x08;
constexpr unsigned secondary = 0x10, healthy = 0x20, process_error = 0x40;

bool read_register(const SensorBus& bus, std::uint8_t reg, std::uint8_t *out,
                   std::size_t count) noexcept
{
    // A combined transfer would emit repeated START, unsupported by v3.
    return bus.i2c(bus.ctx, address, &reg, 1, nullptr, 0) &&
           bus.i2c(bus.ctx, address, nullptr, 0, out, count);
}

SResult read_distance(const SensorBus& bus, std::uint8_t status, std::uint32_t epoch,
                      std::optional<SlantRange>& out) noexcept
{
    if (!(status & healthy) || (status & (process_error | invalid)))
        return S_BAD;
    // Conservative local approach policy. Preserve the status byte so
    // the caller can distinguish ambiguous returns from signal clipping.
    if (status & secondary)
        return S_BAD;
    if (status & overflow)
        return S_CLIP;
    // Bit 1 indicates periodic reference saturation, not a missing echo.
    std::array<std::uint8_t, 2> bytes{};
    if (!read_register(bus, 0x8f, bytes.data(), bytes.size()))
        return S_IO;
    const unsigned centimetres = 256u * bytes[0] + bytes[1];
    if (centimetres < 15u || centimetres > 4000u)
        return S_CLIP;
    out = SlantRange{epoch, .01 * centimetres};
    return S_OK;
}
} // namespace

Conversion<SlantRange> LidarLiteV3::poll(const SensorBus& bus, std::uint32_t now) noexcept
{
    if (!bus.i2c)
        return {.reading = S_CONFIG};
    if (started_ && (now == last_us_ || now - last_us_ >= 0x80000000u))
        return {.reading = S_STALE};
    last_us_ = now;
    started_ = true;
    Conversion<SlantRange> result{};
    if (!read_register(bus, 0x01, &status_, 1)) {
        pending_ = false;
        busy_ = false;
        return {.reading = S_IO};
    }
    if (status_ & busy) {
        if (!busy_)
            busy_since_ = pending_ ? trigger_us_ : now;
        busy_ = true;
        if (now - busy_since_ >= maximum_delay_us) {
            pending_ = false;
            result.reading = S_TIMEOUT;
        }
        return result;
    }
    busy_ = false;
    if (pending_) {
        result.reading = now - trigger_us_ > maximum_delay_us
                             ? S_TIMEOUT
                             : read_distance(bus, status_, trigger_us_, result.sample);
        pending_ = false;
    }

    // Only consume a completion after our own successful start command.
    // If the new trigger fails, the preceding valid measurement stands.
    constexpr std::array<std::uint8_t, 2> command{0x00, 0x04};
    if (bus.i2c(bus.ctx, address, command.data(), command.size(), nullptr, 0)) {
        pending_ = true;
        trigger_us_ = now;
        result.trigger = S_OK;
    } else
        result.trigger = S_IO;
    return result;
}
} // namespace opentriplex
