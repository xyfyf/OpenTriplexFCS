// SPDX-License-Identifier: GPL-3.0-or-later
// 环境温湿度 / SHT3x-DIS single-shot high repeatability, no clock stretching.
// Both data words have their own CRC-8. An invalid word rejects the sample.
#include "EnvironmentSensors.hpp"
#include <array>

namespace opentriplex
{
namespace
{
bool word_valid(const std::uint8_t *data) noexcept
{
    unsigned crc = 0xffu;
    for (unsigned byte = 0; byte < 2; ++byte) {
        crc ^= data[byte];
        for (unsigned bit = 0; bit < 8; ++bit) {
            const unsigned feedback = (crc & 0x80u) ? 0x31u : 0u;
            crc = ((crc << 1u) ^ feedback) & 0xffu;
        }
    }
    return crc == data[2];
}

double unit_value(const std::uint8_t *word) noexcept
{
    return (word[0] * 256u + word[1]) / 65535.;
}

SResult read_environment(const SensorBus& bus, std::uint8_t address, std::uint32_t epoch,
                         std::optional<AmbientReading>& out) noexcept
{
    std::array<std::uint8_t, 6> data{};
    if (!bus.i2c(bus.ctx, address, nullptr, 0, data.data(), data.size()))
        return S_IO;
    if (!word_valid(data.data()) || !word_valid(data.data() + 3))
        return S_CHECKSUM;
    const double temperature = -45. + 175. * unit_value(data.data());
    if (temperature < -40. || temperature > 125.)
        return S_CLIP;
    out = AmbientReading{epoch, temperature, 100. * unit_value(data.data() + 3)};
    return S_OK;
}
} // namespace

Conversion<AmbientReading> Sht3x::poll(const SensorBus& bus, std::uint8_t address,
                                       std::uint32_t now) noexcept
{
    if (!bus.i2c || (address != 0x44 && address != 0x45) || (started_ && address_ != address))
        return {.reading = S_CONFIG};
    if (started_ && (now == last_us_ || now - last_us_ >= 0x80000000u))
        return {.reading = S_STALE};
    started_ = true;
    address_ = address;
    last_us_ = now;
    const auto elapsed = now - trigger_us_;
    Conversion<AmbientReading> result{};
    if (pending_) {
        if (elapsed < conversion_us)
            return result;
        result.reading = elapsed > period_us
                             ? S_TIMEOUT
                             : read_environment(bus, address_, trigger_us_, result.sample);
        pending_ = false;
    }
    if (triggered_ && elapsed < period_us)
        return result;

    constexpr std::array<std::uint8_t, 2> command{0x24, 0x00};
    if (bus.i2c(bus.ctx, address_, command.data(), command.size(), nullptr, 0)) {
        trigger_us_ = now;
        pending_ = triggered_ = true;
        result.trigger = S_OK;
    } else {
        triggered_ = false;
        result.trigger = S_IO;
    }
    return result;
}
} // namespace opentriplex
