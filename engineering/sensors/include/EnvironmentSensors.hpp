// SPDX-License-Identifier: GPL-3.0-or-later
// Optional devices for the host acquisition API. Each tick performs a
// bounded set of transactions. The bus owner must bound each callback.
#pragma once
#include "sensors.h"
#include <cstdint>
#include <optional>

namespace opentriplex
{
struct SlantRange {
    std::uint32_t time_us{};
    double metres{};
};

struct AmbientReading {
    std::uint32_t time_us{};
    double celsius{}, relative_humidity_percent{};
};

template <typename Observation> struct Conversion {
    SResult reading{S_WAIT};
    SResult trigger{S_WAIT};
    std::optional<Observation> sample{};
};

// Garmin LIDAR-Lite v3, single-shot, default 7-bit address. This device
// requires STOP between a register pointer write and the subsequent read.
class LidarLiteV3 final
{
  public:
    static constexpr std::uint32_t maximum_delay_us = 25000;
    [[nodiscard]] Conversion<SlantRange> poll(const SensorBus& bus, std::uint32_t now_us) noexcept;
    [[nodiscard]] std::uint8_t last_status() const noexcept { return status_; }
    void reset() noexcept { *this = {}; }

  private:
    std::uint32_t last_us_{}, trigger_us_{}, busy_since_{};
    std::uint8_t status_{};
    bool started_{}, pending_{}, busy_{};
};

// Sensirion SHT3x-DIS. The reported temperature needs its own installation
// and exposure assessment before being used as outside air temperature.
class Sht3x final
{
  public:
    static constexpr std::uint32_t conversion_us = 16000;
    static constexpr std::uint32_t period_us = 100000;
    [[nodiscard]] Conversion<AmbientReading> poll(const SensorBus& bus, std::uint8_t address,
                                                  std::uint32_t now_us) noexcept;
    void reset() noexcept { *this = {}; }

  private:
    std::uint32_t last_us_{}, trigger_us_{};
    std::uint8_t address_{};
    bool started_{}, pending_{}, triggered_{};
};
} // namespace opentriplex
