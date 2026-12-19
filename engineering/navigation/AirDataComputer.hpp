// SPDX-License-Identifier: GPL-3.0-or-later
// Air-data reduction for a forward-facing subsonic pitot-static probe.
// The caller supplies an actual ambient static temperature. Neither the
// MS4525DO die temperature nor the BMP280 die temperature measures OAT.
#pragma once
#include "sensors.h"
#include <cstdint>

namespace opentriplex
{
struct PitotReading {
    // Dynamic pressure for the estimator, after any probe correction.
    Pressure differential{};
    double density_kg_m3{};
};

struct OutsideAirTemperature {
    std::uint32_t time_us{};
    double celsius{};
};

struct ProbeCalibration {
    double zero_pa{};
    double scale{1.};
    double reference_die_c{25.};
    double zero_slope_pa_per_c{};

    [[nodiscard]] bool valid() const noexcept;
};

enum class PitotStatus {
    NotMeasured,
    InvalidCalibration,
    InvalidProbe,
    WaitingForStatic,
    WaitingForTemperature,
    StaleStatic,
    InvalidStatic,
    StaleTemperature,
    InvalidTemperature,
    InvalidDensity,
    ReversePressure,
    OutOfRange,
    SuppliedDensity,
    Corrected
};

struct PitotSolution {
    PitotStatus status{PitotStatus::NotMeasured};
    PitotReading reading{};
    double calibrated_difference_pa{}, axial_speed_mps{}, equivalent_speed_mps{};
    double sound_speed_mps{}, mach{}; // only available with Corrected
    [[nodiscard]] bool accepted() const noexcept
    {
        return status == PitotStatus::Corrected || status == PitotStatus::SuppliedDensity;
    }
};

class AirDataComputer final
{
  public:
    // Allow the complete 25 ms downstream pressure retention time, even
    // if the dynamic pressure observation is delivered on a later tick.
    static constexpr std::uint32_t static_lifetime_us = 100000;
    static constexpr std::uint32_t temperature_lifetime_us = 500000;

    // Compressible, isentropic dry-air reduction. All input timestamps
    // refer to acquisition, never to completion of the I2C transfer.
    [[nodiscard]] static PitotSolution
    from_static(const Pressure& differential, const Pressure& ambient,
                const OutsideAirTemperature& temperature,
                const ProbeCalibration& calibration = {}) noexcept;

    // Compatibility path. The caller treats the pressure difference as
    // dynamic pressure and supplies density at the same acquisition time.
    [[nodiscard]] static PitotSolution
    from_density(const Pressure& differential, double density_kg_m3,
                 const ProbeCalibration& calibration = {}) noexcept;
};
} // namespace opentriplex
