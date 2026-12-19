// SPDX-License-Identifier: GPL-3.0-or-later
// One acquisition context for one physical or virtual sensor suite.
// No background threads. The caller serializes all events for this lane.
#pragma once
#include "AirDataComputer.hpp"
#include "EnvironmentSensors.hpp"
#include <cstdint>
#include <optional>

namespace opentriplex
{

// Only newly acquired measurements belong in a batch. Empty optional
// fields do not fabricate a sample or reset a sensor's age.
struct Measurements {
    std::optional<ImuData> imu{};
    std::optional<Pressure> barometer{};
    std::optional<Magnetic> magnetic{};
    std::optional<NavPvt> gnss{};
    std::optional<SlantRange> range{};
    std::optional<PitotReading> pitot{};
};

struct SensorConfiguration {
    ImuCal calibration{};
    std::uint8_t barometer_address{0x76};
    std::uint8_t magnetometer_address{0x1e};
    ProbeCalibration probe{};
    std::uint8_t sht3x_address{}; // 0 disables the optional device
    bool lidar_lite_v3{};
};

struct AcquisitionStatus {
    // GNSS describes the delivered fix, or the last receiver error if
    // none is pending. receive_gnss reports parser errors immediately.
    SResult imu{S_WAIT}, barometer{S_WAIT}, magnetic{S_WAIT}, gnss{S_WAIT}, pitot{S_WAIT};
    SResult conversion_start{S_WAIT};
    unsigned missed_gnss{};
    PitotSolution air{};
    Conversion<AmbientReading> environment{};
    Conversion<SlantRange> ranging{};
    std::uint8_t lidar_status{};
};

class SensorAcquisition final
{
  public:
    // The backend and its context outlive this object. Only initialization
    // uses sleep_us. No wait loops or dynamic memory on the polling path.
    [[nodiscard]] SResult initialize(const SensorBus& bus,
                                     const SensorConfiguration& config) noexcept;
    [[nodiscard]] SResult receive_gnss(std::uint8_t byte, std::uint32_t received_us) noexcept;
    [[nodiscard]] bool poll(std::uint32_t now_us, double density_kg_m3, Measurements& output,
                            AcquisitionStatus& status) noexcept;
    // Use the latest static pressure at its original conversion epoch.
    // Absence or expiry of OAT or pressure never selects a default density.
    [[nodiscard]] bool poll_with_temperature(std::uint32_t now_us,
                                             const OutsideAirTemperature& ambient,
                                             Measurements& output,
                                             AcquisitionStatus& status) noexcept;
    [[nodiscard]] bool poll_from_probes(std::uint32_t now_us, Measurements& output,
                                        AcquisitionStatus& status) noexcept;
    [[nodiscard]] bool ready() const noexcept { return initialized_; }
    void reset() noexcept;

  private:
    struct AirSource {
        std::optional<double> density{};
        std::optional<OutsideAirTemperature> ambient{};
    };
    [[nodiscard]] bool acquire(std::uint32_t now_us, AirSource source, Measurements& output,
                               AcquisitionStatus& status) noexcept;
    void sample_environment(std::uint32_t now_us, Measurements& fresh,
                            AcquisitionStatus& check) noexcept;
    SensorBus bus_{};
    SensorConfiguration config_{};
    Bmp barometer_{};
    std::optional<Pressure> static_pressure_{};
    std::optional<OutsideAirTemperature> temperature_{};
    Sht3x environment_{};
    LidarLiteV3 laser_{};
    Ubx receiver_{};
    SResult gnss_status_{S_WAIT};
    unsigned missed_gnss_{};
    std::uint32_t last_us_{}, last_check_us_{};
    bool initialized_{}, started_{}, check_due_{true};
};

} // namespace opentriplex
