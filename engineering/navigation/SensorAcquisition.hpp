// SPDX-License-Identifier: GPL-3.0-or-later
// One acquisition context for one physical or virtual sensor suite.
// No background threads. The caller serializes all events for this lane.
#pragma once
#include "AirDataComputer.hpp"
#include "EnvironmentSensors.hpp"
#include "InertialSampler.hpp"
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
    // In the 1 kHz mode imu is sample five. The four earlier samples
    // belong to that same block and keep their original timestamps.
    std::optional<ImuSubsamples> earlier_imu{};

    void set_block(const InertialBlock& block) noexcept
    {
        earlier_imu = block.earlier;
        imu = block.last;
    }
};

struct SensorConfiguration {
    ImuCal calibration{};
    std::uint8_t barometer_address{0x76};
    std::uint8_t magnetometer_address{0x1e};
    ProbeCalibration probe{};
    std::uint8_t sht3x_address{}; // 0 disables the optional device
    bool lidar_lite_v3{};
    std::optional<VibrationSettings> high_rate{};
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
    VibrationReport vibration{};
};

class SensorAcquisition final
{
  public:
    // The backend and its context outlive this object. Only initialization
    // uses sleep_us. No wait loops or dynamic memory on the polling path.
    [[nodiscard]] SResult initialize(const SensorBus& bus,
                                     const SensorConfiguration& config) noexcept;
    [[nodiscard]] SResult receive_gnss(std::uint8_t byte, std::uint32_t received_us) noexcept;
    // Optional 1 kHz path. Call capture_imu at +1, +2, +3, +4 ms, then
    // one regular poll at +5 ms. S_OK means this intermediate sample
    // was captured. Poll reads the fifth sample and all other devices.
    [[nodiscard]] SResult capture_imu(Microseconds now_us) noexcept;
    [[nodiscard]] SResult observe_rpm(unsigned station, ShaftSpeed speed,
                                      Microseconds received_us) noexcept;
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
    [[nodiscard]] SResult read_inertial(Microseconds now, ImuData& data) const noexcept;
    [[nodiscard]] SResult collect_inertial(Microseconds now, Measurements *fresh) noexcept;
    SensorBus bus_{};
    SensorConfiguration config_{};
    InertialSampler sampler_{};
    Microseconds imu_clock_{};
    bool imu_timed_{};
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
