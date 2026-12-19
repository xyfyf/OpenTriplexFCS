// SPDX-License-Identifier: GPL-3.0-or-later
#include "SensorAcquisition.hpp"
#include "FlightController.hpp"
#include <array>
#include <limits>

namespace opentriplex
{
namespace
{
constexpr std::uint32_t half_range = 0x80000000u;

SResult check_magnetometer(const SensorBus& bus, std::uint8_t address) noexcept
{
    // LIS3MDL CTRL_REG1..5 in one auto-incrementing read. The fixed
    // sensitivity in lis_read assumes the 4 G range selected by lis_init.
    constexpr std::uint8_t first_register = 0x80u | 0x20u;
    constexpr std::array<std::uint8_t, 5> expected{0x7c, 0, 0, 0x0c, 0x40};
    std::array<std::uint8_t, expected.size()> registers{};
    if (!bus.i2c(bus.ctx, address, &first_register, 1, registers.data(), registers.size()))
        return S_IO;
    return registers == expected ? S_OK : S_CONFIG;
}
} // namespace

SResult SensorAcquisition::initialize(const SensorBus& bus,
                                      const SensorConfiguration& config) noexcept
{
    if (initialized_ || !bus.spi || !bus.i2c || !bus.sleep_us || !cal_valid(&config.calibration) ||
        !config.probe.valid() || (config.high_rate && !config.high_rate->valid()) ||
        (config.sht3x_address != 0 && config.sht3x_address != 0x44 &&
         config.sht3x_address != 0x45) ||
        (config.barometer_address != 0x76 && config.barometer_address != 0x77) ||
        (config.magnetometer_address != 0x1c && config.magnetometer_address != 0x1e))
        return S_CONFIG;

    // A physical bus write cannot be undone. If device initialization
    // fails the suite remains unavailable until a complete new attempt.
    reset();
    if (config.high_rate && !sampler_.start(*config.high_rate))
        return S_CONFIG;
    SResult status = icm_init(&bus);
    if (status != S_OK)
        return status;
    status = lis_init(&bus, config.magnetometer_address);
    if (status != S_OK)
        return status;
    status = bmp_init(&barometer_, &bus, config.barometer_address);
    if (status != S_OK)
        return status;
    bus_ = bus;
    config_ = config;
    initialized_ = true;
    return S_OK;
}

SResult SensorAcquisition::receive_gnss(std::uint8_t byte, std::uint32_t received_us) noexcept
{
    if (!ready())
        return S_CONFIG;
    const bool pending = gnss_status_ == S_OK;
    if (pending && received_us - receiver_.last.local_us >= half_range)
        return S_STALE;
    const auto result = ubx_push(&receiver_, byte, received_us);
    if (result == S_WAIT)
        return result;
    // A parser error or duplicate does not supersede a valid fix. A
    // checked loss-of-fix notification does withdraw it immediately.
    if (pending && result != S_OK && result != S_NOFIX)
        return result;
    gnss_status_ = result;
    if (pending && missed_gnss_ != std::numeric_limits<unsigned>::max())
        ++missed_gnss_;
    return result;
}

SResult SensorAcquisition::observe_rpm(unsigned station, ShaftSpeed speed,
                                       Microseconds received) noexcept
{
    if (!ready() || !config_.high_rate)
        return S_CONFIG;
    return sampler_.observe(station, speed, received);
}

SResult SensorAcquisition::read_inertial(Microseconds now, ImuData& data) const noexcept
{
    ImuData raw{};
    const auto result = icm_read(&bus_, now, &raw);
    return result == S_OK ? cal_apply(&config_.calibration, &raw, &data) : result;
}

SResult SensorAcquisition::capture_imu(Microseconds now) noexcept
{
    if (!ready() || !config_.high_rate)
        return S_CONFIG;
    return collect_inertial(now, nullptr);
}

SResult SensorAcquisition::collect_inertial(Microseconds now, Measurements *fresh) noexcept
{
    if (imu_timed_ && (now == imu_clock_ || now - imu_clock_ >= half_range))
        return S_STALE;
    imu_clock_ = now;
    imu_timed_ = true;

    ImuData reading{};
    const auto result = read_inertial(now, reading);
    if (result != S_OK) {
        if (result == S_CONFIG)
            initialized_ = false;
        sampler_.discard();
        return result;
    }
    if (!config_.high_rate) {
        if (!fresh)
            return S_CONFIG;
        fresh->imu = reading;
        return S_OK;
    }
    InertialBlock block{};
    const auto status = sampler_.push(reading, block);
    if (status != S_OK && status != S_WAIT)
        return status;
    if ((status == S_OK) != (fresh != nullptr)) {
        // No synthetic replacements for a missing register read, and
        // no alternative source may silently stand in for a lost frame.
        sampler_.discard();
        return S_OVERRUN;
    }
    if (fresh)
        fresh->set_block(block);
    return S_OK;
}

bool SensorAcquisition::poll(std::uint32_t now, double density, Measurements& output,
                             AcquisitionStatus& status) noexcept
{
    return acquire(now, {.density = density}, output, status);
}

bool SensorAcquisition::poll_with_temperature(std::uint32_t now,
                                              const OutsideAirTemperature& ambient,
                                              Measurements& output,
                                              AcquisitionStatus& status) noexcept
{
    return acquire(now, {.ambient = ambient}, output, status);
}

bool SensorAcquisition::poll_from_probes(std::uint32_t now, Measurements& output,
                                         AcquisitionStatus& status) noexcept
{
    return config_.sht3x_address != 0 && acquire(now, {}, output, status);
}

void SensorAcquisition::sample_environment(std::uint32_t now, Measurements& fresh,
                                           AcquisitionStatus& check) noexcept
{
    if (config_.lidar_lite_v3) {
        check.ranging = laser_.poll(bus_, now);
        check.lidar_status = laser_.last_status();
        fresh.range = check.ranging.sample;
    }
    if (config_.sht3x_address) {
        check.environment = environment_.poll(bus_, config_.sht3x_address, now);
        const auto& data = check.environment;
        if (data.sample)
            temperature_ = OutsideAirTemperature{data.sample->time_us, data.sample->celsius};
        else if (data.reading != S_WAIT || data.trigger == S_IO)
            temperature_.reset();
        if (temperature_ && now - temperature_->time_us > AirDataComputer::temperature_lifetime_us -
                                                              FlightController::max_air_age_us)
            temperature_.reset();
    }
}

bool SensorAcquisition::acquire(std::uint32_t now, AirSource source, Measurements& output,
                                AcquisitionStatus& status) noexcept
{
    if (!ready() || (started_ && (now == last_us_ || now - last_us_ >= half_range)) ||
        (imu_timed_ && (now == imu_clock_ || now - imu_clock_ >= half_range)))
        return false;
    Measurements fresh{};
    AcquisitionStatus check{};
    check.imu = S_OK;
    check.magnetic = S_OK;
    // Verify persistent configuration at startup and once per 100 ms.
    if (check_due_ || now - last_check_us_ >= 100000u) {
        check.imu = icm_config_check(&bus_);
        check.magnetic = check_magnetometer(bus_, config_.magnetometer_address);
        check_due_ = check.imu != S_OK || check.magnetic != S_OK;
        if (!check_due_)
            last_check_us_ = now;
    }
    if (check.imu == S_OK)
        check.imu = collect_inertial(now, &fresh);
    else if (config_.high_rate)
        sampler_.discard();
    check.vibration = sampler_.report();

    Magnetic field{};
    if (check.magnetic == S_OK)
        check.magnetic = lis_read(&bus_, config_.magnetometer_address, now, &field);
    if (check.magnetic == S_OK)
        fresh.magnetic = field;

    // Preserve the trigger time on delayed pressure conversions. The
    // navigation window will fuse them against the corresponding IMU.
    if (barometer_.busy) {
        Pressure reading{};
        check.barometer = bmp_read(&barometer_, &bus_, now, &reading);
        if (check.barometer == S_OK)
            fresh.barometer = reading;
    }
    if (!barometer_.busy && check.barometer != S_CONFIG)
        check.conversion_start = bmp_trigger(&barometer_, &bus_, now);

    if (fresh.barometer)
        static_pressure_ = fresh.barometer;
    if (check.barometer == S_CONFIG || check.conversion_start == S_CONFIG)
        static_pressure_.reset();

    sample_environment(now, fresh, check);
    if (!source.ambient && !source.density)
        source.ambient = temperature_;

    Pressure differential{};
    check.pitot = dp_read(&bus_, now, &differential);
    if (check.pitot == S_OK) {
        if (source.density)
            check.air = AirDataComputer::from_density(differential, *source.density, config_.probe);
        else if (!source.ambient)
            check.air.status = PitotStatus::WaitingForTemperature;
        else if (static_pressure_)
            check.air = AirDataComputer::from_static(differential, *static_pressure_,
                                                     *source.ambient, config_.probe);
        else
            check.air.status = PitotStatus::WaitingForStatic;
        if (check.air.accepted())
            fresh.pitot = check.air.reading;
        else
            check.pitot = check.air.status == PitotStatus::WaitingForStatic ||
                                  check.air.status == PitotStatus::WaitingForTemperature
                              ? S_WAIT
                              : S_BAD;
    }
    // Retire stale sources even if the probe bus itself is unavailable.
    if (static_pressure_ && now - static_pressure_->us > AirDataComputer::static_lifetime_us -
                                                             FlightController::max_air_age_us)
        static_pressure_.reset();

    check.gnss = gnss_status_;
    check.missed_gnss = missed_gnss_;
    if (gnss_status_ == S_OK) {
        // A queued UART completion can fall just after this poll's
        // acquisition timestamp. Defer it to the next eligible poll.
        if (now - receiver_.last.local_us > half_range)
            check.gnss = S_WAIT;
        else if (ubx_valid(&receiver_, now))
            fresh.gnss = receiver_.last;
        else
            check.gnss = S_STALE;
    }
    if (check.gnss != S_WAIT)
        gnss_status_ = S_WAIT;
    missed_gnss_ = 0;
    last_us_ = now;
    started_ = true;
    output = fresh;
    status = check;
    // An unexpected reset or invalid configuration requires an explicit
    // device restart. A transport failure is retried at the next poll.
    if (check.imu == S_CONFIG || check.barometer == S_CONFIG || check.magnetic == S_CONFIG)
        initialized_ = false;
    return true;
}

void SensorAcquisition::reset() noexcept
{
    *this = SensorAcquisition{};
}
} // namespace opentriplex
