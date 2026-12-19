// SPDX-License-Identifier: GPL-3.0-or-later
#include "SensorAcquisition.hpp"
#include <limits>

namespace opentriplex
{

SResult SensorAcquisition::initialize(const SensorBus& bus,
                                      const SensorConfiguration& config) noexcept
{
    if (initialized_ || !bus.spi || !bus.i2c || !bus.sleep_us || !cal_valid(&config.calibration) ||
        (config.barometer_address != 0x76 && config.barometer_address != 0x77) ||
        (config.magnetometer_address != 0x1c && config.magnetometer_address != 0x1e))
        return S_CONFIG;

    // A physical bus write cannot be undone. If device initialization
    // fails the suite remains unavailable until a complete new attempt.
    reset();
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
    const auto result = ubx_push(&receiver_, byte, received_us);
    if (result == S_WAIT)
        return result;
    gnss_status_ = result;
    // A newer complete message replaces the pending one. Report loss.
    if (new_fix_ && missed_gnss_ != std::numeric_limits<unsigned>::max())
        ++missed_gnss_;
    new_fix_ = result == S_OK;
    return result;
}

bool SensorAcquisition::poll(std::uint32_t now, double density, Measurements& output,
                             AcquisitionStatus& status) noexcept
{
    if (!ready() || (started_ && (now == last_us_ || now - last_us_ >= 0x80000000u)))
        return false;
    Measurements fresh{};
    AcquisitionStatus check{};
    check.imu = S_OK;
    // Verify persistent configuration at startup and once per 100 ms.
    if (check_due_ || now - last_check_us_ >= 100000u) {
        check.imu = icm_config_check(&bus_);
        check_due_ = check.imu != S_OK;
        if (!check_due_)
            last_check_us_ = now;
    }
    ImuData raw{}, calibrated{};
    if (check.imu == S_OK)
        check.imu = icm_read(&bus_, now, &raw);
    if (check.imu == S_OK)
        check.imu = cal_apply(&config_.calibration, &raw, &calibrated);
    if (check.imu == S_OK)
        fresh.imu = calibrated;

    Magnetic field{};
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
    if (!barometer_.busy)
        check.conversion_start = bmp_trigger(&barometer_, &bus_, now);

    Pressure differential{};
    check.pitot = dp_read(&bus_, now, &differential);
    if (check.pitot == S_OK) {
        if (density >= .7 && density <= 1.5)
            fresh.pitot = PitotReading{differential, density};
        else
            check.pitot = S_BAD;
    }

    check.gnss = gnss_status_;
    check.missed_gnss = missed_gnss_;
    if (new_fix_) {
        if (ubx_valid(&receiver_, now))
            fresh.gnss = receiver_.last;
        else
            check.gnss = S_STALE;
    }
    new_fix_ = false;
    gnss_status_ = S_WAIT;
    missed_gnss_ = 0;
    last_us_ = now;
    started_ = true;
    output = fresh;
    status = check;
    // An unexpected reset or invalid configuration requires an explicit
    // device restart. A transport failure is retried at the next poll.
    if (check.imu == S_CONFIG)
        initialized_ = false;
    return true;
}

void SensorAcquisition::reset() noexcept
{
    *this = SensorAcquisition{};
}
} // namespace opentriplex
