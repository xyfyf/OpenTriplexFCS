// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed device-register fixtures exercise the actual sensor drivers.
#include "device_model.h"
#include "test_environment_bus.hpp"
#include "test_fixtures.hpp"

using namespace fixtures;

namespace
{
// The normal fixture exposes only the measuring bit. During NVM reload
// the BMP280 also asserts im_update, invalidating cached trim data.
struct ResettableDevices : Devices {
    decltype(SensorBus::i2c) transfer{};
    EnvironmentRegisters extras{};
    bool reloading{};

    static bool i2c(void *ctx, uint8_t address, const uint8_t *tx, size_t writes, uint8_t *rx,
                    size_t reads)
    {
        auto& d = *static_cast<ResettableDevices *>(static_cast<Devices *>(ctx));
        if (address == 0x62 || address == 0x44 || address == 0x45)
            return d.extras.transfer(address, tx, writes, rx, reads);
        if (!d.transfer(ctx, address, tx, writes, rx, reads))
            return false;
        if (d.reloading && address == 0x76 && writes == 1 && tx[0] == 0xf3 && reads == 1)
            rx[0] |= 1u;
        return true;
    }
};

struct RegisterFixture {
    ResettableDevices devices{};
    SensorBus bus{};
    SensorConfiguration config{};
    SensorAcquisition acquisition{};
    Measurements data{};
    AcquisitionStatus status{};

    RegisterFixture()
    {
        devices_init(&devices, &bus);
        devices.transfer = bus.i2c;
        bus.i2c = ResettableDevices::i2c;
        cal_identity(&config.calibration);
        // Datasheet example pressure conversion. Differential pressure = 0.
        devices.dp[0] = 0x20;
        devices.dp[2] = 0x80;
        auto load = [&](unsigned offset, unsigned value) {
            devices.pending[offset] = static_cast<uint8_t>(value >> 12);
            devices.pending[offset + 1] = static_cast<uint8_t>(value >> 4);
            devices.pending[offset + 2] = static_cast<uint8_t>(value << 4);
        };
        load(0, 415148);
        load(3, 519888);
    }

    void latch()
    {
        devices.imu[0x2d] = 8;
        devices.imu[0x23] = 0xe0;
        devices.mag[0x27] = 8;
        // 22 and 41 microtesla, little-endian LIS3MDL counts.
        devices.mag[0x28] = 0xe1;
        devices.mag[0x29] = 0x05;
        devices.mag[0x2c] = 0xf5;
        devices.mag[0x2d] = 0x0a;
    }

    SResult gnss(unsigned tow, Microseconds timestamp, bool corrupt = false, bool fixed = true)
    {
        std::array<uint8_t, 100> packet{0xb5, 0x62, 1, 7, 92, 0};
        auto store = [&](unsigned offset, uint32_t value) {
            for (unsigned i = 0; i < 4; ++i)
                packet[offset + 6 + i] = static_cast<uint8_t>(value >> (8u * i));
        };
        store(0, tow);
        packet[26] = fixed ? 3 : 0;
        packet[27] = 1;
        packet[29] = 10;
        store(36, 12000);
        store(40, 400);
        store(44, 700);
        for (unsigned i = 2; i < 98; ++i) {
            packet[98] = static_cast<uint8_t>(packet[98] + packet[i]);
            packet[99] = static_cast<uint8_t>(packet[99] + packet[98]);
        }
        if (corrupt)
            packet[99] ^= 1u;
        SResult result = S_WAIT;
        for (auto byte : packet)
            result = acquisition.receive_gnss(byte, timestamp);
        return result;
    }
};

void high_rate_registers()
{
    RegisterFixture f;
    auto& driver = f.acquisition;
    f.config.high_rate = VibrationSettings{};
    f.config.high_rate->quality = 0.;
    assert(driver.initialize(f.bus, f.config) == S_CONFIG && !f.devices.spi_count);
    f.config.high_rate->quality = 5.;
    assert(driver.initialize(f.bus, f.config) == S_OK);
    assert(driver.observe_rpm(0, {.sampled_us = 0, .rpm = 1800.}, 0) == S_OK);
    for (Microseconds time = 1000; time < step; time += 1000) {
        f.latch();
        assert(driver.capture_imu(time) == S_OK);
        const auto transactions = f.devices.spi_count;
        assert(driver.capture_imu(time) == S_STALE && f.devices.spi_count == transactions);
        assert(!driver.poll(time, 1.225, f.data, f.status) && f.devices.spi_count == transactions);
    }
    f.latch();
    assert(driver.poll(step, 1.225, f.data, f.status));
    assert(f.status.imu == S_OK && f.data.imu && f.data.earlier_imu);
    assert(f.data.imu->us == step && f.data.earlier_imu->front().us == 1000);
    assert(f.data.earlier_imu->back().us == 4000 && f.status.vibration.collected == 5);
    assert(f.status.vibration.current_stations == 1 && f.status.vibration.center_hz[0] == 30.);
    // Missing a sub-sample does not downgrade the next output to one sample.
    f.latch();
    assert(driver.capture_imu(7000) == S_OVERRUN);
    f.latch();
    assert(driver.poll(2 * step, 1.225, f.data, f.status));
    assert(f.status.imu == S_OVERRUN && !f.data.imu && !f.data.earlier_imu);
    f.latch();
    f.devices.imu[0x2d] = 0x10;
    assert(driver.capture_imu(11000) == S_CONFIG && !driver.ready());
}

void acquisition_contract()
{
    RegisterFixture f;
    auto& driver = f.acquisition;
    assert(driver.receive_gnss(0, 0) == S_CONFIG);
    assert(!driver.poll(0, 1.225, f.data, f.status));
    assert(driver.initialize({}, f.config) == S_CONFIG);
    f.devices.imu[0x75] = 0;
    assert(driver.initialize(f.bus, f.config) == S_ID && !driver.ready());
    f.devices.imu[0x75] = 0x47;
    assert(driver.initialize(f.bus, f.config) == S_OK && driver.ready());
    assert(driver.capture_imu(1000) == S_CONFIG);
    assert(driver.initialize(f.bus, f.config) == S_CONFIG);
    const auto initialization_delay = f.devices.delay;
    f.latch();
    assert(f.gnss(5, step) == S_OK);
    assert(driver.poll(step, 1.225, f.data, f.status));
    assert(f.data.imu && f.data.gnss && f.data.magnetic && f.data.pitot && !f.data.barometer);
    assert(f.status.conversion_start == S_OK && f.status.barometer == S_WAIT);
    assert(f.data.pitot->differential.pa == 0.f);
    const auto reads = f.devices.spi_count;
    assert(!driver.poll(step, 1.225, f.data, f.status) && f.devices.spi_count == reads);
    assert(!driver.poll(step - 1, 1.225, f.data, f.status));
    assert(f.gnss(10, 2 * step, true) == S_CHECKSUM);
    assert(driver.poll(2 * step, 1.225, f.data, f.status));
    assert(!f.data.gnss && f.status.gnss == S_CHECKSUM && !f.data.imu);
    assert(f.gnss(15, 3 * step) == S_OK);
    assert(f.gnss(20, 4 * step) == S_OK);
    f.latch();
    assert(driver.poll(4 * step, NAN, f.data, f.status));
    assert(f.data.barometer && f.data.barometer->us == step);
    assert(std::abs(f.data.barometer->pa - 100653.26f) < .1f);
    assert(f.status.missed_gnss == 1 && f.data.gnss->tow_ms == 20);
    assert(!f.data.pitot && f.status.pitot == S_BAD);
    assert(f.devices.delay == initialization_delay);
    f.devices.fail_spi = true;
    assert(driver.poll(110000, 1.225, f.data, f.status));
    assert(f.status.imu == S_IO && !f.data.imu && driver.ready());
    f.devices.fail_spi = false;
    f.devices.wrong_cfg = true;
    assert(driver.poll(115000, 1.225, f.data, f.status));
    assert(f.status.imu == S_CONFIG && !driver.ready() && !f.data.imu);
}

void from_registers_to_commands()
{
    std::array<RegisterFixture, 3> instruments{};
    static FlightComputer computer;
    Alignments initial{};
    for (auto& lane : initial) {
        lane = alignment();
        lane.reference.p0 = static_cast<float>(100653.26 / (1. - 12. / 8434.5));
    }
    assert(computer.align(initial));
    for (auto& suite : instruments)
        assert(suite.acquisition.initialize(suite.bus, suite.config) == S_OK);

    // Start a barometer conversion in each suite. No control activation
    // until its first completed sample can join the IMU time window.
    for (unsigned tick = 1; tick <= 4; ++tick) {
        const unsigned now = tick * step;
        MeasurementFrame frame{.number = 0, .release_us = now};
        for (unsigned i = 0; i < lane_count; ++i) {
            auto& suite = instruments[i];
            suite.latch();
            if (tick == 1)
                assert(suite.gnss(5, now) == S_OK);
            auto& lane = frame.lanes[i];
            assert(suite.acquisition.poll_with_temperature(now, {step, 15.}, lane.sensors,
                                                           suite.status));
            if (tick < 4) {
                assert(suite.status.air.status == PitotStatus::WaitingForStatic);
                assert(!lane.sensors.pitot);
            } else {
                assert(suite.status.air.status == PitotStatus::Corrected);
                assert(lane.sensors.pitot && lane.sensors.pitot->differential.us == now);
                assert(std::abs(lane.sensors.pitot->density_kg_m3 - 1.217) < .002);
            }
            lane.feedback = {.qualified = true, .time_us = now, .measured = hover()};
            lane.feedback.external_wind_mps = NorthEastDown{};
        }
        if (tick < 4) {
            LaneReports reports{};
            assert(computer.prime(now, frame.lanes, reports));
            for (const auto& report : reports)
                assert(report.health == NavigationHealth::WaitingForAids);
        } else {
            assert(computer.start(aircraft, plan(), hover(), 0, now) == StartStatus::Ready);
            FlightOutput out{};
            auto report = computer.update(frame, out);
            assert(report.accepted() && report.ready_mask == 7u && out.voting_mask == 7u);
            for (const auto& lane : report.navigation)
                assert(lane.corrected_steps == 3);
            assert(out.mode == OT_ACCELERATE);
            for (auto thrust : out.command.thrust_newtons)
                assert(thrust > 0. && thrust < 7000.);
        }
    }
}

void optional_probes()
{
    RegisterFixture f;
    f.config.sht3x_address = 0x46;
    assert(f.acquisition.initialize(f.bus, f.config) == S_CONFIG);
    f.config.sht3x_address = 0x44;
    f.config.lidar_lite_v3 = true;
    assert(f.acquisition.initialize(f.bus, f.config) == S_OK);

    NavigationLane estimator;
    auto origin = alignment();
    origin.reference.p0 = static_cast<float>(100653.26 / (1. - 12. / 8434.5));
    assert(estimator.align(origin));
    LaneSample output{};
    for (unsigned k = 1; k <= 5; ++k) {
        const auto now = k * step;
        f.latch();
        if (k == 1u)
            assert(f.gnss(5, now) == S_OK);
        assert(f.acquisition.poll_from_probes(now, f.data, f.status));
        if (k == 1u) {
            assert(f.status.environment.trigger == S_OK && f.status.ranging.trigger == S_OK);
            assert(!f.data.range);
        } else {
            assert(f.data.range && f.data.range->time_us == now - step &&
                   f.data.range->metres == 12.);
        }
        LaneObservations sample{.sensors = f.data,
                                .feedback = {.qualified = true,
                                             .time_us = now,
                                             .measured = hover(),
                                             .external_wind_mps = NorthEastDown{}}};
        const auto report = estimator.update(k, now, sample, output);
        if (k < 5u) {
            assert(!f.data.pitot && f.status.air.status == PitotStatus::WaitingForTemperature);
            assert(report.health != NavigationHealth::Ready);
        } else {
            assert(f.status.environment.sample && f.status.environment.sample->time_us == step);
            assert(f.data.pitot && f.status.air.status == PitotStatus::Corrected);
            assert(report.health == NavigationHealth::Ready && output.navigation.clearance);
            assert(output.navigation.clearance->time_us == now - step);
            assert(std::abs(output.navigation.clearance->vertical_m - 12.) < .001);
            assert(std::abs(output.air.density_kg_m3 - 1.217) < .002);
        }
    }
    // A new bad CRC withdraws cached temperature without suppressing
    // unrelated data. The pressure path never supplies a default density.
    f.devices.extras.words[2] ^= 1u;
    f.latch();
    assert(f.acquisition.poll_from_probes(105000u, f.data, f.status));
    assert(f.status.environment.trigger == S_OK);
    f.latch();
    assert(f.acquisition.poll_from_probes(125000u, f.data, f.status));
    assert(f.status.environment.reading == S_CHECKSUM && f.data.imu && !f.data.pitot);
    assert(f.status.air.status == PitotStatus::WaitingForTemperature);
}

void barometer_reset()
{
    RegisterFixture f;
    assert(f.acquisition.initialize(f.bus, f.config) == S_OK);
    f.latch();
    assert(f.acquisition.poll(step, 1.225, f.data, f.status));
    assert(f.status.conversion_start == S_OK);
    f.devices.reloading = true;
    f.latch();
    assert(f.acquisition.poll(4 * step, 1.225, f.data, f.status));
    assert(f.status.barometer == S_CONFIG && !f.data.barometer);
    assert(f.status.conversion_start == S_WAIT && !f.acquisition.ready());
    assert(!f.acquisition.poll(5 * step, 1.225, f.data, f.status));
    f.devices.reloading = false;
    assert(f.acquisition.initialize(f.bus, f.config) == S_OK);
}

void magnetic_configuration()
{
    RegisterFixture f;
    assert(f.acquisition.initialize(f.bus, f.config) == S_OK);
    f.latch();
    assert(f.acquisition.poll(step, 1.225, f.data, f.status));
    assert(f.data.magnetic);
    f.devices.fail_i2c = true;
    assert(f.acquisition.poll(step + 100000u, 1.225, f.data, f.status));
    assert(f.status.magnetic == S_IO && !f.data.magnetic && f.acquisition.ready());
    f.devices.fail_i2c = false;
    f.devices.mag[0x21] = 0x20; // 8 G instead of the configured 4 G
    f.latch();
    assert(f.acquisition.poll(2 * step + 100000u, 1.225, f.data, f.status));
    assert(f.status.magnetic == S_CONFIG && !f.data.magnetic && !f.acquisition.ready());
}

void pending_gnss()
{
    RegisterFixture f;
    auto& driver = f.acquisition;
    assert(driver.initialize(f.bus, f.config) == S_OK);
    // UART byte events may be dispatched before the poll that takes
    // the immediately preceding IMU sample, including across rollover.
    assert(f.gnss(5, 100) == S_OK);
    assert(driver.poll(UINT32_MAX - 100, 1.225, f.data, f.status));
    assert(!f.data.gnss && f.status.gnss == S_WAIT);
    assert(driver.poll(step, 1.225, f.data, f.status));
    assert(f.data.gnss && f.data.gnss->local_us == 100);
    assert(f.status.gnss == S_OK && f.status.missed_gnss == 0);

    // A checksum error, duplicate or regressing arrival timestamp
    // cannot erase the newest pending good fix.
    assert(f.gnss(10, 6000) == S_OK);
    assert(f.gnss(15, 5900) == S_STALE);
    assert(f.gnss(10, 7000) == S_STALE);
    assert(f.gnss(15, 8000, true) == S_CHECKSUM);
    assert(driver.poll(2 * step, 1.225, f.data, f.status));
    assert(f.data.gnss && f.data.gnss->tow_ms == 10);
    assert(f.status.gnss == S_OK && f.status.missed_gnss == 0);
    assert(driver.poll(3 * step, 1.225, f.data, f.status));
    assert(!f.data.gnss && f.status.gnss == S_WAIT);

    // An explicit, check-summed loss of fix does withdraw a pending fix.
    assert(f.gnss(20, 16000) == S_OK);
    assert(f.gnss(25, 17000, false, false) == S_NOFIX);
    assert(driver.poll(4 * step, 1.225, f.data, f.status));
    assert(!f.data.gnss && f.status.gnss == S_NOFIX && f.status.missed_gnss == 1);
    assert(f.gnss(30, 21000) == S_OK);
    assert(driver.poll(521001, 1.225, f.data, f.status));
    assert(!f.data.gnss && f.status.gnss == S_STALE);
}
} // namespace

int main()
{
    high_rate_registers();
    acquisition_contract();
    barometer_reset();
    magnetic_configuration();
    pending_gnss();
    from_registers_to_commands();
    optional_probes();
}
