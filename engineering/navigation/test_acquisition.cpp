// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed device-register fixtures exercise the actual sensor drivers.
#include "device_model.h"
#include "test_fixtures.hpp"

using namespace fixtures;

namespace
{
struct RegisterFixture {
    Devices devices{};
    SensorBus bus{};
    SensorConfiguration config{};
    SensorAcquisition acquisition{};
    Measurements data{};
    AcquisitionStatus status{};

    RegisterFixture()
    {
        devices_init(&devices, &bus);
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

    SResult gnss(unsigned tow, Microseconds timestamp, bool corrupt = false)
    {
        std::array<uint8_t, 100> packet{0xb5, 0x62, 1, 7, 92, 0};
        auto store = [&](unsigned offset, uint32_t value) {
            for (unsigned i = 0; i < 4; ++i)
                packet[offset + 6 + i] = static_cast<uint8_t>(value >> (8u * i));
        };
        store(0, tow);
        packet[26] = 3;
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
            assert(suite.acquisition.poll(now, 1.225, lane.sensors, suite.status));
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
} // namespace

int main()
{
    acquisition_contract();
    from_registers_to_commands();
}
