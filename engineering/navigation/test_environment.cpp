// SPDX-License-Identifier: GPL-3.0-or-later
#include "test_environment_bus.hpp"
#include <cmath>
#include <limits>

using namespace opentriplex;
using fixtures::EnvironmentRegisters;

namespace
{
void thermometer()
{
    EnvironmentRegisters device;
    const auto bus = device.bus();
    Sht3x sensor;
    constexpr auto first = std::numeric_limits<std::uint32_t>::max() - 8000u;
    assert(sensor.poll(bus, 0x46, first).reading == S_CONFIG);
    assert(sensor.poll(bus, 0x44, first).trigger == S_OK);
    assert(sensor.poll(bus, 0x44, first).reading == S_STALE);
    assert(sensor.poll(bus, 0x45, first + 100u).reading == S_CONFIG);
    assert(!sensor.poll(bus, 0x44, first + 15999u).sample && device.transactions == 1);
    auto now = first + 16000u;
    auto result = sensor.poll(bus, 0x44, now);
    assert(result.reading == S_OK && result.sample && result.sample->time_us == first);
    assert(std::abs(result.sample->celsius - 15.) < .001);
    assert(std::abs(result.sample->relative_humidity_percent - 50.) < .001);
    assert(sensor.poll(bus, 0x44, now - 1u).reading == S_STALE);
    assert(device.transactions == 2);
    now = first + Sht3x::period_us;
    for (unsigned offset : {2u, 5u}) {
        assert(sensor.poll(bus, 0x44, now).trigger == S_OK);
        device.words[offset] ^= 1u;
        result = sensor.poll(bus, 0x44, now + 20000u);
        assert(result.reading == S_CHECKSUM && !result.sample);
        device.words[offset] ^= 1u;
        now += Sht3x::period_us;
    }
    sensor.reset();
    assert(sensor.poll(bus, 0x45, now).trigger == S_OK);
    result = sensor.poll(bus, 0x45, now + Sht3x::period_us + 1u);
    assert(!result.sample && result.reading == S_TIMEOUT && result.trigger == S_OK);
    // Manufacturer CRC example 0xBEEF -> 0x92 in the humidity word.
    device.words = {0x66, 0x66, 0x93, 0xbe, 0xef, 0x92};
    result = sensor.poll(bus, 0x45, now + Sht3x::period_us + 20000u);
    assert(result.reading == S_OK && result.sample && result.sample->celsius == 25.);
}

void laser()
{
    EnvironmentRegisters device;
    const auto bus = device.bus();
    LidarLiteV3 sensor;
    auto read = sensor.poll(bus, 0);
    assert(read.trigger == S_OK && !read.sample && device.distances == 0);
    device.status = 0x21;
    read = sensor.poll(bus, 5000);
    assert(!read.sample && read.trigger == S_WAIT && device.starts == 1u);
    device.status = 0x22;
    read = sensor.poll(bus, 10000);
    assert(read.sample && read.sample->time_us == 0 && read.sample->metres == 12.);
    assert(read.trigger == S_OK && device.starts == 2u);
    assert(sensor.poll(bus, 10000).reading == S_STALE);

    std::uint32_t now = 10000;
    for (unsigned status : {0x00u, 0x60u, 0x28u, 0x30u, 0x24u}) {
        device.status = static_cast<std::uint8_t>(status);
        read = sensor.poll(bus, now += 5000);
        assert(!read.sample && device.distances == 1u && sensor.last_status() == status);
        assert(read.reading == (status == 0x24u ? S_CLIP : S_BAD));
    }
    device.status = 0x20;
    for (unsigned range : {1u, 14u, 15u, 4000u, 4001u}) {
        device.centimetres = range;
        read = sensor.poll(bus, now += 5000);
        assert(read.sample.has_value() == (range >= 15u && range <= 4000u));
    }
    device.status = 0x21;
    read = sensor.poll(bus, now += LidarLiteV3::maximum_delay_us);
    assert(!read.sample && read.reading == S_TIMEOUT);
    device.status = 0x20;
    read = sensor.poll(bus, now += 5000);
    assert(!read.sample && read.trigger == S_OK);
}

void failures()
{
    for (unsigned j = 1; j <= 5; ++j) {
        EnvironmentRegisters device;
        LidarLiteV3 sensor;
        const auto bus = device.bus();
        assert(sensor.poll(bus, 0u).trigger == S_OK);
        device.fail_at = device.transactions + j;
        const auto read = sensor.poll(bus, 5000u);
        if (j == 5u) {
            assert(read.reading == S_OK && read.sample && read.trigger == S_IO);
            assert(!sensor.poll(bus, 10000u).sample);
        } else
            assert(read.reading == S_IO && !read.sample);
    }
    LidarLiteV3 range;
    Sht3x probe;
    assert(range.poll({}, 0u).reading == S_CONFIG);
    assert(probe.poll({}, 0x44, 0u).reading == S_CONFIG);
}
} // namespace

int main()
{
    thermometer();
    laser();
    failures();
}
