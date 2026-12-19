// SPDX-License-Identifier: GPL-3.0-or-later
// One fixed register response for each optional device. All transactions
// are checked, including the STOP boundary required by LIDAR-Lite v3.
#pragma once
#include "EnvironmentSensors.hpp"
#include <algorithm>
#include <array>
#include <cassert>

namespace fixtures
{
struct EnvironmentRegisters {
    std::array<std::uint8_t, 6> words{0x57, 0xc5, 0x7a, 0x80, 0x00, 0xa2};
    std::uint8_t status{0x20}, pointer{};
    unsigned centimetres{1200}, transactions{}, starts{}, distances{}, fail_at{};

    bool transfer(std::uint8_t address, const std::uint8_t *write, std::size_t writes,
                  std::uint8_t *read, std::size_t reads)
    {
        assert((writes > 0) != (reads > 0));
        if (++transactions == fail_at)
            return false;
        if (address == 0x44 || address == 0x45) {
            if (writes) {
                assert(writes == 2 && write[0] == 0x24 && write[1] == 0);
                ++starts;
            } else {
                assert(reads == words.size());
                std::copy(words.begin(), words.end(), read);
            }
            return true;
        }
        assert(address == 0x62);
        if (writes == 2) {
            assert(write[0] == 0 && write[1] == 4);
            ++starts;
        } else if (writes == 1) {
            assert(write[0] == 0x01 || write[0] == 0x8f);
            pointer = write[0];
        } else {
            if (pointer == 0x01) {
                assert(reads == 1);
                read[0] = status;
            } else {
                assert(pointer == 0x8f && reads == 2);
                read[0] = static_cast<std::uint8_t>(centimetres >> 8u);
                read[1] = static_cast<std::uint8_t>(centimetres);
                ++distances;
            }
            pointer = 0;
        }
        return true;
    }

    SensorBus bus()
    {
        return {.ctx = this,
                .i2c = [](void *context, std::uint8_t address, const std::uint8_t *tx,
                          std::size_t writes, std::uint8_t *rx, std::size_t reads) {
                    return static_cast<EnvironmentRegisters *>(context)->transfer(
                        address, tx, writes, rx, reads);
                }};
    }
};
} // namespace fixtures
