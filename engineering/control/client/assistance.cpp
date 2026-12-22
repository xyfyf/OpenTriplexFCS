// SPDX-License-Identifier: GPL-3.0-or-later
#include <HighVoltage.hpp>
#include <LaneWindow.hpp>
#include <TerminalRecovery.hpp>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    HighVoltage bus;
    if (!bus.start({},.90,0))
        return 1;
    const auto supply = bus.isolate(0,1u);
    if (!supply.valid)
        return 1;
    unsigned candidates{};
    for (unsigned i = 0; i < 6; ++i)
        for (unsigned j = i+1; j < 6; ++j) {
            const auto t = assisted_trim(2400.,(1u<<i)|(1u<<j),assist_hold_n);
            if (!t.balanced || t.peak_n > 7000. || t.power_kw > supply.limit_kw)
                continue;
            ++candidates;
            std::printf("Motors %u/%u off, static peak %.1f N, %.1f kW\n",
                        i,j,t.peak_n,t.power_kw);
        }
    return candidates == 6u ? 0 : 1;
}
