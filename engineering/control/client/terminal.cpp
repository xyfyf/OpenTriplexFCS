// SPDX-License-Identifier: GPL-3.0-or-later
#include <TerminalRecovery.hpp>
#include <RecoveryGuard.hpp>
#include <cstdio>

int main()
{
    using namespace opentriplex;
    LandingPlan plan{{.mass_kg=1850.}, 2650., 0., 45., 8., six_tilt};
    Actuators last{};
    last.tilt_radians.fill(F11_HALF_PI);
    last.thrust_newtons.fill(670.);
    TerminalRecovery terminal;
    ThermalNetwork network;
    ThermalState start{.battery_c=30., .remaining_kwh=60.};
    start.motor_c.fill(45.);
    start.inverter_c.fill(40.);
    const auto& profile = plan.profile;
    const auto distance = stopping_distance(profile.stop, 60.+profile.stop.speed_margin_mps);
    if (!distance || !terminal.start(plan,last,0,0) || !network.start(profile.thermal,start,0))
        return 1;
    std::printf("Entry screen %.1f m, initial pack limit %.0f kW\n",
                distance->total_m, network.current().available_kw);
    return distance->total_m <= plan.north_m ? 0 : 1;
}
