// SPDX-License-Identifier: GPL-3.0-or-later
// Limit one station before allocation. The permit is a separate input.
#include "ExampleExecutive.hpp"
#include <cstdio>
#include <numeric>

using namespace opentriplex;

int main()
{
    static FlightExecutive executive;
    auto config = example::configuration();
    config.require_power_preview = true;
    if (!executive.align(example::initial_alignment()) ||
        executive.start(config, example::aircraft, example::local_route(), example::hover()) !=
            Activation::Ready)
        return 1;

    const auto data = example::observation();
    PowerPreview early{.ticket = {config.epoch, data.number},
                       .sampled_us = data.release_us,
                       .supply = {.available_kw = {500., 500., 500., 500.},
                                  .powered_mask = 15u,
                                  .axial_speed_upper_mps = 5.,
                                  .stations = ThrustLimits::uniform(7000.)}};
    early.supply.stations->upper_n[0] = 3850.;
    const auto ready = executive.prepare(data, early);
    if (!ready.ready() || !ready.plan.feasible())
        return 2;

    // Independent, fixed example reading at the publication window.
    const auto opened = config.first_release_us + FlightExecutive::opens_us;
    auto grant = example::permit(ready.ticket, opened);
    grant.supply.stations = ThrustLimits::uniform(7000.);
    grant.supply.stations->upper_n[0] = 3850.;
    Publication accepted{};
    const auto release = executive.publish(grant, opened + 100, accepted);
    if (!release.published())
        return 3;

    const auto& command = accepted.flight.command.thrust_newtons;
    for (unsigned i = 0; i < F11_STATIONS; ++i)
        std::printf("station=%u upper_N=%.2f command_N=%.2f\n", i, ready.plan.limits.upper_n[i],
                    command[i]);
    const double total = std::accumulate(command.begin(), command.end(), 0.);
    std::printf("total_N=%.2f residual_N=%.3f zone0_kW=%.2f corner_kW=%.2f\n", total,
                accepted.flight.residual_thrust_n, release.power.required_kw[0],
                release.envelope.required_kw[0]);
    return accepted.flight.binding_stations == 1 && release.envelope.allowed() ? 0 : 4;
}
