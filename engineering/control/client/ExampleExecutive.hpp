// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed example inputs. Replace the permission, supply and clock sources
// together when integrating with an external host application.
#pragma once
#include "ExampleInputs.hpp"
#include <FlightExecutive.hpp>

namespace example
{
inline ExecutiveConfig configuration()
{
    ExecutiveConfig config{.epoch = 1, .first_frame = 0, .first_release_us = tick_us};
    config.power.zones.fill({.continuous_kw = 400.,
                             .peak_kw = 600.,
                             .capacity_kj = 20.,
                             .initial_credit_kj = 10.,
                             .recharge_fraction = .50});
    config.cruise = CruiseConditions{.density_kg_m3 = 1.225};
    return config;
}

inline ReleasePermit permit(ReleaseTicket ticket, Microseconds opened)
{
    return {.ticket = ticket,
            .issued_us = opened,
            .authorized = true,
            .permitted_lanes = 7,
            .supply = {.available_kw = {600., 600., 600., 600.},
                       .powered_mask = 15,
                       .axial_speed_upper_mps = 5.}};
}
} // namespace example
