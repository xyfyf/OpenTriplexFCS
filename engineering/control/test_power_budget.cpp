// SPDX-License-Identifier: GPL-3.0-or-later
#include "PowerBudget.hpp"
#include <cassert>
#include <cmath>
#include <limits>

using namespace opentriplex;

namespace
{
constexpr Microseconds period = FlightController::period_us;

Actuators level(double thrust = 4000.)
{
    Actuators a{};
    a.thrust_newtons.fill(thrust);
    return a;
}

PowerConfiguration configuration()
{
    PowerConfiguration config{};
    config.zones.fill({.continuous_kw = 280.,
                       .peak_kw = 500.,
                       .capacity_kj = 2.,
                       .initial_credit_kj = 1.,
                       .recharge_fraction = .25});
    return config;
}

constexpr PowerAvailability nominal{
    .available_kw = {550., 550., 550., 550.}, .powered_mask = 15u, .axial_speed_upper_mps = 5.};

struct Request {
    SensorFrame data{};
    FlightOutput proposal{.command = level(), .voting_mask = 7};
    PowerAvailability supply{nominal};
    Microseconds now{}, deadline{};

    explicit Request(Microseconds release = 0)
    {
        data.release_us = release;
        for (auto& lane : data.lanes) {
            lane.qualified = true;
            lane.measured = level();
            lane.readback_time_us = lane.air.time_us = release;
        }
        now = release + 3300;
        deadline = release + period + 3500;
    }

    PowerReport send(PowerBudget& budget) const
    {
        return budget.admit(data, proposal, supply, now, deadline);
    }
};

void reject_bad_ratings()
{
    PowerBudget budget{};
    const Request request{};
    assert(request.send(budget).status == PowerStatus::Unconfigured);
    auto config = configuration();
    config.zones[2].peak_kw = 240.;
    assert(!budget.start(config, level(), 0));
    config = configuration();
    config.zones[3].recharge_fraction = NAN;
    assert(!budget.start(config, level(), 0));
    config = configuration();
    config.zones[1].initial_credit_kj = 3.;
    assert(!budget.start(config, level(), 0));
    config = configuration();
    config.layout = 2;
    assert(!budget.start(config, level(), 0));
    assert(!budget.start(configuration(), level(-1.), 0));
    assert(budget.start(configuration(), level(), 0));
    assert(!budget.start(configuration(), level(), 0));
}

void settle_once()
{
    PowerBudget budget{};
    assert(budget.start(configuration(), level(), 0));
    const Request request{};
    const auto first = request.send(budget);
    assert(first.allowed() && !first.limited_zones);
    // Six stations at 200 kW. Each zone has three half windings.
    for (unsigned i = 0; i < zone_count; ++i) {
        assert(first.required_kw[i] == 300. && first.headroom_kw[i] == 200.);
        assert(std::abs(first.credit_kj[i] - .934) < 1.e-12);
        assert(std::abs(first.projected_credit_kj[i] - .830) < 1.e-12);
    }
    assert(request.send(budget).status == PowerStatus::InvalidTime);
    auto retry = Request(period);
    retry.supply.available_kw[2] = 299.99;
    auto report = retry.send(budget);
    assert(report.status == PowerStatus::InstantaneousLimit && report.limited_zones == 4);
    assert(budget.credit_kj() == first.credit_kj);
    retry.supply = nominal;
    report = retry.send(budget);
    assert(report.allowed() && std::abs(report.credit_kj[2] - .834) < 1.e-12);
    assert(report.credit_kj == budget.credit_kj());
}

void energy_and_recharge()
{
    auto config = configuration();
    config.zones[0].initial_credit_kj = .16;
    PowerBudget budget{};
    assert(budget.start(config, level(), 0));
    const auto refused = Request{}.send(budget);
    assert(refused.status == PowerStatus::EnergyLimit && refused.limited_zones == 1);
    assert(refused.credit_kj[0] > 0. && refused.projected_credit_kj[0] < 0.);
    assert(budget.credit_kj()[0] == .16);
    // Recovery is limited to a fraction of unused continuous power.
    config.zones[2].initial_credit_kj = 1.99;
    config.zones[3].recharge_fraction = 0.;
    PowerBudget idle{};
    assert(idle.start(config, level(0.), 0));
    Request request{};
    request.proposal.command = level(0.);
    for (auto& lane : request.data.lanes)
        lane.measured = level(0.);
    const auto report = request.send(idle);
    assert(report.allowed());
    assert(std::abs(report.credit_kj[0] - (.16 + 280. * .25 * .0033)) < 1.e-12);
    assert(report.credit_kj[2] == 2. && report.credit_kj[3] == 1.);
}

void inputs_and_envelope()
{
    PowerBudget budget{};
    assert(budget.start(configuration(), level(), 0));
    Request request{};
    request.supply.powered_mask = 13;
    const auto outage = request.send(budget);
    assert(outage.status == PowerStatus::UnpoweredZone && outage.limited_zones == 2);
    request.supply = nominal;
    request.supply.available_kw[1] = NAN;
    assert(request.send(budget).status == PowerStatus::InvalidAvailability);
    request.supply = nominal;
    request.proposal.voting_mask = 1;
    assert(request.send(budget).status == PowerStatus::InvalidCommand);
    request.proposal.voting_mask = 7;
    request.proposal.command.surface_radians[3] = NAN;
    assert(request.send(budget).status == PowerStatus::InvalidCommand);
    request.proposal.command = level(3000.);
    auto& lane = request.data.lanes[2];
    lane.readback_time_us = 1;
    assert(request.send(budget).status == PowerStatus::InvalidFeedback);
    lane.readback_time_us = 0;
    lane.air.axial_speed_mps = 6.;
    assert(request.send(budget).status == PowerStatus::AirspeedConflict);
    lane.air.axial_speed_mps = 2.;
    lane.measured.thrust_newtons[0] = 6000.;
    request.supply.available_kw.fill(330.);
    const auto excess = request.send(budget);
    assert(excess.status == PowerStatus::InstantaneousLimit && excess.limited_zones == 3);
    // A nonvoting lane is excluded, but the previous vector still counts.
    request.proposal.voting_mask = 3;
    request.proposal.isolated_mask = 4;
    const auto report = request.send(budget);
    assert(report.allowed() && report.required_kw[0] == 300.);
}

void time_and_layout()
{
    PowerBudget budget{};
    auto config = configuration();
    config.layout = 1;
    const Microseconds start = std::numeric_limits<Microseconds>::max() - 1999u;
    assert(budget.start(config, level(), start));
    Request request(start);
    request.deadline = request.now;
    assert(request.send(budget).status == PowerStatus::InvalidTime);
    request = Request(start);
    request.proposal.command.tilt_radians[1] = F11_HALF_PI;
    const auto report = request.send(budget);
    assert(report.allowed() && report.required_kw[0] == 300. && report.required_kw[1] == 300.);
    assert(report.required_kw[2] > 310. && report.required_kw[3] == report.required_kw[2]);
    assert(Request(start + period).send(budget).allowed());
    assert(request.send(budget).status == PowerStatus::InvalidTime);
}
} // namespace

int main()
{
    reject_bad_ratings();
    settle_once();
    energy_and_recharge();
    inputs_and_envelope();
    time_and_layout();
}
