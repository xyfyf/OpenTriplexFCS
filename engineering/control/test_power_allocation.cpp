// SPDX-License-Identifier: GPL-3.0-or-later
// Closed-form checks of power headroom. No motion or plant is involved.
#include "PowerBudget.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

using namespace opentriplex;
namespace
{
constexpr PowerAvailability normal{.available_kw = {500., 500., 500., 500.}, .powered_mask = 15u};
constexpr PowerWindow first{3200u, 3500u, 8500u};

Actuators level(double thrust)
{
    Actuators a{};
    a.thrust_newtons.fill(thrust);
    return a;
}

PowerConfiguration ratings(unsigned layout = 0u)
{
    PowerConfiguration cfg{.layout = layout};
    cfg.zones.fill({.continuous_kw = 280.,
                    .peak_kw = 500.,
                    .capacity_kj = 6.,
                    .initial_credit_kj = 3.,
                    .recharge_fraction = .5});
    return cfg;
}

PowerReadbacks readings()
{
    PowerReadbacks r{.usable_lanes = 7u};
    r.measured.fill(level(4000.));
    return r;
}

void near(double a, double b)
{
    assert(std::abs(a - b) < 1.e-8);
}

PowerReport admit_upper(PowerBudget& budget, const PowerPlan& plan, const PowerAvailability& supply,
                        Microseconds start, Microseconds offset)
{
    SensorFrame frame{.release_us = start};
    for (auto& lane : frame.lanes) {
        lane.qualified = true;
        lane.measured = level(4000.);
        lane.air.time_us = lane.readback_time_us = start;
        lane.air.axial_speed_mps = supply.axial_speed_upper_mps;
    }
    FlightOutput upper{.voting_mask = 7u};
    upper.command.thrust_newtons = plan.limits.upper_n;
    upper.command.tilt_radians.fill(.34 * F11_DT);
    return budget.admit(frame, upper, supply, start + offset, start + first.next_closes_us);
}

void independent_feeds()
{
    for (unsigned layout : {0u, 1u}) {
        PowerBudget budget;
        assert(budget.start(ratings(layout), level(4000.), 0));
        const auto initial = budget.credit_kj();
        auto supply = normal;
        supply.available_kw[0] = 300.;
        const auto result = budget.plan(readings(), supply, first);
        assert(result.feasible() && result.limited_zones == 1u);
        assert(result.capped_stations == (layout ? 13u : 7u));
        for (unsigned i = 0; i < F11_STATIONS; ++i) {
            const bool capped = result.capped_stations & (1u << i);
            near(result.limits.upper_n[i], capped ? 4000. : 4200.);
        }
        for (double kw : result.baseline_kw)
            near(kw, 300.);
        assert(budget.credit_kj() == initial);
        auto retry = budget.plan(readings(), supply, first);
        assert(retry.feasible() && retry.limits.upper_n == result.limits.upper_n);
        const auto released = admit_upper(budget, result, supply, 0, 3300);
        assert(released.allowed() && released.required_kw == result.upper_kw);
        near(released.credit_kj[0], 3. - .0033 * 20.);
    }
}

void shared_winding()
{
    PowerBudget budget;
    assert(budget.start(ratings(), level(4000.), 0));
    auto supply = normal;
    // Layout 0. A tight zone 0 freezes stations 0, 1, 2 at one quarter
    // increment. Zone 1 shares station 0. The two remaining stations on
    // zone 1 get three quarters each. Station 3 retains its entire step.
    const double extra = 100. * (std::pow(1.05, 1.5) - 1.);
    supply.available_kw[0] = 300. + .75 * extra;
    supply.available_kw[1] = 300. + 1.75 * extra;
    const auto plan = budget.plan(readings(), supply, first);
    assert(plan.feasible() && plan.limited_zones == 3u && plan.capped_stations == 55u);
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double expected = i < 3 ? 4050. : i == 3 ? 4200. : 4150.;
        assert(std::abs(plan.limits.upper_n[i] - expected) < 1.e-5);
    }
    for (unsigned z = 0; z < zone_count; ++z)
        assert(plan.upper_kw[z] <= plan.allowed_kw[z]);
    assert(admit_upper(budget, plan, supply, 0, 3499).allowed());
}

void movement_and_readback()
{
    PowerBudget budget;
    assert(budget.start(ratings(), level(4000.), 0));
    auto supply = normal;
    supply.stations = ThrustLimits::uniform(7000.);
    supply.stations->upper_n[1] = 3799.99;
    assert(budget.plan(readings(), supply, first).status == PowerStatus::NoReachableCommand);
    supply.stations->upper_n[1] = 3800.;
    auto plan = budget.plan(readings(), supply, first);
    assert(plan.feasible() && plan.capped_stations == 2u);
    near(plan.limits.upper_n[1], 3800.);
    auto check = readings();
    check.measured[0].thrust_newtons[1] = 4400.;
    check.measured[0].tilt_radians[1] = .2;
    supply.axial_speed_upper_mps = 20.;
    plan = budget.plan(check, supply, first);
    assert(plan.feasible() && plan.limits.upper_n[1] == 3800.);
    // A smaller demand on this motor does not erase the high feedback.
    const double extra =
        100. * (std::pow(1.10, 1.5) - 1.) + 4400. * 20. * std::sin(.2) / (2. * 1000. * .83);
    const double other = 4000. * 20. * std::sin(.34 * F11_DT) / (2. * 1000. * .83);
    near(plan.baseline_kw[0], 300. + extra + 2. * other);
    near(plan.baseline_kw[2], plan.baseline_kw[0]);
    check.usable_lanes = 6u;
    auto healthy = budget.plan(check, supply, first);
    near(healthy.baseline_kw[0], 300. + 3. * other);
    check.usable_lanes = 4u;
    assert(budget.plan(check, supply, first).status == PowerStatus::InvalidFeedback);
    supply.stations->upper_n[0] = std::numeric_limits<double>::quiet_NaN();
    assert(budget.plan(readings(), supply, first).status == PowerStatus::InvalidStationLimits);
}

void time_and_burst()
{
    const Microseconds start = UINT32_MAX - 1600u;
    constexpr Microseconds open = 3200, close = 3500, next = 8500;
    const PowerWindow window{start + open, start + close, start + next};
    for (Microseconds offset : {3200u, 3499u}) {
        auto cfg = ratings();
        cfg.zones[2].initial_credit_kj = .20;
        PowerBudget budget;
        assert(budget.start(cfg, level(4000.), start));
        const auto result = budget.plan(readings(), normal, window);
        assert(result.feasible() && result.energy_zones == 4u && result.limited_zones == 4u);
        near(result.allowed_kw[2], 280. + (.20 - 20. * .0032) / .0053);
        assert(admit_upper(budget, result, normal, start, offset).allowed());
        assert(budget.plan(readings(), normal, window).status == PowerStatus::InvalidTime);
    }
    auto cfg = ratings();
    cfg.zones[2].initial_credit_kj = .16;
    PowerBudget budget;
    assert(budget.start(cfg, level(4000.), start));
    const auto exhausted = budget.plan(readings(), normal, window);
    assert(exhausted.status == PowerStatus::EnergyLimit && exhausted.limited_zones == 4u);
    near(budget.credit_kj()[2], .16);
    auto bad = window;
    bad.next_closes_us = bad.closes_us;
    assert(budget.plan(readings(), normal, bad).status == PowerStatus::InvalidTime);
}

void baseline_refusal()
{
    PowerBudget budget;
    assert(budget.plan(readings(), normal, first).status == PowerStatus::Unconfigured);
    assert(budget.start(ratings(), level(4000.), 0));
    auto supply = normal;
    supply.available_kw[0] = 299.99;
    auto failed = budget.plan(readings(), supply, first);
    assert(failed.status == PowerStatus::InstantaneousLimit && failed.limited_zones == 1u);
    supply.powered_mask = 13u;
    failed = budget.plan(readings(), supply, first);
    assert(failed.status == PowerStatus::UnpoweredZone && failed.limited_zones == 2u);
    assert(budget.credit_kj()[0] == 3.);
    PowerBudget idle;
    assert(idle.start(ratings(), level(0.), 0));
    auto low = readings();
    low.measured.fill(level(0.));
    supply = normal;
    supply.stations = ThrustLimits::uniform(10.);
    assert(idle.plan(low, supply, first).status == PowerStatus::NoReachableCommand);
}
} // namespace

int main()
{
    independent_feeds();
    shared_winding();
    movement_and_readback();
    time_and_burst();
    baseline_refusal();
}
