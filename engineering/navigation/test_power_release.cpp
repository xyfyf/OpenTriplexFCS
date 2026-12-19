// SPDX-License-Identifier: GPL-3.0-or-later
// One transaction at a time. Compare the old and constrained wrench
// allocations without changing the sensor input or advancing a plant.
#include "FlightExecutive.hpp"
#include "test_fixtures.hpp"
#include <algorithm>
#include <numeric>

using namespace fixtures;
namespace
{
constexpr unsigned epoch = 9;
constexpr Microseconds opened = step + FlightExecutive::opens_us;
constexpr Microseconds now = opened + 100u;

void start(FlightExecutive& executive, bool require = true)
{
    Alignments initial{};
    initial.fill(alignment());
    assert(executive.align(initial));
    ExecutiveConfig config{
        .epoch = epoch, .first_release_us = step, .require_power_preview = require};
    config.power.zones.fill({.continuous_kw = 280.,
                             .peak_kw = 500.,
                             .capacity_kj = 4.,
                             .initial_credit_kj = 3.,
                             .recharge_fraction = .25});
    assert(executive.start(config, aircraft, plan(), hover()) == Activation::Ready);
}

PowerPreview preview()
{
    return {.ticket = {epoch, 0},
            .sampled_us = step,
            .supply = {.available_kw = {500., 500., 500., 500.},
                       .powered_mask = 15,
                       .axial_speed_upper_mps = 5.,
                       .stations = ThrustLimits::uniform(7000.)}};
}

ReleasePermit permit(const PowerPreview& input)
{
    return {.ticket = input.ticket,
            .issued_us = opened,
            .authorized = true,
            .permitted_lanes = 7,
            .supply = input.supply};
}

void invalid_sources()
{
    static FlightExecutive e;
    start(e);
    auto supply = preview();
    const auto initial = e.credit_kj();
    const auto data = frame(0, step);
    assert(e.prepare(data).status == ReleaseStatus::MissingPreview);
    supply.ticket.epoch--;
    assert(e.prepare(data, supply).status == ReleaseStatus::InvalidPreview);
    supply = preview();
    ++supply.ticket.frame;
    assert(e.prepare(data, supply).status == ReleaseStatus::InvalidPreview);
    supply = preview();
    ++supply.sampled_us;
    assert(e.prepare(data, supply).status == ReleaseStatus::InvalidPreview);
    supply.sampled_us = step - FlightExecutive::maximum_preview_age_us - 1;
    assert(e.prepare(data, supply).status == ReleaseStatus::InvalidPreview);
    assert(e.phase() == ExecutivePhase::Collecting && e.credit_kj() == initial);
    supply = preview();
    supply.supply.available_kw[0] = 20.;
    const auto failure = e.prepare(data, supply);
    assert(failure.status == ReleaseStatus::PowerPlanningRefused);
    assert(failure.plan.status == PowerStatus::InstantaneousLimit &&
           failure.plan.limited_zones == 1);
    assert(e.phase() == ExecutivePhase::Inhibited && e.credit_kj() == initial);
    assert(e.expected_frame() == 0 && e.estimate(0)->now == 0);
}

void constrained_wrench()
{
    static FlightExecutive e;
    start(e);
    auto limit = preview();
    limit.supply.stations->upper_n[0] = 3850.;
    const auto p = e.prepare(frame(0, step), limit);
    assert(p.ready() && p.plan.feasible() && p.plan.capped_stations == 1u);
    const auto before = e.credit_kj();
    Publication out{};
    auto release = e.publish(permit(limit), now, out);
    assert(release.published() && release.power.allowed() && release.envelope.allowed());
    const auto& flight = out.flight;
    assert(flight.capped_stations == 1 && flight.binding_stations == 1);
    assert(flight.command.thrust_newtons[0] == 3850. && flight.voting_mask == 7u);
    assert(flight.command.follows(hover(), flight.mode));
    assert(!p.plan.limits.exceeded_by(flight.command));
    const auto& upper = p.plan.limits.upper_n;
    assert(flight.thrust_bound_n == std::accumulate(upper.begin(), upper.end(), 0.));
    // A post-vote clip would leave a roughly 73 N deficit. Check total
    // delivered command and the other motors' redistributed share.
    const auto& thrust = flight.command.thrust_newtons;
    const double sum = std::accumulate(thrust.begin(), thrust.end(), 0.);
    assert(std::abs(sum - aircraft.mass_kg * F11_G) < 1.);
    assert(*std::max_element(thrust.begin(), thrust.end()) > hover().thrust_newtons[0] + 10.);
    assert(std::abs(flight.residual_thrust_n) < 1.);
    assert(e.expected_frame() == 1 && e.estimate(0)->now == step);
    assert(e.credit_kj() == release.power.credit_kj && e.credit_kj() != before);
    for (unsigned z = 0; z < zone_count; ++z) {
        assert(release.envelope.required_kw[z] >= release.power.required_kw[z]);
        assert(release.envelope.required_kw[z] == p.plan.upper_kw[z]);
    }
    assert(release.envelope.projected_credit_kj != release.power.projected_credit_kj);
    // A fresh preview is required each cycle.
    assert(e.prepare(frame(1, 2 * step)).status == ReleaseStatus::MissingPreview);
    assert(e.prepare(frame(1, 2 * step), limit).status == ReleaseStatus::InvalidPreview);
}

void revised_supply(unsigned reason)
{
    static FlightExecutive group[5];
    auto& e = group[reason];
    start(e);
    auto origin = preview();
    const auto initial = e.credit_kj();
    auto ready = e.prepare(frame(0, step), origin);
    assert(ready.ready());
    auto changed = permit(origin);
    if (reason == 0)
        changed.supply.stations->upper_n[4] = 2000.;
    if (reason == 1)
        changed.supply.powered_mask = 11u;
    if (reason == 2)
        changed.supply.stations.reset();
    if (reason == 3)
        changed.supply.stations = ThrustLimits::uniform(3950.);
    if (reason == 4)
        changed.supply.available_kw[0] = 300.;
    Publication untouched{.time_us = 19};
    auto denied = e.publish(changed, now, untouched);
    assert(!denied.published() && untouched.time_us == 19);
    if (reason < 3) {
        assert(denied.status == ReleaseStatus::PowerRefused);
        if (reason == 0)
            assert(denied.power.status == PowerStatus::StationLimit &&
                   denied.power.limited_stations == 16u);
        if (reason == 1)
            assert(denied.power.status == PowerStatus::UnpoweredZone);
        if (reason == 2)
            assert(denied.power.status == PowerStatus::MissingStationLimits);
    } else {
        // The command itself still fits. It was computed against more
        // support than the permit now allows. Do not reuse that result.
        assert(denied.status == ReleaseStatus::PowerEnvelopeChanged && denied.power.allowed());
        if (reason == 3)
            assert(denied.envelope.status == PowerStatus::StationLimit &&
                   denied.envelope.limited_stations == 63u);
        else
            assert(denied.envelope.status == PowerStatus::InstantaneousLimit &&
                   denied.envelope.limited_zones == 1u);
    }
    assert(e.expected_frame() == 0 && e.estimate(0)->now == 0 && e.credit_kj() == initial);
    assert(e.phase() == ExecutivePhase::Inhibited);
}

void limited_zone()
{
    static FlightExecutive e;
    start(e);
    auto input = preview();
    input.supply.available_kw[0] = 300.;
    input.supply.stations.reset();
    auto data = frame(0, step);
    data.lanes[1].feedback.qualified = false;
    data.lanes[1].feedback.measured.thrust_newtons.fill(7000.);
    auto result = e.prepare(data, input);
    assert(result.ready() && result.tracking.usable_lanes == 5);
    assert(result.plan.capped_stations == 7 && result.plan.limited_zones == 1);
    Publication publication{};
    auto report = e.publish(permit(input), now, publication);
    assert(report.published() && report.envelope.required_kw[0] <= 300.);
    assert(publication.flight.voting_mask == 5 && publication.flight.capped_stations == 7);
    assert(publication.flight.binding_stations == 0);
}
} // namespace

int main()
{
    invalid_sources();
    constrained_wrench();
    for (unsigned reason = 0; reason < 5; ++reason)
        revised_supply(reason);
    limited_zone();
}
