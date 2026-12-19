// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed vectors. No aircraft or sensor dynamics are involved.
#include "FlightController.hpp"
#include <cassert>
#include <cmath>

using namespace opentriplex;
namespace
{
constexpr double weight = 2400. * F11_G;
constexpr Microseconds tick = FlightController::period_us;

struct Fixture {
    FlightController controller;
    FlightOutput output{.frame = 99};
    Actuators last{};

    Fixture()
    {
        last.thrust_newtons.fill(weight / double(F11_STATIONS));
        FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60.};
        route.waypoints[0].height_m = 12.;
        route.waypoints[1] = {.north_m = 4400., .height_m = 12.};
        assert(controller.start({.mass_kg = 2400.}, route, last, 0u, 0u) == StartStatus::Ready);
    }

    SensorFrame sample(unsigned frame = 0) const
    {
        const Microseconds now = frame * tick;
        SensorFrame result{.number = frame, .release_us = now};
        for (auto& lane : result.lanes) {
            lane.qualified = true;
            lane.frame = frame;
            lane.navigation.time_us = lane.air.time_us = lane.readback_time_us = now;
            lane.navigation.position_m.down = -12.;
            lane.navigation.specific_force_mps2 = BodyAxes{.down = -F11_G};
            lane.measured = last;
            lane.air.density_kg_m3 = 1.225;
        }
        return result;
    }
    Decision inspect(const SensorFrame& frame) { return controller.update(frame, output); }
};

void unique_pair()
{
    for (unsigned i = 0; i < lane_count; ++i) {
        Fixture f;
        auto sample = f.sample();
        sample.lanes[i].air.density_kg_m3 = 1.15;
        sample.lanes[i].air.wind_mps.east = 4.;
        sample.lanes[i].air.wind_mps.down = 1.6;
        sample.lanes[i].air.wing_support_fraction = .08;
        const auto first = f.inspect(sample);
        const unsigned other = 7u ^ (1u << i);
        assert(first.accepted() && first.air.credible_lanes == 7u);
        assert(first.air.usable_lanes == other && f.output.voting_mask == other);
        assert(first.lanes[i] == LaneHealth::AirDataDisagreement);
        assert(f.output.isolated_mask == (1u << i));
        assert(first.air.compared_lanes[i] == other);
        const auto issues = first.air.pair_issues[i][(i + 1u) % lane_count];
        for (const auto reason : {AirIssue::Density, AirIssue::HorizontalWind,
                                  AirIssue::VerticalWind, AirIssue::WingLoad})
            assert(issues & static_cast<unsigned>(reason));
        // Shadow estimates cannot immediately rejoin or veto a working pair.
        sample = f.sample(1);
        sample.lanes[i].air.density_kg_m3 = 1.17;
        sample.lanes[(i + 1u) % lane_count].air.density_kg_m3 = 1.20;
        assert(f.inspect(sample).accepted() && f.output.voting_mask == other);
        sample = f.sample(2);
        assert(f.inspect(sample).air.usable_lanes == 7u && f.output.voting_mask == other);
        sample = f.sample(3);
        sample.lanes[(i + 1u) % lane_count].qualified = false;
        assert(!f.inspect(sample).accepted());
        assert(f.output.frame == 2u);
    }
}

void no_mixed_majority()
{
    Fixture f;
    auto sample = f.sample();
    sample.lanes[0].air.density_kg_m3 = 1.195;
    sample.lanes[2].air.density_kg_m3 = 1.255;
    auto result = f.inspect(sample);
    assert(result.status == FrameStatus::AirDataDisagreement);
    assert(result.air.status == AirStatus::AmbiguousPair);
    assert(result.air.pair_issues[0][2] && !result.air.pair_issues[0][1] &&
           !result.air.pair_issues[1][2] && result.air.usable_lanes == 0u);
    assert(f.output.frame == 99u && f.controller.expected_frame() == 0u);

    // Density agrees only in 0/1, wind only in 1/2.
    sample = f.sample();
    sample.lanes[2].air.density_kg_m3 = 1.10;
    sample.lanes[0].air.wind_mps.east = -4.;
    result = f.inspect(sample);
    assert(!result.accepted() && result.air.status == AirStatus::Disagreement);
    assert(f.output.frame == 99u && f.inspect(f.sample()).accepted());
}

void duplicate_integrity()
{
    Fixture f;
    assert(f.inspect(f.sample()).accepted());
    auto sample = f.sample(1);
    for (auto& lane : sample.lanes) {
        lane.air.time_us = lane.readback_time_us = 0;
        lane.air.density_kg_m3 += .001;
        lane.air.wing_support_fraction = .01;
    }
    const auto report = f.inspect(sample);
    assert(!report.accepted() && !report.air.credible_lanes);
    assert(report.air.lanes[0].has(AirIssue::ChangedPressureSample));
    assert(report.air.lanes[0].has(AirIssue::ChangedLoadSample));
    sample = f.sample(1);
    for (auto& lane : sample.lanes) {
        lane.air.time_us = lane.readback_time_us = 0;
        lane.air.wind_mps.east = .05; // A new estimate may reuse older pitot data.
    }
    assert(f.inspect(sample).accepted());
}

void physical_residuals()
{
    Fixture f;
    auto sample = f.sample();
    for (auto& lane : sample.lanes)
        lane.air.axial_speed_mps = 12.;
    auto report = f.inspect(sample);
    assert(!report.accepted() && report.air.lanes[1].has(AirIssue::AxialResidual));
    sample = f.sample();
    for (auto& lane : sample.lanes)
        lane.navigation.specific_force_mps2 = BodyAxes{.down = 0.};
    report = f.inspect(sample);
    assert(!report.accepted() && report.air.lanes[0].has(AirIssue::VerticalForceResidual));

    sample = f.sample();
    sample.lanes[0].navigation.specific_force_mps2.reset();
    sample.lanes[1].navigation.specific_force_mps2->forward = NAN;
    report = f.inspect(sample);
    assert(report.accepted() && !report.air.lanes[0].force_checked);
    assert(report.air.lanes[1].has(AirIssue::InvalidInput));
    assert(f.output.voting_mask == 5);
}

void fresh_evidence()
{
    Fixture f;
    for (unsigned i = 0; i < 5u; ++i) {
        auto sample = f.sample(i);
        for (auto& lane : sample.lanes) {
            lane.navigation.specific_force_mps2->down = -.75 * F11_G;
            if (i == 1u)
                lane.readback_time_us = 0;
        }
        const auto decision = f.inspect(sample);
        const auto& lane = decision.air.lanes[0];
        assert(lane.force_checked && std::abs(lane.force_residual_g - .25) < 1.e-9);
        assert(lane.same_direction_samples == (i ? i : 1u));
        assert(decision.accepted() == (i != 4u));
        if (!decision.accepted()) {
            assert(lane.has(AirIssue::VerticalForceResidual) && f.output.frame == 3u);
            assert(f.inspect(sample).air.lanes[0].same_direction_samples == 4);
        }
    }
    // A corrected retry with the opposite residual starts at one.
    auto corrected = f.sample(4);
    for (auto& lane : corrected.lanes)
        lane.navigation.specific_force_mps2->down = -1.25 * F11_G;
    const auto result = f.inspect(corrected);
    assert(result.accepted() && result.air.lanes[1].same_direction_samples == 1u);
}

void pressure_and_orientation()
{
    Fixture f;
    auto sample = f.sample();
    for (auto& lane : sample.lanes) {
        lane.navigation.attitude = {std::cos(.05), 0., std::sin(.05), 0.};
        lane.navigation.velocity_mps.north = 60. / std::cos(.1);
        lane.air.axial_speed_mps = 60.;
        lane.measured.tilt_radians.fill(.06);
        lane.navigation.specific_force_mps2 =
            BodyAxes{F11_G * std::sin(.06), 0., -F11_G * std::cos(.06)};
    }
    auto& odd = sample.lanes[2];
    odd.air.density_kg_m3 += .035;
    odd.air.axial_speed_mps += 2.;
    auto& q = sample.lanes[0].navigation.attitude;
    q.w = -q.w;
    q.y = -q.y;
    const auto report = f.inspect(sample).air;
    assert(report.usable_lanes == 3u);
    assert(report.pair_issues[0][2] == static_cast<unsigned>(AirIssue::DynamicPressure));
    assert(std::abs(report.lanes[0].measured_support_g - std::cos(.04)) < 1.e-10);
    assert(std::abs(report.lanes[1].force_residual_g) < 1.e-10);
    assert(std::abs(report.lanes[0].axial_residual_mps) < 1.e-10);
    assert(std::abs(report.lanes[0].dynamic_pressure_pa - 2205.) < 1.e-10);
}
} // namespace

int main()
{
    unique_pair();
    no_mixed_majority();
    duplicate_integrity();
    physical_residuals();
    fresh_evidence();
    pressure_and_orientation();
}
