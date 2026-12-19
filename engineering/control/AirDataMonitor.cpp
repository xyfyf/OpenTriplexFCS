// SPDX-License-Identifier: GPL-3.0-or-later
// 大气数据交叉检查 / Compare complete observations before calculating commands.
#include "AirDataMonitor.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
constexpr unsigned mask(AirIssue issue) noexcept
{
    return static_cast<unsigned>(issue);
}
bool within(double x, double limit) noexcept
{
    return x >= -limit && x <= limit;
}

bool valid_air(const AirData& air) noexcept
{
    return air.axial_speed_mps >= 0. && air.axial_speed_mps <= 100. && air.density_kg_m3 >= .7 &&
           air.density_kg_m3 <= 1.5 && air.wing_support_fraction >= -1. &&
           air.wing_support_fraction <= 2. && within(air.wind_mps.north, 30.) &&
           within(air.wind_mps.east, 30.) && within(air.wind_mps.down, 30.);
}

// Direction cosines for the forward axis in NED and local up in FRD.
// Normalizing by the squared norm makes q and -q exactly equivalent.
struct Projection {
    NorthEastDown forward{};
    BodyAxes up{};
};

bool projection(const Attitude& q, Projection& axes) noexcept
{
    const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!(norm >= .9999 && norm <= 1.0001))
        return false;
    const double scale = 2. / norm;
    axes.forward = {1. - scale * (q.y * q.y + q.z * q.z), scale * (q.x * q.y + q.w * q.z),
                    scale * (q.x * q.z - q.w * q.y)};
    axes.up = {-axes.forward.down, -scale * (q.y * q.z + q.w * q.x),
               scale * (q.x * q.x + q.y * q.y) - 1.};
    return true;
}

double projected_speed(const LaneSample& lane, const NorthEastDown& forward) noexcept
{
    const auto& v = lane.navigation.velocity_mps;
    const auto& w = lane.air.wind_mps;
    const double axial = (v.north - w.north) * forward.north + (v.east - w.east) * forward.east +
                         (v.down - w.down) * forward.down;
    // The single-ended probe cannot distinguish backflow from zero.
    return std::max(axial, 0.);
}

void vertical_balance(const LaneSample& lane, double mass, const BodyAxes& up,
                      AirLaneReport& report) noexcept
{
    // Specific force already excludes gravity. At a steady hover its
    // upward component is +1 g. No gravity term is subtracted here.
    const auto& f = *lane.navigation.specific_force_mps2;
    report.imu_support_g = (up.forward * f.forward + up.right * f.right + up.down * f.down) / F11_G;
    double forward = 0., downward = 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double angle = lane.measured.tilt_radians[i];
        const double thrust = lane.measured.thrust_newtons[i];
        forward += thrust * std::sin(angle);
        downward -= thrust * std::cos(angle);
    }
    report.measured_support_g = lane.air.wing_support_fraction +
                                (up.forward * forward + up.down * downward) / (mass * F11_G);
    report.force_residual_g = report.measured_support_g - report.imu_support_g;
    report.force_checked = true;
}

double skew_seconds(Microseconds a, Microseconds b) noexcept
{
    return 1.e-6 * std::min(a - b, b - a);
}

// Research tolerances include the skew of the corresponding instruments.
// Dynamic pressure can disagree even when each constituent is just inside
// its individual band. Do not normalize away that joint discrepancy.
unsigned differences(const LaneSample& left, const LaneSample& right, const AirLaneReport& x,
                     const AirLaneReport& y) noexcept
{
    const auto& a = left.air;
    const auto& b = right.air;
    const double pressure_skew = skew_seconds(a.time_us, b.time_us);
    const double readback_skew = skew_seconds(left.readback_time_us, right.readback_time_us);
    const double wind_skew =
        std::max(readback_skew, skew_seconds(left.navigation.time_us, right.navigation.time_us));
    const double speed = std::max(a.axial_speed_mps, b.axial_speed_mps);
    const double pressure = std::max(x.dynamic_pressure_pa, y.dynamic_pressure_pa);
    const double horizontal_wind =
        std::hypot(a.wind_mps.north - b.wind_mps.north, a.wind_mps.east - b.wind_mps.east);
    unsigned issues = 0;
    if (std::abs(a.axial_speed_mps - b.axial_speed_mps) > 1.4 + .012 * speed + 12. * pressure_skew)
        issues |= mask(AirIssue::Speed);
    if (std::abs(a.density_kg_m3 - b.density_kg_m3) > .04)
        issues |= mask(AirIssue::Density);
    if (std::abs(x.dynamic_pressure_pa - y.dynamic_pressure_pa) >
        45. + .055 * pressure + 18. * speed * pressure_skew)
        issues |= mask(AirIssue::DynamicPressure);
    if (horizontal_wind > 2.5 + 10. * wind_skew)
        issues |= mask(AirIssue::HorizontalWind);
    if (std::abs(a.wind_mps.down - b.wind_mps.down) > 1.5 + 10. * wind_skew)
        issues |= mask(AirIssue::VerticalWind);
    if (std::abs(a.wing_support_fraction - b.wing_support_fraction) > .075 + 2. * readback_skew)
        issues |= mask(AirIssue::WingLoad);
    return issues;
}

bool majority(unsigned lanes) noexcept
{
    return lanes == 3u || lanes == 5u || lanes == 6u || lanes == 7u;
}

void select_group(AirReport& report, unsigned isolated) noexcept
{
    const unsigned live = report.credible_lanes & ~isolated;
    if (!majority(live)) {
        report.status = AirStatus::InsufficientData;
        return;
    }
    unsigned count = 0, voters = 0;
    for (unsigned i = 0; i < lane_count; ++i)
        for (unsigned j = i + 1u; j < lane_count; ++j) {
            const unsigned pair = (1u << i) | (1u << j);
            if ((live & pair) == pair && !report.pair_issues[i][j]) {
                voters |= pair;
                ++count;
            }
        }
    if (!count) {
        report.status = AirStatus::Disagreement;
        return;
    }
    // A~B and B~C do not establish A~C. A previously isolated third
    // lane cannot veto the healthy pair or replace one of its members.
    if (count == 2u) {
        report.status = AirStatus::AmbiguousPair;
        return;
    }
    report.usable_lanes = voters;
    for (unsigned i = 0; i < lane_count; ++i) {
        const unsigned bit = 1u << i;
        if (!(bit & isolated & report.credible_lanes))
            continue;
        bool agrees = true;
        for (unsigned j = 0; j < lane_count; ++j)
            if ((voters & (1u << j)) && report.pair_issues[i][j])
                agrees = false;
        if (agrees)
            report.usable_lanes |= bit; // probation only, the voter retains isolation
    }
    report.status = AirStatus::Accepted;
}
} // namespace

AirLaneReport AirDataMonitor::screen(const LaneSample& lane, double mass_kg,
                                     History& history) const noexcept
{
    AirLaneReport report{};
    Projection axes{};
    const auto& air = lane.air;
    const auto& v = lane.navigation.velocity_mps;
    const auto& force = lane.navigation.specific_force_mps2;
    if (!valid_air(air) || !projection(lane.navigation.attitude, axes) || !within(v.north, 100.) ||
        !within(v.east, 100.) || !within(v.down, 100.) || !lane.measured.within_limits() ||
        (force && (!within(force->forward, 50.) || !within(force->right, 50.) ||
                   !within(force->down, 50.)))) {
        report.reasons = mask(AirIssue::InvalidInput);
        return report;
    }
    const bool same_pressure = history.have_sample && air.time_us == history.pressure_us;
    const bool same_load = history.have_sample && lane.readback_time_us == history.readback_us;
    if (same_pressure &&
        (air.axial_speed_mps != history.speed_mps || air.density_kg_m3 != history.density_kg_m3))
        report.reasons |= mask(AirIssue::ChangedPressureSample);
    if (same_load && air.wing_support_fraction != history.support)
        report.reasons |= mask(AirIssue::ChangedLoadSample);
    if (report.reasons)
        return report;

    report.axial_reference_mps = projected_speed(lane, axes.forward);
    report.axial_residual_mps = air.axial_speed_mps - report.axial_reference_mps;
    report.dynamic_pressure_pa = .5 * air.density_kg_m3 * air.axial_speed_mps * air.axial_speed_mps;
    if (std::abs(report.axial_residual_mps) > 2.5 + .035 * report.axial_reference_mps)
        report.reasons |= mask(AirIssue::AxialResidual);

    if (force) {
        vertical_balance(lane, mass_kg, axes.up, report);
        // Allow for time skew between measured thrust and the IMU. A
        // held readback cannot confirm or clear a persistent discrepancy.
        const double skew = skew_seconds(lane.readback_time_us, lane.navigation.time_us);
        const double tolerance = .18 + 5. * skew;
        const int direction = report.force_residual_g > tolerance    ? 1
                              : report.force_residual_g < -tolerance ? -1
                                                                     : 0;
        if (!same_load) {
            if (direction != history.direction || !direction)
                history.samples = 0;
            history.direction = direction;
            if (direction && history.samples < 4u)
                ++history.samples;
        }
        report.same_direction_samples = history.samples;
        if (std::abs(report.force_residual_g) > .55 + 5. * skew || history.samples == 4u)
            report.reasons |= mask(AirIssue::VerticalForceResidual);
    } else {
        history.samples = 0;
        history.direction = 0;
    }
    history.have_sample = true;
    history.pressure_us = air.time_us;
    history.readback_us = lane.readback_time_us;
    history.speed_mps = air.axial_speed_mps;
    history.density_kg_m3 = air.density_kg_m3;
    history.support = air.wing_support_fraction;
    return report;
}

AirReport AirDataMonitor::inspect(const SensorFrame& frame, const Aircraft& aircraft,
                                  unsigned timed, unsigned isolated) noexcept
{
    AirReport report{.timed_lanes = timed};
    for (unsigned i = 0; i < lane_count; ++i) {
        const unsigned bit = 1u << i;
        if (!(timed & bit))
            continue;
        report.lanes[i] = screen(frame.lanes[i], aircraft.mass_kg, history_[i]);
        if (report.lanes[i].reasons)
            continue;
        for (unsigned j = 0; j < i; ++j) {
            if (!(report.credible_lanes & (1u << j)))
                continue;
            const unsigned issues =
                differences(frame.lanes[i], frame.lanes[j], report.lanes[i], report.lanes[j]);
            report.compared_lanes[i] |= 1u << j;
            report.compared_lanes[j] |= bit;
            report.pair_issues[i][j] = report.pair_issues[j][i] = issues;
        }
        report.credible_lanes |= bit;
    }
    select_group(report, isolated);
    return report;
}
} // namespace opentriplex
