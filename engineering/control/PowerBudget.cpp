// SPDX-License-Identifier: GPL-3.0-or-later
#include "PowerBudget.hpp"
#include "PowerModel.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace power_model
{

bool within(double value, double lower, double upper) noexcept
{
    return value >= lower && value <= upper;
}

bool valid(const ZoneRating& zone) noexcept
{
    // Numeric domains protect the accounting arithmetic. The application's
    // specific ratings may be much smaller than these representable limits.
    return within(zone.continuous_kw, .01, 1.e6) &&
           within(zone.peak_kw, zone.continuous_kw, 1.e6) && within(zone.capacity_kj, 0., 1.e9) &&
           within(zone.initial_credit_kj, 0., zone.capacity_kj) &&
           within(zone.recharge_fraction, 0., 1.);
}

PowerStatus check_supply(const PowerAvailability& supply, unsigned& unavailable) noexcept
{
    if (supply.powered_mask > all_zones || !within(supply.axial_speed_upper_mps, 0., 120.))
        return PowerStatus::InvalidAvailability;
    if (supply.powered_mask != all_zones) {
        unavailable = all_zones ^ supply.powered_mask;
        return PowerStatus::UnpoweredZone;
    }
    for (double available : supply.available_kw)
        if (!within(available, 0., 1.e6))
            return PowerStatus::InvalidAvailability;
    if (supply.stations && !supply.stations->valid())
        return PowerStatus::InvalidStationLimits;
    return PowerStatus::Allowed;
}

void extend_bound(Actuators& bound, const Actuators& sample) noexcept
{
    // The static proxy is monotone in thrust and in tilt over [0, pi/2].
    // This is a conservative power bound only. It never becomes a command.
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        bound.thrust_newtons[i] = std::max(bound.thrust_newtons[i], sample.thrust_newtons[i]);
        bound.tilt_radians[i] = std::max(bound.tilt_radians[i], sample.tilt_radians[i]);
    }
}

bool estimate_load(unsigned layout, const Actuators& upper, double airspeed,
                   ZoneValues& kw) noexcept
{
    return f11_zone_power(layout, 0u, upper.thrust_newtons.data(), upper.tilt_radians.data(),
                          airspeed, kw.data());
}

double remaining_credit(const ZoneRating& zone, double credit_kj, double kw,
                        Microseconds elapsed_us) noexcept
{
    // kW * seconds = kJ. Never recharge at full unused power unless an
    // explicit recovery factor of one was configured.
    double margin = zone.continuous_kw - kw;
    if (margin > 0.)
        margin *= zone.recharge_fraction;
    return std::min(zone.capacity_kj, credit_kj + margin * (double(elapsed_us) * 1.e-6));
}

PowerStatus readback_bound(const SensorFrame& estimates, const FlightOutput& proposal,
                           double airspeed, Actuators& upper) noexcept
{
    if (estimates.number != proposal.frame || proposal.selected_lane >= lane_count ||
        proposal.voting_mask > 7u || proposal.isolated_mask > 7u ||
        !(proposal.voting_mask & (1u << proposal.selected_lane)) ||
        (proposal.voting_mask & proposal.isolated_mask))
        return PowerStatus::InvalidCommand;
    unsigned support = 0;
    for (unsigned i = 0; i < lane_count; ++i) {
        if (!(proposal.voting_mask & (1u << i)))
            continue;
        const auto& lane = estimates.lanes[i];
        if (!lane.qualified || lane.frame != estimates.number || !lane.measured.within_limits() ||
            estimates.release_us - lane.readback_time_us > FlightController::max_readback_age_us ||
            estimates.release_us - lane.air.time_us > FlightController::max_air_age_us)
            return PowerStatus::InvalidFeedback;
        if (!within(lane.air.axial_speed_mps, 0., airspeed))
            return PowerStatus::AirspeedConflict;
        extend_bound(upper, lane.measured);
        ++support;
    }
    return support >= 2u ? PowerStatus::Allowed : PowerStatus::InvalidCommand;
}

} // namespace power_model

using namespace power_model;

bool PowerBudget::start(const PowerConfiguration& limits, const Actuators& previous,
                        Microseconds initial_us) noexcept
{
    if (started_ || limits.layout > 1u || !previous.within_limits())
        return false;
    for (const auto& zone : limits.zones)
        if (!valid(zone))
            return false;
    limits_ = limits;
    previous_ = previous;
    last_us_ = initial_us;
    for (unsigned i = 0; i < zone_count; ++i)
        credit_[i] = limits.zones[i].initial_credit_kj;
    started_ = true;
    return true;
}

PowerReport PowerBudget::admit(const SensorFrame& estimates, const FlightOutput& proposal,
                               const PowerAvailability& supply, Microseconds now_us,
                               Microseconds next_deadline_us) noexcept
{
    PowerReport report{};
    if (!started_)
        return report;
    const Microseconds elapsed = now_us - last_us_;
    const Microseconds horizon = next_deadline_us - now_us;
    if ((released_ && !elapsed) || elapsed > longest_interval || !horizon ||
        horizon > longest_interval || now_us - estimates.release_us >= FlightController::period_us)
        return {.status = PowerStatus::InvalidTime};
    report.status = check_supply(supply, report.limited_zones);
    if (!report.allowed())
        return report;
    if (!proposal.command.within_limits())
        return {.status = PowerStatus::InvalidCommand};
    if (supply.stations) {
        report.limited_stations = supply.stations->exceeded_by(proposal.command);
        if (report.limited_stations) {
            report.status = PowerStatus::StationLimit;
            return report;
        }
    }

    Actuators upper = previous_;
    const auto check = readback_bound(estimates, proposal, supply.axial_speed_upper_mps, upper);
    if (check != PowerStatus::Allowed)
        return {.status = check};
    ZoneValues before{};
    if (!estimate_load(limits_.layout, upper, supply.axial_speed_upper_mps, before))
        return {.status = PowerStatus::InvalidFeedback};
    extend_bound(upper, proposal.command);
    if (!estimate_load(limits_.layout, upper, supply.axial_speed_upper_mps, report.required_kw))
        return {.status = PowerStatus::InvalidCommand};

    unsigned instantaneous = 0, exhausted = 0;
    for (unsigned i = 0; i < zone_count; ++i) {
        const auto& zone = limits_.zones[i];
        const double permitted = std::min(zone.peak_kw, supply.available_kw[i]);
        const double demand = report.required_kw[i];
        report.headroom_kw[i] = permitted - demand;
        if (demand > permitted)
            instantaneous |= 1u << i;
        // Settle the previous interval once, then check enough credit to
        // hold this proposal until the latest possible next publication.
        const double preceding = std::max(previous_kw_[i], before[i]);
        report.credit_kj[i] = remaining_credit(zone, credit_[i], preceding, elapsed);
        report.projected_credit_kj[i] =
            remaining_credit(zone, report.credit_kj[i], demand, horizon);
        if (report.credit_kj[i] < 0. || report.projected_credit_kj[i] < 0.)
            exhausted |= 1u << i;
    }
    report.limited_zones = instantaneous | exhausted;
    if (report.limited_zones) {
        report.status = instantaneous ? PowerStatus::InstantaneousLimit : PowerStatus::EnergyLimit;
        return report;
    }
    report.status = PowerStatus::Allowed;
    previous_kw_ = report.required_kw;
    previous_ = proposal.command;
    credit_ = report.credit_kj;
    last_us_ = now_us;
    released_ = true;
    return report;
}
} // namespace opentriplex
