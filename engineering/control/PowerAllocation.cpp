// SPDX-License-Identifier: GPL-3.0-or-later
// 分区供电约束 / Compute an inner box for the existing wrench allocator.
// The nonlinear zone proxy is convex and monotone in each thrust. Between
// two thrusts the chord overestimates power. A feasible fraction of that
// chord therefore gives a conservative command ceiling before the QR solve.
#include "PowerModel.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
using namespace power_model;
constexpr double tilt_step_rad = .34 * F11_DT;

bool valid_window(const PowerWindow& w, Microseconds last, bool released) noexcept
{
    const auto earliest = w.opens_us - last;
    const auto latest = w.closes_us - last;
    const auto hold = w.next_closes_us - w.opens_us;
    return (earliest || !released) && earliest < latest && latest <= longest_interval &&
           hold > latest - earliest && hold <= longest_interval;
}

bool collect(const PowerReadbacks& observations, Actuators& bound) noexcept
{
    const unsigned mask = observations.usable_lanes;
    if (mask != 3u && mask != 5u && mask != 6u && mask != 7u)
        return false;
    for (unsigned i = 0; i < lane_count; ++i) {
        if (!(mask & (1u << i)))
            continue;
        if (!observations.measured[i].within_limits())
            return false;
        extend_bound(bound, observations.measured[i]);
    }
    return true;
}

// The credit at publication is a clipped affine function of publication
// time. Credit divided by remaining time has its minimum at an endpoint
// (a charging branch can only increase). Retain both endpoint checks,
// including modular time wrap. No preview changes the energy ledger.
double energy_ceiling(const ZoneRating& rating, double balance, double preceding, Microseconds last,
                      const PowerWindow& w) noexcept
{
    const auto allowed = [&](Microseconds time) {
        const double credit = remaining_credit(rating, balance, preceding, time - last);
        if (credit < 0.)
            return -1.;
        const double seconds = double(w.next_closes_us - time) * 1.e-6;
        return rating.continuous_kw + credit / seconds;
    };
    return std::min(allowed(w.opens_us), allowed(w.closes_us));
}

struct Station {
    unsigned feeds{};
    double base_n{}, upper_n{}, increment_kw{}, fraction{};
};

using Stations = std::array<Station, F11_STATIONS>;

// The power model splits a motor's load equally across its two live
// windings. Derive the increment from that same model. Do not duplicate
// the electrical coefficients in the allocation policy.
double winding_increment(unsigned layout, unsigned station, double base, double upper, double tilt,
                         double axial) noexcept
{
    if (upper <= base)
        return 0.;
    Actuators sample{};
    sample.tilt_radians[station] = tilt;
    sample.thrust_newtons[station] = base;
    ZoneValues low{}, high{};
    if (!estimate_load(layout, sample, axial, low))
        return -1.;
    sample.thrust_newtons[station] = upper;
    if (!estimate_load(layout, sample, axial, high))
        return -1.;
    const unsigned zone = f11_feed_id(layout, station, 0u);
    return high[zone] - low[zone];
}

bool prepare_stations(unsigned layout, const Actuators& before, const Actuators& baseline,
                      const PowerAvailability& supply, Stations& stations) noexcept
{
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const auto first = f11_feed_id(layout, i, 0u);
        const auto second = f11_feed_id(layout, i, 1u);
        if (first >= zone_count || second >= zone_count || first == second)
            return false;
        auto& motor = stations[i];
        motor.feeds = (1u << first) | (1u << second);
        const double rating = supply.stations ? supply.stations->upper_n[i] : 7000.;
        motor.upper_n = std::min(rating, before.thrust_newtons[i] + F11_THRUST_STEP_N);
        if (motor.upper_n < before.thrust_newtons[i] - F11_THRUST_STEP_N)
            return false;
        motor.base_n = baseline.thrust_newtons[i];
        motor.increment_kw =
            winding_increment(layout, i, motor.base_n, motor.upper_n, baseline.tilt_radians[i],
                              supply.axial_speed_upper_mps);
        if (!(motor.increment_kw >= 0.))
            return false;
        if (motor.increment_kw == 0.)
            motor.fraction = 1.;
    }
    return true;
}

// Raise every unfrozen fraction equally. At the first binding supply,
// freeze just the motors attached to it. The other motors can use their
// remaining headroom. Each nonfinal pass removes at least one zone.
void share_headroom(Stations& stations, PowerPlan& result) noexcept
{
    unsigned frozen = 0;
    for (unsigned pass = 0; pass <= zone_count; ++pass) {
        double fraction = 1.;
        unsigned blocker = 0;
        for (unsigned z = 0; z < zone_count; ++z) {
            const unsigned bit = 1u << z;
            if (frozen & bit)
                continue;
            double reserved = result.baseline_kw[z], requested = 0.;
            for (const auto& motor : stations) {
                if (!(motor.feeds & bit))
                    continue;
                if (motor.feeds & frozen)
                    reserved += motor.fraction * motor.increment_kw;
                else
                    requested += motor.increment_kw;
            }
            if (requested == 0. || reserved + requested <= result.allowed_kw[z])
                continue;
            const double slack = 1.e-11 * std::max(1., result.allowed_kw[z]);
            const double room = std::max(0., result.allowed_kw[z] - reserved - slack);
            const double share = room / requested;
            if (share < fraction) {
                fraction = share;
                blocker = bit;
            }
        }
        for (auto& motor : stations)
            if (!(motor.feeds & frozen) && motor.increment_kw > 0.)
                motor.fraction = fraction;
        if (!blocker)
            break;
        frozen |= blocker;
    }
    result.limited_zones = frozen;
}

bool finish(const Stations& stations, unsigned layout, const Actuators& previous, Actuators bound,
            const PowerAvailability& supply, PowerPlan& out) noexcept
{
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const auto& motor = stations[i];
        // When readback exceeds the rating, the proxy still counts that
        // readback. It can never relax the independent command ceiling.
        const double limit =
            motor.fraction == 1.
                ? motor.upper_n
                : std::min(motor.upper_n,
                           motor.base_n + motor.fraction * (motor.upper_n - motor.base_n));
        out.limits.upper_n[i] = limit;
        if (limit < std::min(7000., previous.thrust_newtons[i] + F11_THRUST_STEP_N))
            out.capped_stations |= 1u << i;
        bound.thrust_newtons[i] = std::max(bound.thrust_newtons[i], limit);
    }
    // Re-evaluate the simultaneous upper corner, independent of the
    // fractional headroom arithmetic. Never correct a command after voting.
    if (!out.limits.reachable_from(previous) ||
        !estimate_load(layout, bound, supply.axial_speed_upper_mps, out.upper_kw))
        return false;
    for (unsigned i = 0; i < zone_count; ++i)
        if (!(out.upper_kw[i] <= out.allowed_kw[i]))
            return false;
    return true;
}
} // namespace

PowerPlan PowerBudget::plan(const PowerReadbacks& checks, const PowerAvailability& supply,
                            PowerWindow window) const noexcept
{
    using namespace power_model;
    if (!started_)
        return {};
    if (!valid_window(window, last_us_, released_))
        return {.status = PowerStatus::InvalidTime};
    PowerPlan result{};
    result.status = check_supply(supply, result.limited_zones);
    if (!result.feasible())
        return result;

    Actuators bound = previous_;
    ZoneValues before{};
    if (!collect(checks, bound) ||
        !estimate_load(limits_.layout, bound, supply.axial_speed_upper_mps, before))
        return {.status = PowerStatus::InvalidFeedback};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double next = std::min(F11_HALF_PI, previous_.tilt_radians[i] + tilt_step_rad);
        bound.tilt_radians[i] = std::max(next, bound.tilt_radians[i]);
    }
    if (!estimate_load(limits_.layout, bound, supply.axial_speed_upper_mps, result.baseline_kw))
        return {.status = PowerStatus::InvalidFeedback};

    unsigned failed_peak = 0, failed_energy = 0;
    for (unsigned i = 0; i < zone_count; ++i) {
        const auto& rating = limits_.zones[i];
        const double instantaneous = std::min(rating.peak_kw, supply.available_kw[i]);
        const double preceding = std::max(previous_kw_[i], before[i]);
        const double energy = energy_ceiling(rating, credit_[i], preceding, last_us_, window);
        result.allowed_kw[i] = std::min(instantaneous, energy);
        if (energy < instantaneous)
            result.energy_zones |= 1u << i;
        if (result.baseline_kw[i] > instantaneous)
            failed_peak |= 1u << i;
        if (result.baseline_kw[i] > energy)
            failed_energy |= 1u << i;
    }
    if (failed_peak || failed_energy) {
        result.status = failed_peak ? PowerStatus::InstantaneousLimit : PowerStatus::EnergyLimit;
        result.limited_zones = failed_peak | failed_energy;
        return result;
    }
    Stations stations{};
    if (!prepare_stations(limits_.layout, previous_, bound, supply, stations))
        return {.status = PowerStatus::NoReachableCommand};
    share_headroom(stations, result);
    if (!finish(stations, limits_.layout, previous_, bound, supply, result))
        result.status = PowerStatus::NoReachableCommand;
    return result;
}
} // namespace opentriplex
