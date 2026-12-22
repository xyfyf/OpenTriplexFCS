// SPDX-License-Identifier: GPL-3.0-or-later
#include "ThermalNetwork.hpp"
#include "LiftAssist.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
double heat(ThermalNode node, double temperature, double ambient, double kw) noexcept
{
    const double gain = -std::expm1(-node.cooling_kw_k * F11_DT / node.capacity_kj_k);
    return temperature + gain * (ambient - temperature + node.loss * kw / node.cooling_kw_k);
}

double reserve(ThermalNode node, double c, unsigned bit, unsigned& trips) noexcept
{
    if (c >= node.trip_c)
        trips |= 1u << bit;
    return (trips & (1u << bit)) ? 0. :
           std::clamp((node.trip_c - c) / (node.trip_c - node.warn_c), 0., 1.);
}

void constrain(ThermalReport& r, const ThermalProfile& p) noexcept
{
    const auto& s = r.state;
    if (s.remaining_kwh <= 0.)
        r.trips |= 1u << 13;
    const double pack = reserve(p.battery, s.battery_c, 12u, r.trips);
    r.available_kw = s.remaining_kwh > 0. ? p.maximum_kw * pack : 0.;
    const double motor = reserve(p.motor, s.assist_motor_c, 14u, r.trips);
    const double inverter = reserve(p.inverter, s.assist_inverter_c, 15u, r.trips);
    r.assist_limit_n = r.available_kw > 0. ? assist_rating_n*std::min(motor,inverter) : 0.;
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double winding = reserve(p.motor, s.motor_c[i], i, r.trips);
        const double drive = reserve(p.inverter, s.inverter_c[i], i + 6u, r.trips);
        r.limits.upper_n[i] = r.available_kw > 0. ? 7000. * std::min(winding, drive) : 0.;
    }
}
} // namespace

bool ThermalNode::valid() const noexcept
{
    return capacity_kj_k >= 1. && capacity_kj_k <= 5000. && cooling_kw_k >= .001 &&
           cooling_kw_k <= 20. && loss >= 0. && loss <= .25 &&
           warn_c >= 20. && trip_c >= warn_c + 1. && trip_c <= 200.;
}

bool ThermalProfile::valid() const noexcept
{
    return battery.valid() && motor.valid() && inverter.valid() &&
           maximum_kw >= 100. && maximum_kw <= 4000.;
}

bool ThermalReport::consistent(const ThermalProfile& p) const noexcept
{
    if (!valid || !p.valid() || !limits.valid() || !(draw_kw >= 0. && draw_kw <= 10000.) ||
        !(state.remaining_kwh >= 0. && state.remaining_kwh <= 1000.) ||
        !(state.battery_c >= -80. && state.battery_c <= 300.) ||
        !(state.assist_motor_c >= -80. && state.assist_motor_c <= 300.) ||
        !(state.assist_inverter_c >= -80. && state.assist_inverter_c <= 300.))
        return false;
    for (unsigned j = 0; j < F11_STATIONS; ++j)
        if (!(state.motor_c[j] >= -80. && state.motor_c[j] <= 300. &&
              state.inverter_c[j] >= -80. && state.inverter_c[j] <= 300.))
            return false;
    auto expected = *this;
    constrain(expected, p);
    return expected.trips == trips && expected.available_kw == available_kw &&
           expected.assist_limit_n == assist_limit_n &&
           expected.limits.upper_n == limits.upper_n;
}

bool ThermalNetwork::start(ThermalProfile p, ThermalState s, FrameNumber first) noexcept
{
    const auto plausible = [](double c) { return c >= -80. && c <= 300.; };
    if (report_.valid || !p.valid() || !(s.remaining_kwh >= 0. && s.remaining_kwh <= 1000.) ||
        !plausible(s.battery_c) || !plausible(s.assist_motor_c) || !plausible(s.assist_inverter_c) ||
        !std::all_of(s.motor_c.begin(), s.motor_c.end(), plausible) ||
        !std::all_of(s.inverter_c.begin(), s.inverter_c.end(), plausible))
        return false;
    profile_ = p;
    report_ = {.frame = first, .state = s, .valid = true};
    constrain(report_, p);
    return true;
}

ThermalReport ThermalNetwork::advance(FrameNumber frame, const Actuators& a,
                                       double speed, double ambient) noexcept
{
    if (!report_.valid || frame != report_.frame + 1u || !a.within_limits() ||
        !(speed >= 0. && speed <= 120.) || !(ambient >= -60. && ambient <= 80.))
        return {};
    auto& s = report_.state;
    double total{};
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double t = a.thrust_newtons[i], ratio = t / 4000.;
        const double kw = 200. * ratio * std::sqrt(ratio) + t * speed * std::sin(a.tilt_radians[i]) / 830.;
        total += kw;
        s.motor_c[i] = heat(profile_.motor, s.motor_c[i], ambient, kw);
        s.inverter_c[i] = heat(profile_.inverter, s.inverter_c[i], ambient, kw);
    }
    s.battery_c = heat(profile_.battery, s.battery_c, ambient, total);
    s.remaining_kwh = std::max(0., s.remaining_kwh - total * F11_DT / 3600.);
    report_.frame = frame;
    report_.draw_kw = total;
    constrain(report_, profile_);
    return report_;
}
ThermalReport ThermalNetwork::advance_bus(FrameNumber frame, const Actuators& measured,
        double speed, double ambient, double assist, double loss, double remaining) noexcept
{
    if (!(assist >= 0. && assist <= assist_rating_n && loss >= 0. && loss <= 4000. &&
          remaining >= 0. && remaining <= report_.state.remaining_kwh))
        return {};
    auto staged = *this;
    if (!staged.advance(frame,measured,speed,ambient).valid)
        return {};
    auto& r = staged.report_;
    auto& s = r.state;
    const double kw = assist_power(assist);
    s.assist_motor_c = heat(profile_.motor,s.assist_motor_c,ambient,.5*kw);
    s.assist_inverter_c = heat(profile_.inverter,s.assist_inverter_c,ambient,.5*kw);
    auto pack = profile_.battery;
    pack.loss = 1.;
    s.battery_c = heat(pack,report_.state.battery_c,ambient,loss);
    s.remaining_kwh = remaining;
    r.draw_kw += kw;
    r.trips = report_.trips;
    constrain(r,profile_);
    if (!r.consistent(profile_))
        return {};
    report_ = r;
    return report_;
}
} // namespace opentriplex
