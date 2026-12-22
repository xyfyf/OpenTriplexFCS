// SPDX-License-Identifier: GPL-3.0-or-later
#include "HighVoltage.hpp"
#include <algorithm>
#include <bit>
#include <cmath>

namespace opentriplex
{
namespace
{
double strings(unsigned mask) noexcept
{
    return 4. - static_cast<double>(std::popcount(mask));
}

BusState evaluate(const PackModel& m, FrameNumber frame, unsigned disabled, double soc) noexcept
{
    const double online = strings(disabled);
    const double v = std::lerp(m.empty_v,m.full_v,soc);
    BusState s{frame,disabled,soc,v};
    s.valid = true;
    if (online == 0.)
        return s;
    s.resistance_ohm = m.resistance_ohm/online;
    // Integrate open-circuit voltage over the available charge. No
    // remaining energy from an isolated string is counted.
    s.energy_kwh = online*m.string_ah*soc*(v+m.empty_v)/2000.;
    const double amps = std::max(0.,std::min({online*m.string_limit_a,
        (v-m.cutoff_v)/s.resistance_ohm, .5*v/s.resistance_ohm,
        online*m.string_ah*soc*3600./F11_DT}));
    s.limit_kw = amps*(v-amps*s.resistance_ohm)/1000.;
    return s;
}
} // namespace

bool PackModel::valid() const noexcept
{
    return empty_v >= 400. && full_v > empty_v && full_v <= 1200. &&
           cutoff_v >= .5*full_v && cutoff_v < empty_v &&
           resistance_ohm >= .001 && resistance_ohm <= .5 &&
           string_ah >= 5. && string_ah <= 200. &&
           string_limit_a >= 50. && string_limit_a <= 1500.;
}

bool HighVoltage::start(PackModel m, double soc, FrameNumber first) noexcept
{
    if (state_.valid || !m.valid() || !(soc >= 0. && soc <= 1.))
        return false;
    model_ = m;
    state_ = evaluate(m,first,0,soc);
    return true;
}

BusState HighVoltage::isolate(FrameNumber frame, unsigned open) noexcept
{
    if (!state_.valid || frame != state_.frame || open > 15u)
        return {};
    state_ = evaluate(model_,frame,open | state_.open_mask,state_.soc);
    return state_;
}

BusInterval HighVoltage::draw(FrameNumber frame, double kw) noexcept
{
    const auto& s = state_;
    if (!s.valid || frame != s.frame || s.limit_kw <= 0. || !(kw >= 0. && kw <= s.limit_kw))
        return {};
    const double watts = kw*1000.;
    const double disc = s.open_v*s.open_v-4.*s.resistance_ohm*watts;
    if (!(disc >= 0.))
        return {};
    // Low-current solution of P = I (Voc - I R), stable at small load.
    const double amps = 2.*watts/(s.open_v+std::sqrt(disc));
    const double voltage = s.open_v-amps*s.resistance_ohm;
    const double loss = amps*amps*s.resistance_ohm/1000.;
    const double charge = strings(s.open_mask)*model_.string_ah;
    const double soc = s.soc-amps*F11_DT/(3600.*charge);
    if (voltage < model_.cutoff_v-1.e-8 || soc < -1.e-12)
        return {};
    state_ = evaluate(model_,frame+1u,s.open_mask,std::max(0.,soc));
    return {state_,voltage,amps,loss,kw};
}
} // namespace opentriplex
