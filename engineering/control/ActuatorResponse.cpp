// SPDX-License-Identifier: GPL-3.0-or-later
#include "ResponseModel.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
// d(position)/dt = clamp((goal-position)/tau, -rate, rate).
// A single hold can contain a rate-limited part and an exponential part.
double travel(double position, double goal, double tau, double rate) noexcept
{
    const double distance = std::abs(goal - position);
    const double linear = std::clamp(distance / rate - tau, 0., F11_DT);
    // On the rate plateau every sufficiently distant goal gives the
    // identical endpoint. Subtracting two goal-dependent terms here
    // can invert a zero-width reachable interval by one ulp.
    if (linear == F11_DT)
        return position + std::copysign(rate * F11_DT, goal - position);
    const double remaining = (distance - rate * linear) * std::exp((linear - F11_DT) / tau);
    return std::clamp(goal - std::copysign(remaining, goal - position),
                      std::min(position, goal), std::max(position, goal));
}
} // namespace

double dynamic::surface_command(double measured, double desired, double lower,
                                double upper, double tau) noexcept
{
    // Use the analytic inverse in the exponential region. For the
    // transition to rate saturation, invert the monotone hold directly.
    const double candidate = measured + (desired - measured) / -std::expm1(-F11_DT / tau);
    if (travel(measured, lower, tau, 2.5) == travel(measured, upper, tau, 2.5))
        return std::clamp(measured, lower, upper);
    if (std::abs(candidate - measured) <= 2.5 * tau)
        return std::clamp(candidate, lower, upper);
    for (unsigned k = 0; k < 42u; ++k) {
        const double mid = .5 * (lower + upper);
        if (travel(measured, mid, tau, 2.5) < desired)
            lower = mid;
        else
            upper = mid;
    }
    return .5 * (lower + upper);
}

bool ActuatorResponse::valid() const noexcept
{
    return thrust_tau >= .02 && thrust_tau <= .25 && surface_tau >= .02 && surface_tau <= .4 &&
           tilt_tau >= .08 && tilt_tau <= .9 && tilt_rate >= .08 && tilt_rate <= .7;
}

std::optional<F11Actuators>
ActuatorResponse::predict(const F11Sense& m, const F11Actuators& command) const noexcept
{
    if (!valid() || !f11_bounds(&m.feedback) || !f11_bounds(&command) ||
        m.unavailable > 63u || m.jammed > 63u || m.locked_surface > 15u ||
        m.layout > 1u || m.supply_lost > 15u || !(m.winding >= 0. && m.winding <= 1.))
        return std::nullopt;
    auto next = m.feedback;
    const double gain = -std::expm1(-F11_DT / thrust_tau);
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double cap = f11_cap_at(m.layout, m.supply_lost, i, m.winding);
        const double target = (m.unavailable & (1u << i)) ? 0. : std::min(command.thrust[i], cap);
        next.thrust[i] += gain * (target - next.thrust[i]);
        if (!(m.jammed & (1u << i)))
            next.tilt[i] = travel(next.tilt[i], command.tilt[i], tilt_tau, tilt_rate);
    }
    for (unsigned i = 0; i < F11_SURFACES; ++i)
        if (!(m.locked_surface & (1u << i)))
            next.surface[i] = travel(next.surface[i], command.surface[i], surface_tau, 2.5);
    return next;
}
} // namespace opentriplex
