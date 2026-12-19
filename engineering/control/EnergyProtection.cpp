// SPDX-License-Identifier: GPL-3.0-or-later
// 推进受限时优先保速 / Do not trade sustained kinetic energy for climb.
// Thresholds are hypotheses for the six-tilt research model. This limiter
// does not establish obstacle clearance, available thrust or stall margin.
#include "EnergyProtection.hpp"
#include "wing_internal.h"
#include <algorithm>

namespace wing
{
namespace
{
constexpr double maximum_climb = 3.5;
constexpr double power_bound = 120.; // W/kg, signed before filtering
constexpr double filter_gain = dt / (.100 + dt);
constexpr unsigned entry_samples = 30;
constexpr unsigned recovery_samples = 100;
constexpr double restrict_step = 2. * dt;
constexpr double restore_step = .75 * dt;

struct Thresholds {
    double speed_error_mps, deficit_w_kg, loss_w_kg;
};
constexpr Thresholds enter{.50, 18., 10.};
constexpr Thresholds clear{.20, 6., 3.};

bool valid_sample(const EnergySample& s) noexcept
{
    // Match the enclosing speed filter and climb controller. The two
    // rates have different arithmetic domains: measured power includes
    // g * climb plus V * Vdot, requested power also includes speed error.
    return ok(s.tas_mps, 0., 180.) && ok(s.target_mps, 0., max_tas_target) &&
           bounded(s.tas_rate_mps2, 8.) && bounded(s.requested_w_kg, 20000.) &&
           bounded(s.measured_w_kg, 2000.) && bounded(s.climb_demand_mps, maximum_climb);
}

double filtered(double prior, double sample) noexcept
{
    const double observation = clamp(sample, -power_bound, power_bound);
    return clamp(mix(prior, observation, filter_gain), -power_bound, power_bound);
}

void restart(OtEnergyHistory& h) noexcept
{
    // A missing interval contributes no acquisition or recovery time.
    // Losing derivative history is not evidence of restored authority.
    h = {.active = 1u, .held = h.held, .ceiling_mps = h.held ? h.ceiling_mps : maximum_climb};
}

void update_ceiling(const EnergySample& x, OtEnergyHistory& h) noexcept
{
    const double speed_error = x.target_mps - x.tas_mps;
    const double deficit = x.requested_w_kg - x.measured_w_kg;
    const double loss = -x.tas_mps * x.tas_rate_mps2;
    h.deficit_w_kg = filtered(h.deficit_w_kg, deficit);
    h.loss_w_kg = filtered(h.loss_w_kg, loss);

    // Both current values and their filters must agree. A commanded
    // deceleration above target, a transient spike or an idle-thrust
    // limit alone cannot initiate speed priority.
    if (!h.held) {
        const bool shortage =
            x.thrust_limited && x.climb_demand_mps > 0. && speed_error >= enter.speed_error_mps &&
            deficit >= enter.deficit_w_kg && loss >= enter.loss_w_kg &&
            h.deficit_w_kg >= enter.deficit_w_kg && h.loss_w_kg >= enter.loss_w_kg;
        h.evidence = shortage ? h.evidence + 1u : 0u;
        if (h.evidence < entry_samples)
            return;
        h.evidence = 0u;
        h.held = 1u;
    }

    // A short interruption of saturation does not restore climb while
    // the speed is still low. Positive acceleration has negative loss.
    const bool recovering = speed_error <= clear.speed_error_mps && loss <= clear.loss_w_kg &&
                            h.loss_w_kg <= clear.loss_w_kg &&
                            (!x.thrust_limited || (deficit <= clear.deficit_w_kg &&
                                                   h.deficit_w_kg <= clear.deficit_w_kg));
    h.recovery = recovering ? increment(h.recovery, recovery_samples) : 0u;
    const double upward = std::max(0., x.climb_demand_mps);
    if (h.recovery == recovery_samples) {
        h.ceiling_mps += restore_step;
        if (h.ceiling_mps >= upward) {
            h.held = h.recovery = 0u;
            h.ceiling_mps = maximum_climb;
        }
    } else if (!recovering) {
        // Lower the permitted positive climb from the actual request,
        // never from a nominal maximum that may be well above it.
        h.ceiling_mps = std::max(0., std::min(h.ceiling_mps, upward) - restrict_step);
    }
}
} // namespace

bool valid_energy_history(const OtEnergyHistory& h) noexcept
{
    if (h.active > 1u || h.held > 1u || h.evidence >= entry_samples ||
        h.recovery > recovery_samples || !bounded(h.deficit_w_kg, power_bound) ||
        !bounded(h.loss_w_kg, power_bound) || !ok(h.ceiling_mps, 0., maximum_climb))
        return false;
    if (!h.active)
        return !h.held && !h.evidence && !h.recovery && h.deficit_w_kg == 0. && h.loss_w_kg == 0. &&
               h.ceiling_mps == 0.;
    if (h.held)
        return !h.evidence && h.ceiling_mps < maximum_climb &&
               (!h.recovery || h.loss_w_kg <= clear.loss_w_kg);
    return !h.recovery && h.ceiling_mps == maximum_climb &&
           (!h.evidence ||
            (h.deficit_w_kg >= enter.deficit_w_kg && h.loss_w_kg >= enter.loss_w_kg));
}

bool valid_energy_report(const OtEnergyProtection& report) noexcept
{
    const auto& h = report.history;
    if (!valid_energy_history(h) || !bounded(report.requested_mps, maximum_climb))
        return false;
    const double permitted =
        h.held ? std::min(report.requested_mps, h.ceiling_mps) : report.requested_mps;
    return report.permitted_mps == permitted &&
           report.limiting == static_cast<unsigned>(permitted < report.requested_mps);
}

bool protect_energy(const EnergySample& sample, OtEnergyHistory& history,
                    OtEnergyProtection& report) noexcept
{
    if (!valid_sample(sample) || !valid_energy_history(history))
        return false;
    auto next = history;
    if (!sample.enabled)
        next = {};
    else if (!next.active || sample.fresh)
        restart(next);
    else
        update_ceiling(sample, next);

    const double request = sample.climb_demand_mps;
    const double permitted = next.held ? std::min(request, next.ceiling_mps) : request;
    const OtEnergyProtection result{.history = next,
                                    .limiting = static_cast<unsigned>(permitted < request),
                                    .requested_mps = request,
                                    .permitted_mps = permitted};
    if (!valid_energy_report(result))
        return false;
    history = next;
    report = result;
    return true;
}
} // namespace wing
