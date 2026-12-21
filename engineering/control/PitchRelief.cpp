// SPDX-License-Identifier: GPL-3.0-or-later
// 俯仰补偿 / Preserve both force components, spend limited moment margin.
#include "ResponseModel.hpp"
#include "BoundedPolytope.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex::dynamic
{
namespace
{
using Region = balance::BoundedPolytope<F11_EFFECTORS, F11_EFFECTORS + 4>;

double moment_budget(unsigned axis, double error) noexcept
{
    // Do not trade force. For roll and yaw use at most half of the
    // acceptance band, or the baseline error if it is already larger.
    if (axis < 2u)
        return 0.;
    return std::max(std::abs(error), axis == 2u ? 75. : 25.);
}
} // namespace

double relieve_pitch(const ResponseProblem& p, double *position, double *error) noexcept
{
    if (std::abs(error[3]) <= 150.)
        return 0.;
    const double sign = std::copysign(1., error[3]);
    Region::Region region{};
    for (unsigned j = 0; j < F11_EFFECTORS; ++j) {
        auto& box = region.constraint[j];
        box.a[j] = 1.;
        box.lower = p.lo[j] - position[j];
        box.upper = p.hi[j] - position[j];
        region.gain[j] = sign * p.b[3][j];
    }
    unsigned next = F11_EFFECTORS;
    for (unsigned i : {0u, 1u, 2u, 4u}) {
        auto& band = region.constraint[next++];
        std::copy_n(p.b[i], F11_EFFECTORS, band.a.begin());
        if (i >= 2u) {
            const double limit = moment_budget(i, error[i]);
            band.lower = error[i] - limit;
            band.upper = error[i] + limit;
        }
    }
    // A failed refinement must never displace the verified QR baseline.
    const auto result = Region::maximize(region);
    if (!result)
        return 0.;
    double gain = 0.;
    for (unsigned j = 0; j < F11_EFFECTORS; ++j)
        gain += result->shift[j] * region.gain[j];
    if (!(gain > 1.e-6 && std::abs(gain - result->upper_gain) <= 1.e-5))
        return 0.;
    const double share = std::min(1., std::abs(error[3]) / gain);
    double candidate[F11_EFFECTORS]{}, residual[5]{};
    for (unsigned j = 0; j < F11_EFFECTORS; ++j)
        candidate[j] = std::clamp(position[j] + share * result->shift[j], p.lo[j], p.hi[j]);
    for (unsigned i = 0; i < 5u; ++i) {
        residual[i] = p.target[i];
        for (unsigned j = 0; j < F11_EFFECTORS; ++j)
            residual[i] -= p.b[i][j] * candidate[j];
        if (!std::isfinite(residual[i]))
            return 0.;
        if (i < 2u && std::abs(residual[i] - error[i]) > 1.e-7)
            return 0.;
        if ((i == 2u || i == 4u) && std::abs(residual[i]) > moment_budget(i, error[i]) + 1.e-7)
            return 0.;
    }
    const double improvement = std::abs(error[3]) - std::abs(residual[3]);
    if (improvement < 1.e-6 || sign * residual[3] < -1.e-7)
        return 0.;
    std::copy_n(candidate, F11_EFFECTORS, position);
    std::copy_n(residual, 5, error);
    return improvement;
}

// The two tail commands cannot reverse instantly when the pitch error
// crosses zero. Look ahead along the common mode with differential held.
// Limit this approximation to the linear part of the lag response.
double brake_pitch(const ResponseProblem& p, const F11Sense& m, double tau,
                   double *position, double *error) noexcept
{
    const double authority = 2. * p.b[3][8];
    if (authority < 1. || (m.locked_surface & 12u))
        return 0.;
    const double alpha = -std::expm1(-F11_DT / tau);
    const double measured = .5 * (m.feedback.surface[2] + m.feedback.surface[3]);
    const double predicted = .5 * (position[8] + position[9]);
    const double target = predicted + error[3] / authority;
    const double direction = std::copysign(1., target - measured);
    if (direction * (predicted - measured) <= 0. || std::abs(target) > .6)
        return 0.;
    double room = std::abs(predicted - measured);
    for (unsigned j : {8u, 9u}) {
        const double actual = m.feedback.surface[j - 6u];
        if (std::max(std::abs(p.lo[j] - actual), std::abs(p.hi[j] - actual)) >= 2.5 * tau * alpha)
            return 0.;
        room = std::min(room, direction > 0. ? position[j] - p.lo[j] : p.hi[j] - position[j]);
    }
    if (room <= 1.e-12)
        return 0.;

    // At most ceil(1.2 / .014) holds to return from stop to stop.
    // Freeze rotor moments and pressure. This is shaping, never evidence
    // that the new demand or the subsequent readbacks will stay constant.
    const auto crosses = [&](double retreat) {
        double y = predicted - direction * retreat;
        double command = measured + (y - measured) / alpha;
        for (unsigned k = 0; k < 86u; ++k) {
            if (direction * (y - target) > 0.)
                return true;
            command -= direction * F11_SURFACE_STEP_RAD;
            if (direction * (command - target) <= 0.)
                return false;
            y += alpha * (command - y);
        }
        return true;
    };
    if (!crosses(0.))
        return 0.;
    double low = 0., high = room;
    for (unsigned k = 0; k < 32u; ++k) {
        const double mid = .5 * (low + high);
        if (crosses(mid))
            low = mid;
        else
            high = mid;
    }
    position[8] -= direction * high;
    position[9] -= direction * high;
    error[3] += direction * authority * high;
    return authority * high;
}
} // namespace opentriplex::dynamic
