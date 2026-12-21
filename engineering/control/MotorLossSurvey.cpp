// SPDX-License-Identifier: GPL-3.0-or-later
// Offline trim screening. No state or outputs are shared between failures.
#include "RecoveryController.hpp"
#include "CommandFeedback.hpp"
#include "FlightChecks.hpp"
#include "ThrustBounds.hpp"
#include <algorithm>
#include <cmath>

namespace opentriplex
{
namespace
{
bool admissible(const F11PilotInput& x, const F11Actuators& last) noexcept
{
    if (x.valid > 7u || !(x.valid & (x.valid - 1u)) || x.reused_feedback > 7u ||
        (x.reused_feedback & x.valid) ||
        x.brake || x.rotor.stage != F11_ROUTE_REFERENCE || !f11_bounds(&last) ||
        !valid_thrust_bounds(last, x.thrust_limits) || x.envelope.active || x.envelope.hold ||
        x.envelope.tilt_ceiling_rad != 0. || x.envelope.positive_load_g != 0. ||
        x.rotor.evidence || x.rotor.height_m != 0. || x.rotor.climb_mps != 0. ||
        x.rotor.acceleration_mps2 != 0.)
        return false;
    for (unsigned i = 0; i < 3u; ++i) {
        if (!(x.valid & (1u << i)))
            continue;
        const auto& m = x.lane[i];
        if (x.sample_frame[i] != x.frame || !pilot::usable_measurement(&m) ||
            m.unavailable || m.jammed || m.locked_surface || m.supply_lost || m.retain ||
            m.synchronize || m.measured_vertical_load || m.inhibit_unloading)
            return false;
    }
    return true;
}
} // namespace

std::optional<MotorLossSurvey> survey_motor_losses(const F11PilotInput& healthy,
                                                   const F11Actuators& previous) noexcept
{
    if (!admissible(healthy, previous))
        return std::nullopt;
    MotorLossSurvey report{};
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        auto fault = healthy;
        for (auto& m : fault.lane) {
            m.unavailable = 1u << j;
            m.feedback.thrust[j] = 0.;
        }
        RecoveryController controller;
        if (!controller.start(previous, healthy.frame))
            return std::nullopt;
        RecoveryProposal trial{};
        auto& status = report.status[j];
        status = controller.update(fault, trial, &report.diagnostics[j]);
        if (status != RecoveryStatus::Accepted)
            continue;
        if (trial.voters != healthy.valid) {
            status = RecoveryStatus::NoAgreement;
            continue;
        }
        report.accepted_mask |= 1u << j;
        report.peak_fraction = std::max(report.peak_fraction, trial.peak_fraction);
    }
    return report;
}

std::optional<ReserveTrim> find_reserve_trim(const F11PilotInput& healthy,
                                            const F11Actuators& previous) noexcept
{
    if (!admissible(healthy, previous))
        return std::nullopt;
    double total = 0.;
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        if (previous.tilt[j] != F11_HALF_PI)
            return std::nullopt;
        total += previous.thrust[j];
    }
    if (!(total > 0.))
        return std::nullopt;

    ReserveTrim best{};
    unsigned evaluated = 0u;
    // Fixed search domain for the six-station study. All three symmetric
    // pairs must remain feasible, including the lower-arm stations.
    for (unsigned outer = 15; outer <= 32; ++outer) {
        for (unsigned middle = 30; middle <= 45; ++middle) {
            const unsigned inner = 100u - outer - middle;
            if (inner > 50u)
                continue;
            const double share[] = {outer / 100., middle / 100., inner / 100.};
            auto trim = previous;
            for (unsigned j = 0; j < F11_STATIONS; ++j)
                trim.thrust[j] = .5 * total * share[j % 3u];
            if (!f11_bounds(&trim))
                continue;
            bool ok = true;
            auto projected = healthy;
            for (unsigned i = 0; i < 3u && ok; ++i) {
                if (!(healthy.valid & (1u << i)))
                    continue;
                auto& m = projected.lane[i];
                const auto delta = effort_change(m, previous, trim);
                if (!delta)
                    return std::nullopt;
                for (double change : *delta)
                    ok &= std::abs(change) <= 1.e-6;
                for (unsigned j = 0; j < F11_STATIONS; ++j) {
                    ok &= m.feedback.tilt[j] == F11_HALF_PI &&
                          (!healthy.thrust_limits.active ||
                           trim.thrust[j] <= healthy.thrust_limits.upper_n[j]);
                    m.feedback.thrust[j] = trim.thrust[j];
                }
            }
            if (!ok)
                continue;
            const auto survey = survey_motor_losses(projected, trim);
            if (!survey)
                continue;
            ++evaluated;
            if (survey->accepted_mask == 63u &&
                (!best.survey.accepted_mask || survey->peak_fraction < best.survey.peak_fraction))
                best = {{share[0], share[1], share[2]}, trim, *survey};
        }
    }
    if (!best.survey.accepted_mask)
        return std::nullopt;
    best.evaluated = evaluated;
    return best;
}
} // namespace opentriplex
