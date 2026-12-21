// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed inputs, no vehicle dynamics. The search is outside the control loop.
#include <FlightController.hpp>
#include <RecoveryController.hpp>
#include <DynamicRecovery.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace
{
using namespace opentriplex;

F11PilotInput observation(const Actuators& last, double pitch, unsigned frame)
{
    F11PilotInput x{.frame = frame, .valid = 7u};
    for (unsigned i = 0; i < lane_count; ++i) {
        x.sample_frame[i] = frame;
        auto& m = x.lane[i];
        m.mass = 2400.;
        m.density = 1.225;
        m.winding = .5;
        m.nav.p[2] = -12.;
        m.nav.q[0] = std::cos(pitch / 2.);
        m.nav.q[2] = std::sin(pitch / 2.);
        m.nav.v[0] = 60.;
        m.speed = 60. * std::cos(pitch);
        m.wing_fraction = .98;
        for (unsigned j = 0; j < F11_STATIONS; ++j) {
            m.feedback.thrust[j] = last.thrust_newtons[j];
            m.feedback.tilt[j] = last.tilt_radians[j];
        }
        for (unsigned j = 0; j < F11_SURFACES; ++j)
            m.feedback.surface[j] = last.surface_radians[j];
    }
    return x;
}

// Replay the actual captured fallback demand with the aircraft frozen.
// Zero thrust at detection matches the original abrupt-loss experiment.
bool replay(const F11PilotInput& start, const MotorLossSurvey& survey, unsigned motor,
            double surface_tau, PitchStrategy strategy = PitchStrategy::AnticipateTravel)
{
    DynamicRecovery experiment;
    if (!experiment.start(Configuration::TiltSix, start.lane[0].feedback, start.frame,
                          {.surface_tau = surface_tau}, strategy))
        return false;
    RecoveryFrame x{.frame = start.frame};
    const auto& d = survey.diagnostics[motor];
    if (d.solved_lanes != 7u)
        return false;
    for (unsigned i = 0; i < lane_count; ++i) {
        auto& s = x.lane[i];
        s.sense = start.lane[i];
        s.sense.unavailable = 1u << motor;
        s.sense.feedback.thrust[motor] = 0.;
        s.fresh = true;
        const auto& a = d.demand[i];
        s.demand = {a[0], 0., a[1], a[2], a[3]};
    }
    unsigned last_transient = 0u;
    double first = 0., opposite = 0., final_error = 0., relief = 0.;
    for (unsigned k = 1; k <= 120u; ++k) {
        RecoveryPreview p{};
        for (auto& s : x.lane)
            s.frame = x.frame;
        const auto status = experiment.step(x, p);
        if (status == PreviewStatus::Transient)
            last_transient = k;
        else if (status != PreviewStatus::Settled)
            return false;
        if (p.voters != 7u || p.trial.thrust[motor] != 0.)
            return false;
        const auto& r = p.reviews[p.selected];
        final_error = std::abs(r.predicted_error.pitch_nm);
        if (k == 1u)
            first = r.predicted_error.pitch_nm;
        opposite = std::max(opposite, -std::copysign(1., first) * r.predicted_error.pitch_nm);
        relief = std::max(relief, p.pitch_relief_nm);
        for (auto& s : x.lane)
            s.sense.feedback = p.predicted;
        ++x.frame;
    }
    const bool brake = strategy == PitchStrategy::AnticipateTravel;
    std::printf("  dynamic motor=%u tau=%.3f brake=%d transient_through=%u "
                "pitch(first/opposite_peak/abs_end)=%.2f/%.2f/%.2f Nm best_relief=%.2f Nm\n",
                motor, surface_tau, brake, last_transient, first, opposite, final_error, relief);
    if (motor == 0u && surface_tau == .05 && survey.accepted_mask == 0u) {
        if (!(first < -1200. && (brake ? opposite < 10. : opposite > 150.)))
            return false;
    }
    return last_transient <= 30u && final_error < 1.;
}

bool run(double pitch, double tail, bool use_split, unsigned expected)
{
    Actuators last{};
    last.thrust_newtons.fill(740.);
    last.tilt_radians.fill(F11_HALF_PI);
    last.surface_radians = {0., 0., tail, tail};
    const auto start = observation(last, pitch, 0u);
    const auto original = survey_motor_losses(start, start.lane[0].feedback);
    const auto trim = find_reserve_trim(start, start.lane[0].feedback);
    if (!original || original->accepted_mask != 54u || !trim)
        return false;

    FlightPlan plan{.count = 2, .cruise_ground_speed_mps = 60., .entry = Entry::Cruise};
    plan.waypoints[0].height_m = 12.;
    plan.waypoints[1] = {4500., 0., 12.};
    plan.envelope = example_envelope;
    if (use_split)
        plan.cruise_split = trim->split;
    FlightController controller;
    if (controller.start({.mass_kg = 2400.}, plan, last, 0u, 0u) != StartStatus::Ready)
        return false;

    std::printf("pitch=%.3f rad  mode=%s  before=0x%02x  projected=0x%02x  proposed=%.2f/%.2f/%.2f\n",
                pitch, use_split ? "reserve" : "default", original->accepted_mask, trim->survey.accepted_mask,
                trim->split.outer, trim->split.middle, trim->split.inner);
    // Assume perfect one-tick actuator tracking. The aircraft state stays
    // fixed, so a pitch error can keep moving the tail through the PID.
    for (unsigned k = 0; k <= 300u; ++k) {
        SensorFrame f{.number = k, .release_us = k * FlightController::period_us};
        for (auto& s : f.lanes) {
            s.qualified = true;
            s.frame = k;
            s.navigation.time_us = s.air.time_us = s.readback_time_us = f.release_us;
            s.navigation.position_m.down = -12.;
            s.navigation.velocity_mps.north = 60.;
            s.navigation.attitude = {std::cos(pitch / 2.), 0., std::sin(pitch / 2.), 0.};
            s.navigation.specific_force_mps2 = BodyAxes{0., 0., -F11_G};
            s.air.axial_speed_mps = 60. * std::cos(pitch);
            s.air.density_kg_m3 = 1.225;
            s.air.wing_support_fraction = .98;
            s.measured = last;
            s.hottest_winding_c = 41.;
        }
        FlightOutput out{};
        if (!controller.update(f, out).accepted() || !out.envelope.allowed() ||
            !out.command.follows(last, out.mode) || out.voting_mask != 7u)
            return false;
        last = out.command;
    }
    // Reassess the actual output, including the newly issued tail positions.
    const auto observed = observation(last, pitch, 301u);
    const auto actual = survey_motor_losses(observed, observed.lane[0].feedback);
    if (!actual)
        return false;
    std::printf("after=0x%02x  one side=%.1f/%.1f/%.1f N  tail=%.5f rad\n",
                actual->accepted_mask, last.thrust_newtons[0], last.thrust_newtons[1],
                last.thrust_newtons[2], last.surface_radians[2]);
    for (unsigned j = 0; j < F11_STATIONS; ++j) {
        const auto& d = actual->diagnostics[j];
        const auto& e = d.worst_abs_residual;
        std::printf("  motor %u  %s  limits=0x%x  residuals=%.1f N / %.1f %.1f %.1f Nm\n",
                    j, actual->accepted_mask & (1u << j) ? "candidate" : "refused",
                    d.limited_axes, e[0], e[1], e[2], e[3]);
    }
    if (use_split && expected == 0u &&
        !replay(observed, *actual, 0u, .05, PitchStrategy::Immediate))
        return false;
    if (use_split)
        for (unsigned j = 0; j < F11_STATIONS; ++j)
            if (!replay(observed, *actual, j, .05) || !replay(observed, *actual, j, .1))
                return false;
    return actual->accepted_mask == expected;
}
} // namespace

int main()
{
    // Second pitch starts at the tail trim of the local linear model.
    constexpr double second_tail = .38 * .134 / .44;
    return run(.130, .11, false, 0u) && run(.130, .11, true, 0u) &&
           run(.134, second_tail, false, 54u) && run(.134, second_tail, true, 63u) ? 0 : 1;
}
