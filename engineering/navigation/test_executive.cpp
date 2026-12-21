// SPDX-License-Identifier: GPL-3.0-or-later
#include "FlightExecutive.hpp"
#include "test_fixtures.hpp"
#include <limits>

using namespace fixtures;

namespace
{
ExecutiveConfig configuration(std::uint32_t epoch = 1, FrameNumber first = 0,
                              Microseconds release = step)
{
    ExecutiveConfig config{.epoch = epoch, .first_frame = first, .first_release_us = release};
    config.power.zones.fill({.continuous_kw = 400.,
                             .peak_kw = 600.,
                             .capacity_kj = 20.,
                             .initial_credit_kj = 10.,
                             .recharge_fraction = .5});
    return config;
}

ReleasePermit permit(ReleaseTicket ticket, Microseconds nominal = step)
{
    return {.ticket = ticket,
            .issued_us = nominal + FlightExecutive::opens_us,
            .authorized = true,
            .permitted_lanes = 7,
            .supply = {.available_kw = {600., 600., 600., 600.},
                       .powered_mask = 15,
                       .axial_speed_upper_mps = 5.}};
}

void initialize(FlightExecutive& executive, ExecutiveConfig config = configuration())
{
    Alignments initial{};
    initial.fill(alignment(config.first_release_us - step));
    assert(executive.align(initial));
    assert(executive.start(config, aircraft, plan(), hover()) == Activation::Ready);
    assert(executive.phase() == ExecutivePhase::Collecting);
}

void lifecycle()
{
    static FlightExecutive executive;
    assert(executive.prepare(frame(0, step)).status == ReleaseStatus::Inactive);
    assert(executive.start(configuration(), aircraft, plan(), hover()) == Activation::NotAligned);
    Alignments initial{};
    initial.fill(alignment());
    assert(executive.align(initial));
    assert(executive.start(configuration(0), aircraft, plan(), hover()) ==
           Activation::InvalidEpoch);
    auto bad = configuration();
    bad.power = {};
    assert(executive.start(bad, aircraft, plan(), hover()) == Activation::InvalidPower);
    bad = configuration();
    bad.tracking.confirmation_samples = 0;
    assert(executive.start(bad, aircraft, plan(), hover()) == Activation::InvalidMonitor);
    assert(executive.start(configuration(), aircraft, {}, hover()) ==
           Activation::ControllerRejected);
    LaneReports reports{};
    assert(executive.prime(step, frame(0, step).lanes, reports));
    auto config = configuration(7, 1, 2 * step);
    assert(executive.start(config, aircraft, plan(), hover()) == Activation::Ready);
    assert(!executive.prime(step, frame(0, step).lanes, reports));
    assert(!executive.align(initial));
    assert(executive.prepare(frame(1, 2 * step)).ready());
    executive.stop();
    assert(!executive.estimate(0) && executive.phase() == ExecutivePhase::Idle);
    assert(executive.align(initial));
    assert(executive.start(config, aircraft, plan(), hover()) == Activation::InvalidEpoch);
    assert(executive.start(configuration(6), aircraft, plan(), hover()) ==
           Activation::InvalidEpoch);
    initialize(executive, configuration(8));
    assert(executive.expected_frame() == 0);
}

void require_cruise_review()
{
    static FlightExecutive executive;
    Alignments initial{};
    initial.fill(alignment());
    assert(executive.align(initial));
    auto config = configuration();
    config.cruise = CruiseConditions{.wind_mps = {.north = 12.}, .density_kg_m3 = 1.225};
    assert(executive.start(config, aircraft, plan(), hover()) == Activation::CruiseRestricted);
    assert(executive.cruise_review().legs[0].has(CruiseLimit::LowLift));
    assert(executive.phase() == ExecutivePhase::Aligned);
    config.cruise->wind_mps = {};
    assert(executive.start(config, aircraft, plan(), hover()) == Activation::Ready);
    assert(executive.cruise_review().accepted());
    executive.stop();
    assert(executive.cruise_review().status == ReviewStatus::NotRequested);
}

void staged_commit()
{
    static FlightExecutive executive;
    initialize(executive);
    assert(executive.prepare(frame(1, step)).status == ReleaseStatus::WrongFrame);
    assert(executive.prepare(frame(0, step + 1001)).status == ReleaseStatus::OutsideSampleWindow);
    auto prepared = executive.prepare(frame(0, step));
    assert(prepared.ready() && prepared.computer.ready_mask == 7 &&
           prepared.tracking.usable_lanes == 7);
    assert(executive.prepare(frame(0, step)).status == ReleaseStatus::Pending);
    assert(!executive.realign(0, alignment()));
    assert(executive.expected_frame() == 0 && executive.estimate(0)->now == 0);
    const auto credit = executive.credit_kj();
    auto grant = permit(prepared.ticket);
    Publication output{.time_us = 87};
    assert(executive.publish(grant, step + 3199, output).status == ReleaseStatus::TooEarly);
    grant.ticket.epoch++;
    assert(executive.publish(grant, step + 3200, output).status == ReleaseStatus::WrongTicket);
    grant = permit(prepared.ticket);
    grant.issued_us = step + 3301;
    assert(executive.publish(grant, step + 3300, output).status == ReleaseStatus::PermitTime);
    grant = permit(prepared.ticket);
    assert(executive.publish(grant, step + 3401, output).status == ReleaseStatus::PermitTime);
    assert(output.time_us == 87 && executive.credit_kj() == credit &&
           executive.expected_frame() == 0);
    grant.issued_us = step + 3300;
    const auto result = executive.publish(grant, step + 3499, output);
    assert(result.published() && result.power.allowed());
    assert(output.ticket == prepared.ticket && output.time_us == step + 3499);
    assert(output.flight.voting_mask == 7 && output.flight.frame == 0);
    assert(executive.credit_kj() == result.power.credit_kj && executive.credit_kj() != credit);
    assert(executive.expected_frame() == 1 && executive.estimate(0)->now == step);
    assert(executive.publish(grant, step + 3499, output).status == ReleaseStatus::Collecting);
    auto next = executive.prepare(frame(1, 2 * step));
    assert(next.ready());
    assert(executive.publish(grant, 2 * step + 3200, output).status == ReleaseStatus::WrongTicket);
    assert(output.flight.frame == 0 && executive.estimate(0)->now == step);
    assert(executive.publish(permit(next.ticket, 2 * step), 2 * step + 3200, output).published());
    assert(executive.estimate(0)->now == 2 * step && output.flight.frame == 1);
}

void readback_pair_hold()
{
    static FlightExecutive executive;
    initialize(executive);
    Publication out{};
    for (unsigned k = 0u; k < 3u; ++k) {
        const auto now = (k + 1u) * step;
        auto sample = frame(k, now);
        if (k == 1u)
            for (unsigned i = 1u; i < 3u; ++i)
                sample.lanes[i].feedback.time_us = step;
        const auto next = executive.prepare(sample);
        assert(next.ready());
        assert(executive.publish(permit(next.ticket, now), now + 3300u, out).published());
        assert(out.flight.voting_mask == 7u);
        assert(out.flight.fresh_readback_mask == (k == 1u ? 1u : 7u));
        assert(bool(out.flight.protection_flags & OT_READBACK_HOLD) == (k == 1u));
        assert(!(out.flight.protection_flags & OT_TRANSFER_PAUSED));
    }
}

void envelope_release()
{
    static FlightExecutive executive;
    Alignments initial{};
    initial.fill(alignment());
    assert(executive.align(initial));
    auto route = plan();
    route.envelope = example_envelope;
    assert(executive.start(configuration(), aircraft, route, hover()) == Activation::Ready);
    auto sample = frame(0, step);
    for (auto& lane : sample.lanes)
        lane.feedback.hottest_winding_c = 40.;
    sample.lanes[1].feedback.hottest_winding_c = 95.;
    const auto prepared = executive.prepare(sample);
    assert(prepared.ready() && prepared.computer.control.envelope.hold());
    Publication output{};
    assert(executive.publish(permit(prepared.ticket), step + 3200u, output).published());
    assert(output.flight.envelope.limiting_lanes == 2u && output.flight.envelope.hold());
    sample = frame(1, 2 * step);
    for (auto& lane : sample.lanes)
        lane.feedback.hottest_winding_c = 110.;
    const auto refused = executive.prepare(sample);
    assert(refused.status == ReleaseStatus::ControlRefused && executive.expected_frame() == 1u);
    assert(refused.computer.control.envelope.reasons & ThermalTrip);
}

void staggered_feedback()
{
    static FlightExecutive executive;
    initialize(executive);
    Publication out{};
    for (unsigned k = 0; k < 9u; ++k) {
        const auto now = (k + 1u) * step;
        auto sample = frame(k, now);
        sample.lanes[2].feedback.qualified = false;
        if (k)
            sample.lanes[k % 2u].feedback.time_us = now - step;
        const auto next = executive.prepare(sample);
        assert(next.ready());
        const auto result = executive.publish(permit(next.ticket, now), now + 3300u, out);
        assert(result.published() && out.flight.voting_mask == 3u);
        assert(out.flight.fresh_readback_mask == (k == 0u ? 3u : k % 2u ? 1u : 2u));
        assert(out.flight.carried_readback_mask == (k && !(k % 2u) ? 1u : 0u));
        assert(bool(out.flight.protection_flags & OT_READBACK_HOLD) == bool(k % 2u));
    }
}

void airborne_hold()
{
    static FlightExecutive executive;
    Alignments initial{};
    initial.fill(alignment());
    assert(executive.align(initial));
    auto route = plan();
    route.waypoints[0].height_m = 18.;
    route.rotor.departure = HoverDeparture{.initial_height_m = 12.};
    assert(executive.start(configuration(), aircraft, route, hover()) == Activation::Ready);
    auto observation = frame(0, step);
    observation.rotor = {.action = RotorAction::Depart};
    const auto prepared = executive.prepare(observation);
    assert(prepared.ready() && prepared.computer.control.rotor.has(RotorReason::RenewDeparture));
    Publication output{};
    assert(executive.publish(permit(prepared.ticket), step + 3200u, output).published());
    assert(output.flight.mode == OT_ROTOR && output.flight.target_height_m == 12.);
    assert(output.flight.rotor.phase == RotorPhase::DepartureHold);
    assert(output.flight.target_ground_speed_mps == 0.);
}

void rejection_is_atomic()
{
    static FlightExecutive executive;
    unsigned epoch = 0;
    for (auto cause : {ReleaseStatus::PermissionDenied, ReleaseStatus::PermissionDenied,
                       ReleaseStatus::PowerRefused, ReleaseStatus::Deadline}) {
        initialize(executive, configuration(++epoch));
        auto prepared = executive.prepare(frame(0, step));
        assert(prepared.ready());
        auto grant = permit(prepared.ticket);
        auto now = step + 3300;
        if (epoch == 1)
            grant.authorized = false;
        if (epoch == 2)
            grant.permitted_lanes = 3;
        if (cause == ReleaseStatus::PowerRefused)
            grant.supply.available_kw[1] = 1.;
        if (cause == ReleaseStatus::Deadline)
            now = step + FlightExecutive::closes_us;
        Publication output{.time_us = 71};
        const auto credit = executive.credit_kj();
        const auto rejected = executive.publish(grant, now, output);
        assert(rejected.status == cause && executive.fault() == cause);
        if (cause == ReleaseStatus::PowerRefused)
            assert(rejected.power.status == PowerStatus::InstantaneousLimit &&
                   rejected.power.limited_zones == 2);
        assert(executive.phase() == ExecutivePhase::Inhibited);
        assert(executive.publish(permit(prepared.ticket), now, output).status ==
               ReleaseStatus::Inhibited);
        assert(executive.prepare(frame(0, step)).status == ReleaseStatus::Inhibited);
        assert(output.time_us == 71 && executive.expected_frame() == 0 &&
               executive.credit_kj() == credit);
        for (unsigned i = 0; i < lane_count; ++i)
            assert(executive.estimate(i)->now == 0);
        executive.stop();
    }
    initialize(executive, configuration(++epoch));
    assert(executive.check_deadline(step + 3499) == ReleaseStatus::Collecting);
    assert(executive.check_deadline(step + 3500) == ReleaseStatus::Deadline);
}

void feedback_and_navigation()
{
    static FlightExecutive executive;
    initialize(executive);
    auto sample = frame(0, step);
    sample.lanes[1].feedback.measured.surface_radians[2] = .2;
    auto first = executive.prepare(sample);
    assert(first.ready() && first.tracking.disagreement_lanes == 2 &&
           first.computer.ready_mask == 5);
    auto grant = permit(first.ticket);
    grant.permitted_lanes = 5;
    Publication output{};
    assert(executive.publish(grant, step + 3300, output).published());
    assert(output.flight.voting_mask == 5 && executive.estimate(1)->now == step);
    sample = frame(1, 2 * step);
    sample.lanes[1].feedback.qualified = sample.lanes[2].feedback.qualified = false;
    assert(executive.prepare(sample).status == ReleaseStatus::NoTrackingAgreement);
    assert(executive.expected_frame() == 1 && executive.estimate(0)->now == step);
    executive.stop();
    initialize(executive, configuration(2));
    sample = frame(0, step);
    sample.lanes[1].sensors.imu.reset();
    sample.lanes[2].sensors.imu.reset();
    assert(executive.prepare(sample).status == ReleaseStatus::ControlRefused);
    assert(executive.expected_frame() == 0 && executive.estimate(0)->now == 0);
}

void time_integrity()
{
    static FlightExecutive executive;
    initialize(executive);
    auto pending = executive.prepare(frame(0, step));
    assert(pending.ready());
    Publication output{.time_us = 42};
    assert(executive.check_deadline(step + 3350) == ReleaseStatus::Pending);
    auto reversed = executive.publish(permit(pending.ticket), step + 3300, output);
    assert(reversed.status == ReleaseStatus::ClockReversed && output.time_us == 42);
    executive.stop();
    for (unsigned epoch : {2u, 3u}) {
        initialize(executive, configuration(epoch));
        auto sample = frame(0, step);
        // At prepare both inputs are valid. At publish one is 1 us too old.
        sample.lanes[0].feedback.time_us -= 6700;
        sample.lanes[1].feedback.time_us -= epoch == 2 ? 6701 : 6700;
        pending = executive.prepare(sample);
        assert(pending.ready() && pending.computer.ready_mask == 7);
        auto result = executive.publish(permit(pending.ticket), step + 3300, output);
        if (epoch == 2) {
            assert(result.status == ReleaseStatus::StaleData && result.expired_lanes == 2);
            assert(executive.estimate(0)->now == 0 && output.time_us == 42);
        } else {
            assert(result.published() && output.time_us == step + 3300);
        }
        executive.stop();
    }
}

void wrap_and_jitter()
{
    static FlightExecutive executive;
    constexpr auto last = std::numeric_limits<FrameNumber>::max();
    constexpr Microseconds release = last - 1999u;
    initialize(executive, configuration(last, last, release));
    auto sample = frame(last, release);
    auto prepared = executive.prepare(sample);
    assert(prepared.ready());
    Publication output{};
    assert(
        executive.publish(permit(prepared.ticket, release), release + 3400u, output).published());
    assert(output.time_us == 1400u && output.flight.frame == last &&
           executive.expected_frame() == 0);
    executive.stop();
    for (unsigned epoch : {1u, 2u}) {
        initialize(executive, configuration(epoch));
        const auto observation = epoch == 1 ? step + 1000 : step - 1000;
        prepared = executive.prepare(frame(0, observation));
        assert(prepared.ready());
        // Neither edge of the sample window shifts the publication window.
        assert(executive.publish(permit(prepared.ticket), step + 3200, output).published());
        assert(executive.estimate(0)->now == observation);
        executive.stop();
    }
}
} // namespace

int main()
{
    lifecycle();
    require_cruise_review();
    staged_commit();
    readback_pair_hold();
    staggered_feedback();
    envelope_release();
    airborne_hold();
    rejection_is_atomic();
    feedback_and_navigation();
    time_integrity();
    wrap_and_jitter();
}
