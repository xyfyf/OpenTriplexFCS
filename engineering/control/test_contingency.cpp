// SPDX-License-Identifier: GPL-3.0-or-later
#include "EmergencyCruise.hpp"
#include <cassert>
#include <cmath>

namespace
{
using namespace opentriplex;

SensorFrame frame(unsigned k)
{
    SensorFrame x{.number = k, .release_us = k * 5000u};
    for (auto& s : x.lanes) {
        s.qualified = true;
        s.frame = k;
        s.readback_time_us = s.navigation.time_us = s.air.time_us = x.release_us;
        s.navigation.velocity_mps.north = 60.;
        s.navigation.position_m.down = -45.;
        s.navigation.attitude = {std::cos(.065), 0., std::sin(.065), 0.};
        s.navigation.specific_force_mps2 = BodyAxes{0., 0., -F11_G};
        s.measured.tilt_radians.fill(F11_HALF_PI);
        s.measured.thrust_newtons.fill(740.);
        s.measured.surface_radians = {0., 0., .11, .11};
        s.air.density_kg_m3 = 1.225;
        s.air.axial_speed_mps = 60. * std::cos(.13);
        s.air.wing_support_fraction = .98;
        s.hottest_winding_c = 55.;
    }
    return x;
}

void isolation()
{
    FaultIsolation detector;
    assert(detector.start(0, 0));
    const auto last = frame(0).lanes[0].measured;
    for (unsigned k = 0; k < 8; ++k) {
        auto x = frame(k);
        // A single low readback cannot declare a failed station.
        if (k)
            x.lanes[0].measured.thrust_newtons[1] = 0.;
        if (k >= 3u)
            x.lanes[1].measured.thrust_newtons[1] = 0.;
        if (k == 4u)
            x.lanes[1].readback_time_us -= 5000u;
        const auto r = detector.inspect(x, last);
        assert(!r.confirmed_axes && r.state != IsolationState::Invalid);
    }
    auto x = frame(8);
    x.lanes[0].measured.thrust_newtons[1] = x.lanes[1].measured.thrust_newtons[1] = 0.;
    auto missing = x;
    missing.lanes[1].qualified = missing.lanes[2].qualified = false;
    assert(detector.inspect(missing, last).state == IsolationState::Invalid);
    const auto r = detector.inspect(x, last);
    assert(r.state == IsolationState::Confirmed && r.voters == 3u && r.motor_off == 2u);
    assert(detector.inspect(x, last).state == IsolationState::Invalid);
    for (unsigned k = 9; k <= 11u; ++k) {
        auto y = frame(k);
        for (auto& lane : y.lanes)
            lane.measured.thrust_newtons[3] = 0.;
        const auto evidence = detector.inspect(y, last);
        if (k == 11u)
            assert(evidence.state == IsolationState::Ambiguous && !evidence.motor_off);
        else
            assert(evidence.motor_off == 2u);
    }
}

void energy_and_epoch()
{
    auto x = frame(10);
    FaultEvidence f{.state = IsolationState::Confirmed, .frame = 10, .voters = 7u,
                    .confirmed_axes = 1u, .motor_off = 1u};
    CruiseResources power{.frame = 10, .remaining_kwh = 50., .available_kw = 650.};
    power.winding_c.fill(55.);
    DiversionPlan plan{.aircraft = {.mass_kg = 2400.}, .home = {2000., 0., 45., true},
                       .alternate = {2400., 80., 45., true}, .reserve_kwh = 8.,
                       .target_tas_mps = 60.};
    const auto last = x.lanes[0].measured;
    EmergencyCruise run;
    assert(run.start(plan, last, x.number, x.release_us));
    auto wrong = f;
    wrong.tilt_jam = 1u;
    assert(!run.step(x, wrong, power).has_trial());
    power.available_kw = 100.;
    assert(run.step(x, f, power).decision == CruiseDecision::InsufficientPower);
    power.available_kw = 650.;
    power.remaining_kwh = 8.;
    assert(run.step(x, f, power).decision == CruiseDecision::ForcedLandingRequired);
    power.remaining_kwh = 50.;
    power.winding_c[3] = NAN;
    assert(run.step(x, f, power).decision == CruiseDecision::Invalid);
    power.winding_c[3] = 110.;
    assert(run.step(x, f, power).decision == CruiseDecision::EnvelopeStop);
    power.winding_c[3] = 92.;
    x.lanes[2].navigation.time_us--;
    assert(run.step(x, f, power).decision == CruiseDecision::Invalid);
    x.lanes[2].navigation.time_us++;
    const auto r = run.step(x, f, power);
    assert(r.decision == CruiseDecision::ReturnHome && r.preview.voters == 7u);
    assert(r.derated_stations == 8u && r.bank_limit_rad == 0. && r.estimated_kwh > 0.);
    assert(!run.step(x, f, power).has_trial());
    x = frame(11);
    power.frame = f.frame = 11;
    f.motor_off = f.confirmed_axes = 2u;
    assert(!run.step(x, f, power).has_trial());
    f.motor_off = f.confirmed_axes = 1u;
    power.winding_c[3] = 55.;
    const auto next = run.step(x, f, power);
    assert(next.has_trial() && next.bank_limit_rad > 0.);
}
} // namespace

int main()
{
    isolation();
    energy_and_epoch();
}
