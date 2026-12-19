// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed readings and exact counter boundaries, independent of an airframe.
#include "EnergyProtection.hpp"
#include <cassert>
#include <cmath>
#include <limits>

namespace
{
using wing::EnergySample;
using wing::protect_energy;

constexpr EnergySample losing{.enabled = true,
                              .thrust_limited = true,
                              .tas_mps = 50.,
                              .target_mps = 52.,
                              .tas_rate_mps2 = -.8,
                              .requested_w_kg = 60.,
                              .measured_w_kg = -20.,
                              .climb_demand_mps = 1.};

void near(double observed, double expected)
{
    assert(std::abs(observed - expected) < 1.e-10);
}

void readings()
{
    OtEnergyHistory history{};
    OtEnergyProtection report{};
    assert(protect_energy(losing, history, report));
    assert(history.active && !history.held && !history.evidence && history.loss_w_kg == 0.);
    assert(protect_energy(losing, history, report));
    near(history.deficit_w_kg, 80. / 21.);
    near(history.loss_w_kg, 40. / 21.);
    assert(!history.evidence);
    assert(report.permitted_mps == 1. && !report.limiting);
    // Both filters have crossed their entry levels at observation six.
    for (unsigned n = 2; n <= 34; ++n) {
        assert(protect_energy(losing, history, report));
        assert(!history.held && !report.limiting);
        assert(history.evidence == (n < 6u ? 0u : n - 5u));
    }
    assert(history.evidence == 29u);
    assert(protect_energy(losing, history, report));
    assert(history.held && !history.evidence && report.limiting);
    near(report.permitted_mps, .99);
    for (unsigned i = 1; i < 100; ++i)
        assert(protect_energy(losing, history, report));
    near(report.permitted_mps, 0.);
    assert(report.permitted_mps >= 0. && report.history.held);
    auto descent = losing;
    descent.climb_demand_mps = -1.4;
    assert(protect_energy(descent, history, report));
    assert(report.permitted_mps == -1.4 && !report.limiting && history.held);
}

void independent_conditions()
{
    const OtEnergyHistory entering{
        .active = 1, .evidence = 29, .deficit_w_kg = 80., .loss_w_kg = 40., .ceiling_mps = 3.5};
    auto permit = [&](const EnergySample& input) {
        auto history = entering;
        OtEnergyProtection report{};
        assert(protect_energy(input, history, report));
        assert(!history.evidence && !history.held && !report.limiting);
        assert(report.permitted_mps == input.climb_demand_mps);
    };
    auto x = losing;
    x.target_mps = 48.; // deliberate slowing above target
    permit(x);
    x = losing;
    x.thrust_limited = false;
    permit(x);
    x = losing;
    x.climb_demand_mps = 0.;
    permit(x);
    x = losing;
    x.tas_rate_mps2 = .02;
    permit(x);
    x = losing;
    x.requested_w_kg = x.measured_w_kg;
    permit(x);
    x = losing;
    x.fresh = true;
    permit(x);

    // An outlier is clipped before it can bias the recovery clock.
    OtEnergyHistory h{.active = 1u, .ceiling_mps = 3.5};
    OtEnergyProtection r{};
    x = losing;
    x.requested_w_kg = 20000.;
    x.tas_rate_mps2 = -8.;
    assert(protect_energy(x, h, r));
    near(h.deficit_w_kg, 120. / 21.);
    near(h.loss_w_kg, 120. / 21.);
    assert(!h.evidence);
}

void release()
{
    OtEnergyHistory h{.active = 1u, .held = 1u, .ceiling_mps = .25};
    OtEnergyProtection r{};
    auto x = losing;
    x.tas_rate_mps2 = 0.;
    x.thrust_limited = false;
    x.target_mps = 50.25; // inside entry, outside recovery
    assert(protect_energy(x, h, r));
    assert(h.held && !h.recovery);
    near(r.permitted_mps, .24);
    x.target_mps = 50.125;
    for (unsigned i = 1; i <= 99; ++i) {
        assert(protect_energy(x, h, r));
        assert(h.held && h.recovery == i);
        near(r.permitted_mps, .24);
    }
    assert(protect_energy(x, h, r));
    assert(h.held && h.recovery == 100);
    near(r.permitted_mps, .24375);

    // A serial gap is no evidence of recovery, even at the last step.
    x.fresh = true;
    assert(protect_energy(x, h, r));
    assert(h.held && !h.recovery && !h.evidence);
    near(h.deficit_w_kg, 0.);
    near(r.permitted_mps, .24375);
    x.fresh = false;
    x.thrust_limited = true;
    assert(protect_energy(x, h, r));
    assert(h.held && !h.recovery);
    near(r.permitted_mps, .23375);
    x.requested_w_kg = x.measured_w_kg;
    x.climb_demand_mps = .24;
    for (unsigned i = 1; i <= 100; ++i)
        assert(protect_energy(x, h, r));
    assert(h.held && h.recovery == 100);
    near(r.permitted_mps, .2375);
    assert(protect_energy(x, h, r));
    assert(!h.held && !h.recovery && !r.limiting && r.permitted_mps == x.climb_demand_mps);

    h = {.active = 1, .held = 1, .ceiling_mps = 0.};
    x.enabled = false;
    assert(protect_energy(x, h, r));
    assert(!h.active && !h.held && !r.limiting && r.permitted_mps == x.climb_demand_mps);
    assert(wing::valid_energy_report(r));
}

void rejected_inputs()
{
    OtEnergyHistory h{.active = 1u, .held = 1u, .ceiling_mps = .25};
    OtEnergyProtection r{};
    assert(protect_energy(losing, h, r));
    const auto reject = [&](const EnergySample& invalid) {
        assert(!protect_energy(invalid, h, r));
        assert(h.held && !h.evidence && !h.recovery && r.limiting);
        near(h.ceiling_mps, .24);
        near(r.permitted_mps, .24);
        near(h.deficit_w_kg, 80. / 21.);
        assert(wing::valid_energy_report(r));
    };
    auto x = losing;
    x.measured_w_kg = std::numeric_limits<double>::quiet_NaN();
    reject(x);
    x.enabled = false;
    reject(x);
    x = losing;
    x.tas_rate_mps2 = -8.01;
    reject(x);
    x = losing;
    x.target_mps = 77.01;
    reject(x);
    x = losing;
    x.climb_demand_mps = 3.51;
    reject(x);
    h.evidence = 1;
    assert(!protect_energy(losing, h, r));
    assert(h.evidence == 1 && h.held && wing::valid_energy_report(r));
    auto changed = r;
    changed.permitted_mps = -1.;
    assert(!wing::valid_energy_report(changed));
    changed = r;
    changed.history.recovery = 101;
    assert(!wing::valid_energy_report(changed));
    changed = r;
    changed.limiting = 0u;
    assert(!wing::valid_energy_report(changed));
}
} // namespace

int main()
{
    readings();
    independent_conditions();
    release();
    rejected_inputs();
}
