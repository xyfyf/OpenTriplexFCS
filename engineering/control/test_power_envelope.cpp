// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed force and airspeed inputs. No integration or simulated aircraft.
#include "PowerEnvelope.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

namespace
{
using namespace opentriplex;
constexpr double g = 9.80665;
constexpr PowerEnvelopeInput cruise{.mass_kg = 2400.,
                                    .density_kg_m3 = 1.225,
                                    .tas_mps = 60.,
                                    .minimum_air_force_n = 3000.,
                                    .maximum_air_force_n = 5500.};

void near(double actual, double expected, double tolerance = 1.e-8)
{
    assert(std::abs(actual - expected) <= tolerance);
}

PowerEnvelope checked(const PowerEnvelopeInput& x)
{
    const auto y = power_envelope(x);
    assert(y && y->lift_available);
    assert(y->minimum_level_accel_mps2 <= y->maximum_level_accel_mps2);
    assert(y->minimum_climb_mps <= y->maximum_climb_mps);
    assert(y->minimum_excess_w <= y->maximum_excess_w);
    assert(y->level_possible + y->descent_required + y->climb_required == 1);
    const double weight = x.mass_kg * g;
    near(y->minimum_excess_w, y->kinetic_w + weight * y->minimum_climb_mps);
    near(y->maximum_excess_w, y->kinetic_w + weight * y->maximum_climb_mps);
    near(y->minimum_excess_w, x.mass_kg * x.tas_mps * y->minimum_level_accel_mps2);
    near(y->maximum_excess_w, x.mass_kg * x.tas_mps * y->maximum_level_accel_mps2);
    return *y;
}

void level_and_bank()
{
    auto x = cruise;
    x.tas_mps = 70.;
    x.axial_fraction = .94;
    const double axial = x.tas_mps * x.axial_fraction;
    const double pressure = .5 * x.density_kg_m3 * axial * axial;
    for (double bank : {0., -.7, .7}) {
        x.bank_rad = bank;
        const auto y = checked(x);
        const double lift = x.mass_kg * g / std::cos(bank);
        // Independent force form D = q(S*CD0 + body area) + k L^2/(q S).
        const double drag = pressure * (14. * .04 + .95) + .065 * lift * lift / (pressure * 14.);
        near(y.required_cl * pressure * 14., lift);
        near(y.lift_ratio, pressure * 14. * 1.08 / lift);
        near(y.drag_n, drag);
        near(y.kinetic_w, 0.);
        near(y.maximum_climb_mps, (x.maximum_air_force_n - drag) * x.tas_mps / (x.mass_kg * g));
    }
}

void lift_boundary()
{
    auto x = cruise;
    x.tas_mps = 58.;
    assert(checked(x).level_possible);
    x.bank_rad = .7;
    x.maximum_air_force_n = 42000.;
    const auto low = power_envelope(x);
    assert(low && !low->lift_available && low->lift_ratio < 1.08);
    assert(low->minimum_tas_mps > x.tas_mps && !low->level_possible);
    assert(!low->climb_required && !low->descent_required && low->maximum_excess_w == 0.);
    x.tas_mps = low->minimum_tas_mps;
    const auto exact = checked(x);
    near(exact.lift_ratio, 1.08);
    near(exact.required_cl, 1.);
    x.tas_mps = std::nextafter(low->minimum_tas_mps, 0.);
    const auto below = power_envelope(x);
    assert(below && !below->lift_available);
    x.tas_mps = 70.;
    x.axial_fraction = .7;
    const auto oblique = power_envelope(x);
    assert(oblique && !oblique->lift_available);
    near(oblique->minimum_tas_mps * x.axial_fraction, low->minimum_tas_mps);
}

void fixed_tas_rate()
{
    const auto base = checked(cruise);
    assert(base.level_possible && base.minimum_climb_mps < 0. && base.maximum_climb_mps > 0.);
    for (double rate : {-.8, .8}) {
        auto x = cruise;
        x.tas_rate_mps2 = rate;
        const auto y = checked(x);
        near(y.drag_n, base.drag_n);
        near(y.kinetic_w, x.mass_kg * x.tas_mps * rate);
        near(y.minimum_climb_mps, base.minimum_climb_mps - x.tas_mps * rate / g);
        near(y.maximum_climb_mps, base.maximum_climb_mps - x.tas_mps * rate / g);
        assert(y.descent_required == (rate > 0.));
        assert(y.climb_required == (rate < 0.));

        // Singleton thrust at exact trim, then one representable value
        // on either side. No arbitrary margin can invert a signed limit.
        const double trim = base.drag_n + x.mass_kg * rate;
        x.minimum_air_force_n = x.maximum_air_force_n = trim;
        const auto level = checked(x);
        assert(level.level_possible && level.minimum_climb_mps == 0. &&
               level.maximum_climb_mps == 0.);
        near(level.minimum_level_accel_mps2, rate);
        x.minimum_air_force_n = x.maximum_air_force_n = std::nextafter(trim, 0.);
        assert(checked(x).descent_required);
        x.minimum_air_force_n = x.maximum_air_force_n = std::nextafter(trim, 42000.);
        assert(checked(x).climb_required);
    }

    auto x = cruise;
    x.minimum_air_force_n = -150.;
    x.maximum_air_force_n = 3900.;
    const auto deficient = checked(x);
    assert(deficient.descent_required && deficient.maximum_level_accel_mps2 < 0.);
    x.minimum_air_force_n = 5000.;
    x.maximum_air_force_n = 5500.;
    const auto excess = checked(x);
    assert(excess.climb_required && excess.minimum_level_accel_mps2 > 0.);
}

void air_path_projection()
{
    // Ground velocity (56,0,-2), wind (0,-21,2) and propulsion force
    // (4400,1000,-800), all in NED. Air climb is 4 m/s, ground climb 2.
    auto x = cruise;
    x.tas_mps = std::sqrt(56. * 56. + 21. * 21. + 4. * 4.);
    x.axial_fraction = 56. / x.tas_mps;
    const double watts = 4400. * 56. + 1000. * 21. + 800. * 4.;
    x.minimum_air_force_n = x.maximum_air_force_n = watts / x.tas_mps;
    const auto y = checked(x);
    near(y.maximum_excess_w + y.drag_n * x.tas_mps, watts);
    assert(std::abs(watts - 4400. * x.tas_mps) > 1000.);
    // Same axial speed, different TAS. Only the aerodynamic pressure
    // and trim drag agree. Mechanical work uses the full air velocity.
    x.tas_mps = 56.;
    x.axial_fraction = 1.;
    const auto head_on = checked(x);
    near(head_on.drag_n, y.drag_n);
    near(head_on.lift_ratio, y.lift_ratio);
    assert(head_on.maximum_excess_w != y.maximum_excess_w);
}

void domain()
{
    PowerEnvelopeInput edge{1600., .7, 1., -.7, -42000., 42000., -8., .7};
    const auto low = power_envelope(edge);
    assert(low && !low->lift_available && std::isfinite(low->required_cl));
    edge = {3000., 1.5, 180., .7, -42000., 42000., 8., 1.};
    checked(edge);
    using Field = double PowerEnvelopeInput::*;
    const auto reject = [](Field field, double value) {
        auto x = cruise;
        x.*field = value;
        assert(!power_envelope(x));
    };
    for (const Field field :
         {&PowerEnvelopeInput::mass_kg, &PowerEnvelopeInput::density_kg_m3,
          &PowerEnvelopeInput::tas_mps, &PowerEnvelopeInput::bank_rad,
          &PowerEnvelopeInput::minimum_air_force_n, &PowerEnvelopeInput::maximum_air_force_n,
          &PowerEnvelopeInput::tas_rate_mps2, &PowerEnvelopeInput::axial_fraction}) {
        reject(field, std::numeric_limits<double>::quiet_NaN());
        reject(field, std::numeric_limits<double>::infinity());
        reject(field, -std::numeric_limits<double>::infinity());
    }
    reject(&PowerEnvelopeInput::mass_kg, 1599.);
    reject(&PowerEnvelopeInput::mass_kg, 3001.);
    reject(&PowerEnvelopeInput::density_kg_m3, .69);
    reject(&PowerEnvelopeInput::density_kg_m3, 1.51);
    reject(&PowerEnvelopeInput::tas_mps, 0.);
    reject(&PowerEnvelopeInput::tas_mps, 181.);
    reject(&PowerEnvelopeInput::bank_rad, -.701);
    reject(&PowerEnvelopeInput::bank_rad, .701);
    reject(&PowerEnvelopeInput::axial_fraction, .699);
    reject(&PowerEnvelopeInput::axial_fraction, 1.001);
    reject(&PowerEnvelopeInput::minimum_air_force_n, -42001.);
    reject(&PowerEnvelopeInput::maximum_air_force_n, 42001.);
    reject(&PowerEnvelopeInput::minimum_air_force_n, 5501.);
    reject(&PowerEnvelopeInput::tas_rate_mps2, 8.001);
    reject(&PowerEnvelopeInput::tas_rate_mps2, -8.001);
}
} // namespace

int main()
{
    level_and_bank();
    lift_boundary();
    fixed_tas_rate();
    air_path_projection();
    domain();
}
