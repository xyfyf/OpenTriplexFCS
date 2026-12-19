// SPDX-License-Identifier: GPL-3.0-or-later
#include "AirDataComputer.hpp"
#include "FlightController.hpp"
#include <cassert>
#include <cmath>

using namespace opentriplex;
namespace
{
constexpr Pressure static_air{.pa = 101325.f, .temp_c = 42.f, .us = 5000u};
constexpr OutsideAirTemperature ambient{.time_us = 0u, .celsius = 15.};

void pressure_reduction()
{
    // Construct impact pressure from an independent forward equation at M=0.2.
    const auto impact = static_cast<float>(101325. * (std::pow(1.008, 3.5) - 1.));
    Pressure probe{.pa = impact, .temp_c = 35.f, .us = 20000u};
    const auto air = AirDataComputer::from_static(probe, static_air, ambient);
    assert(air.status == PitotStatus::Corrected && air.accepted());
    assert(std::abs(air.reading.density_kg_m3 - 1.225) < 1.e-6);
    assert(std::abs(air.mach - .2) < 1.e-7);
    assert(std::abs(air.sound_speed_mps - 340.294) < .001);
    assert(std::abs(air.axial_speed_mps - .2 * 340.294) < .001);
    assert(std::abs(air.equivalent_speed_mps - air.axial_speed_mps) < .001);
    assert(std::abs(air.reading.differential.pa - 2837.1) < .001);
    assert(air.reading.differential.us == probe.us);
    const auto direct = AirDataComputer::from_density(probe, air.reading.density_kg_m3);
    assert(direct.status == PitotStatus::SuppliedDensity);
    assert(direct.axial_speed_mps > air.axial_speed_mps && direct.mach == 0.);
    auto cooler = ambient;
    cooler.celsius -= 10.;
    const auto cold = AirDataComputer::from_static(probe, static_air, cooler);
    assert(cold.accepted() && cold.reading.density_kg_m3 > air.reading.density_kg_m3);
    assert(cold.axial_speed_mps < air.axial_speed_mps && cold.mach == air.mach);
    assert(cold.equivalent_speed_mps == air.equivalent_speed_mps);
}

void zero_and_bounds()
{
    const ProbeCalibration trim{.zero_pa = 2., .scale = 1.10, .zero_slope_pa_per_c = .20};
    Pressure raw{.pa = 4.f, .temp_c = 35.f, .us = 9000u};
    auto value = AirDataComputer::from_static(raw, static_air, ambient, trim);
    assert(value.accepted() && value.axial_speed_mps == 0.);
    raw.pa += 100.f;
    value = AirDataComputer::from_density(raw, 1.1, trim);
    assert(value.accepted() && value.reading.differential.pa == 110.f);
    raw.pa = 2.f;
    value = AirDataComputer::from_static(raw, static_air, ambient, trim);
    assert(value.accepted() && value.calibrated_difference_pa < 0. && value.axial_speed_mps == 0.);
    raw.pa = 1.f;
    assert(AirDataComputer::from_static(raw, static_air, ambient, trim).status ==
           PitotStatus::ReversePressure);
    raw.pa = 6700.f;
    assert(AirDataComputer::from_density(raw, 1.).status == PitotStatus::OutOfRange);
    assert(AirDataComputer::from_density(raw, NAN).status == PitotStatus::InvalidDensity);
    assert(AirDataComputer::from_density(raw, 1.2, {.scale = NAN}).status ==
           PitotStatus::InvalidCalibration);
    raw.temp_c = NAN;
    assert(AirDataComputer::from_density(raw, 1.2).status == PitotStatus::InvalidProbe);
}

void observation_age()
{
    constexpr auto keep = FlightController::max_air_age_us;
    constexpr Pressure raw{.pa = 65.f, .us = 2500};
    auto p = static_air;
    auto t = ambient;
    p.us = raw.us - (AirDataComputer::static_lifetime_us - keep);
    t.time_us = raw.us - (AirDataComputer::temperature_lifetime_us - keep);
    auto read = [&] { return AirDataComputer::from_static(raw, p, t).status; };
    assert(read() == PitotStatus::Corrected);
    --p.us;
    assert(read() == PitotStatus::StaleStatic);
    p.us = raw.us;
    --t.time_us;
    assert(read() == PitotStatus::StaleTemperature);
    t.time_us = raw.us + 1u;
    assert(read() == PitotStatus::StaleTemperature);
    t.time_us = raw.us;
    t.celsius = NAN;
    assert(read() == PitotStatus::InvalidTemperature);
    t.celsius = 15.;
    p.pa = NAN;
    assert(read() == PitotStatus::InvalidStatic);
    p.pa = 40000.f;
    assert(read() == PitotStatus::InvalidDensity);
}
} // namespace

int main()
{
    pressure_reduction();
    zero_and_bounds();
    observation_age();
}
