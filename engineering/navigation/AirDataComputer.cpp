// SPDX-License-Identifier: GPL-3.0-or-later
// 空速管压差换算 / Convert probe pressure before airspeed and wind estimation.
#include "AirDataComputer.hpp"
#include "FlightController.hpp"
#include <algorithm>
#include <cmath>
#include <optional>

namespace opentriplex
{
namespace
{
constexpr double gas_constant = 287.05287; // J/(kg K) for dry air
constexpr double gamma_air = 1.4;
constexpr double sea_level_density = 1.225;
constexpr auto retention = FlightController::max_air_age_us;
static_assert(retention < AirDataComputer::static_lifetime_us &&
              retention < AirDataComputer::temperature_lifetime_us);

bool between(double value, double low, double high) noexcept
{
    return value >= low && value <= high;
}

std::optional<PitotStatus> correct_zero(const Pressure& raw, const ProbeCalibration& calibration,
                                        double& calibrated) noexcept
{
    if (!calibration.valid())
        return PitotStatus::InvalidCalibration;
    if (!between(raw.pa, -6900., 6900.) || !between(raw.temp_c, -40., 125.))
        return PitotStatus::InvalidProbe;
    const double drift =
        (raw.temp_c - calibration.reference_die_c) * calibration.zero_slope_pa_per_c;
    calibrated = (raw.pa - calibration.zero_pa - drift) * calibration.scale;
    // A little negative noise at rest is credible. Never turn negative
    // pressure into positive speed by taking the absolute value.
    if (calibrated < -3.)
        return PitotStatus::ReversePressure;
    return std::nullopt;
}

PitotSolution solution(const Pressure& sensor, double calibrated, double density, double dynamic_pa,
                       PitotStatus mode) noexcept
{
    if (!between(density, .7, 1.5))
        return {.status = PitotStatus::InvalidDensity};
    if (!between(dynamic_pa, 0., 6900.) || dynamic_pa > .5 * density * 100. * 100.)
        return {.status = PitotStatus::OutOfRange};
    Pressure pressure = sensor;
    pressure.pa = static_cast<float>(dynamic_pa);
    // Use the exact same rounded measurement as the estimator.
    const double speed = std::sqrt(2. * pressure.pa / density);
    if (!(speed <= 100.))
        return {.status = PitotStatus::OutOfRange};
    return {.status = mode,
            .reading = {pressure, density},
            .calibrated_difference_pa = calibrated,
            .axial_speed_mps = speed,
            .equivalent_speed_mps = std::sqrt(2. * pressure.pa / sea_level_density)};
}
} // namespace

bool ProbeCalibration::valid() const noexcept
{
    return between(zero_pa, -100., 100.) && between(scale, .80, 1.20) &&
           between(reference_die_c, -40., 125.) && between(zero_slope_pa_per_c, -1., 1.);
}

PitotSolution AirDataComputer::from_density(const Pressure& differential, double density,
                                            const ProbeCalibration& calibration) noexcept
{
    double calibrated = 0.;
    if (const auto error = correct_zero(differential, calibration, calibrated))
        return {.status = *error};
    return solution(differential, calibrated, density, std::max(0., calibrated),
                    PitotStatus::SuppliedDensity);
}

PitotSolution AirDataComputer::from_static(const Pressure& differential, const Pressure& ambient,
                                           const OutsideAirTemperature& temperature,
                                           const ProbeCalibration& calibration) noexcept
{
    double calibrated = 0.;
    if (const auto error = correct_zero(differential, calibration, calibrated))
        return {.status = *error};

    // Unsigned subtraction also rejects observations from the future.
    if (differential.us - ambient.us > static_lifetime_us - retention)
        return {.status = PitotStatus::StaleStatic};
    if (differential.us - temperature.time_us > temperature_lifetime_us - retention)
        return {.status = PitotStatus::StaleTemperature};
    if (!between(ambient.pa, 30000., 110000.))
        return {.status = PitotStatus::InvalidStatic};
    if (!between(temperature.celsius, -50., 60.))
        return {.status = PitotStatus::InvalidTemperature};

    const double kelvin = temperature.celsius + 273.15;
    const double density = ambient.pa / (gas_constant * kelvin);
    // M^2 = 2/(gamma-1) * ((1 + qc/P)^((gamma-1)/gamma) - 1).
    // The log1p/expm1 form also resolves small pressure near hover.
    const double ratio = std::max(0., calibrated) / ambient.pa;
    const double mach_squared =
        2. / (gamma_air - 1.) * std::expm1(((gamma_air - 1.) / gamma_air) * std::log1p(ratio));
    const double dynamic_pa = .5 * gamma_air * ambient.pa * mach_squared;
    auto result = solution(differential, calibrated, density, dynamic_pa, PitotStatus::Corrected);
    if (result.accepted()) {
        result.mach = std::sqrt(mach_squared);
        result.sound_speed_mps = std::sqrt(gamma_air * gas_constant * kelvin);
    }
    return result;
}
} // namespace opentriplex
