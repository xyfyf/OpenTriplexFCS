// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed observations. No hardware access, time delays or vehicle model.
#include "ExampleInputs.hpp"
#include <InertialSampler.hpp>
#include <cstdio>

using namespace opentriplex;

int main()
{
    // 1. Select the sample cadence on each navigation lane before alignment.
    static FlightComputer computer;
    auto alignment = example::initial_alignment();
    for (auto& lane : alignment)
        lane.imu_schedule = ImuSchedule::FiveAt1kHz;
    if (!computer.align(alignment) ||
        computer.start(example::aircraft, example::local_route(), example::hover(), 0,
                       example::tick_us) != StartStatus::Ready)
        return 1;

    // 2. Keep independent filter state and sample history per sensor suite.
    static std::array<InertialSampler, lane_count> samplers;
    auto frame = example::observation();
    for (unsigned lane = 0; lane < lane_count; ++lane) {
        auto& sampler = samplers[lane];
        if (!sampler.start({.orders = {1, 2},
                            .lowpass_hz = 70.,
                            .filter = InertialFilter::TwoPoleWithFoldNotches}))
            return 2;
        for (unsigned station = 0; station < F11_STATIONS; ++station)
            if (sampler.observe(station, {.sampled_us = 0, .rpm = 2400.}, 0) != S_OK)
                return 3;

        // The caller supplies calibrated FRD data. The optional register
        // path instead uses four capture_imu calls followed by poll.
        InertialBlock block{};
        for (unsigned n = 1; n <= imu_samples_per_frame; ++n) {
            const ImuData sample{.a = {0.f, 0.f, -9.80665f},
                                 .temp_c = 25.f,
                                 .us = n * InertialSampler::sample_period_us};
            const auto expected = n == imu_samples_per_frame ? S_OK : S_WAIT;
            if (sampler.push(sample, block) != expected)
                return 4;
        }
        frame.lanes[lane].sensors.set_block(block);
    }

    // 3. Navigation propagates all five samples, then fuses the aids once.
    FlightOutput output{};
    const auto report = computer.update(frame, output);
    if (!report.accepted())
        return 5;
    const auto& sample = samplers[output.selected_lane];
    const auto band = sample.response(5.);
    if (!band || !band->phase_defined)
        return 6;
    std::printf("samples=%u voters=%u rpm_sources=%u gain_5Hz=%.4f group_delay_5Hz_us=%.1f\n",
                report.navigation[output.selected_lane].inertial_samples, output.voting_mask,
                sample.report().current_stations, band->gain, band->group_delay_us);
    return report.navigation[output.selected_lane].inertial_samples == 5 ? 0 : 7;
}
