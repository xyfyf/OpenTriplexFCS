// SPDX-License-Identifier: GPL-3.0-or-later
// One sensor trace, two ways to supply it. No vehicle model.
#include <wing.h>
#include <cstdio>

namespace
{
bool handover(bool timed)
{
    OtWing state{};
    OtWingCommand result{};
    OtWingInput m{.request = {.intent = OT_OUTBOUND, .path = {.kind = OT_LINE}},
                  .track = {.ground_speed = 55., .lateral_budget = 1.4},
                  .altitude = 12.,
                  .airspeed = 55.,
                  .height_sp = 12.,
                  .density = 1.225,
                  .mass = 2400.,
                  .tilt_min = 1.55,
                  .tilt_max = 1.55,
                  .tilt_command = 1.55,
                  .gyro_valid = 1u};
    for (unsigned i = 0; i <= 60u; ++i) {
        // The computer reads the bus every 5 ms. Only five distinct
        // wind measurements arrive over the 300 ms observation window.
        const unsigned release = i * 5000u;
        const unsigned sample = i / 15u * 75000u;
        if (timed)
            m.wind_stamp = {1u, sample, release};
        m.track.wind_n = 4. * (sample * 1.e-6 - .30);
        m.track.vn = m.airspeed + m.track.wind_n;
        m.request.frame = i;
        m.support = i == 0u ? .79 : 1.;
        if (!ot_wing_step(&state, &m, &result))
            return false;
    }
    const auto& r = result.wind_response;
    std::printf("samples %u, axial %.1f -> %.1f m/s, reserve %.3f -> %.3f, mode %s, dwell %u\n",
                r.trend.samples, m.airspeed, result.load.forecast_axial_mps, result.reserve,
                result.load.forecast_reserve, ot_wing_mode(result.mode), state.stable);
    return timed ? result.mode == OT_TRANSFER && (result.flags & OT_LIFT_FORECAST) &&
                       r.trend.samples == 5u && !state.stable
                 : result.mode == OT_WING && !r.trend.flags && state.stable == 60u;
}
} // namespace

int main()
{
    return handover(false) && handover(true) ? 0 : 1;
}
