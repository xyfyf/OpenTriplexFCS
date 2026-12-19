// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed measurements and one-step rate commands. No aircraft dynamics.
#include "RateSchedule.hpp"
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <type_traits>

namespace
{
using namespace opentriplex;
constexpr auto& example = example_rate_schedule;
constexpr RateOperatingPoint full{.density_kg_m3 = 1.25,
                                  .axial_mps = 60.,
                                  .minimum_tilt_rad = std::numbers::pi / 2.,
                                  .wing_support = 1.,
                                  .roll_weight = 1.,
                                  .pitch_weight = 1.,
                                  .yaw_weight = 1.};
constexpr double OtRateGains::*fields[] = {&OtRateGains::kp, &OtRateGains::ki, &OtRateGains::kd,
                                           &OtRateGains::kff, &OtRateGains::cutoff_hz};
static_assert(std::is_trivially_copyable_v<OtRateScheduleReport>);
static_assert(std::is_standard_layout_v<OtRateSchedule>);

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) <= 1.e-12);
}

OtRateScheduleReport checked(const RateOperatingPoint& point, const OtRateHistory& before = {},
                             const OtRateSchedule& schedule = example)
{
    OtRateScheduleReport y{};
    assert(schedule_rates(schedule, before, point, y));
    assert(y.flags & OT_RATE_SCHEDULE_ACTIVE);
    assert(same_rate_history(y.origin, before) && valid_rate_history(y.issued));
    assert(y.issued.active && y.issued.frame == point.frame);
    for (const auto& gains : y.gains.axis)
        assert(ot_rate_gains_valid(&gains));
    return y;
}

void rejected(const OtRateSchedule& s, const OtRateHistory& h, const RateOperatingPoint& p)
{
    auto y = checked(full);
    const auto previous = y;
    assert(!schedule_rates(s, h, p, y));
    assert(same_rate_schedule_report(previous, y));
}

void measurements()
{
    const auto flight = checked(full);
    assert(flight.flags == (OT_RATE_SCHEDULE_ACTIVE | OT_RATE_SCHEDULE_RESET));
    assert(flight.pressure_pa == 2250. && flight.pressure_fraction == 1.);
    assert(flight.tilt_fraction == 1. && flight.support_fraction == 1.);
    for (double weight : flight.issued.weight)
        assert(weight == 1.);

    auto point = full;
    point.density_kg_m3 = 1.;
    point.axial_mps = 50.;
    auto y = checked(point);
    assert(y.pressure_pa == 1250. && y.pressure_fraction == .5);
    point.minimum_tilt_rad = .95 + .25 * (1.46 - .95);
    point.wing_support = .55 + .75 * (.85 - .55);
    point.yaw_weight = .07;
    y = checked(point);
    // Smoothstep(1/4) = 5/32 and smoothstep(3/4) = 27/32.
    near(y.tilt_fraction, 5. / 32.);
    near(y.support_fraction, 27. / 32.);
    near(y.goal[0], 5. / 32.);
    near(y.goal[1], 5. / 32.);
    assert(y.goal[2] == .07);
    point.minimum_tilt_rad = 1.46;
    point.wing_support = .55 + .25 * (.85 - .55);
    near(checked(point).goal[0], 5. / 32.);
    point.wing_support = .85;
    point.axial_mps = std::sqrt(1750.);
    near(checked(point).goal[0], 5. / 32.);
    for (auto field : {&RateOperatingPoint::axial_mps, &RateOperatingPoint::minimum_tilt_rad,
                       &RateOperatingPoint::wing_support}) {
        auto missing = full;
        missing.*field = 0.;
        const auto blocked = checked(missing);
        for (double goal : blocked.goal)
            assert(goal == 0.);
    }
}

void coefficients()
{
    auto p = full;
    p.roll_weight = 0.;
    p.pitch_weight = .5;
    const auto y = checked(p);
    for (auto field : fields) {
        assert(y.gains.axis[0].*field == example.rotor.axis[0].*field);
        assert(y.gains.axis[1].*field == example.transfer.axis[1].*field);
        assert(y.gains.axis[2].*field == example.wing.axis[2].*field);
    }
    // Check the actual PID entry with the three simultaneously selected
    // sets. No derivative history or integral bias exists on the first tick.
    OtRate rate{};
    const double command[3] = {.1, -.2, .05}, omega[3] = {.03, -.1, -.01};
    double accel[3]{};
    assert(ot_rate_step_tuned(&rate, OT_CONVERSION_RATE, command, omega, y.gains.axis, accel));
    for (unsigned i = 0; i < 3u; ++i) {
        const auto& gain = y.gains.axis[i];
        near(accel[i], gain.kp * (command[i] - omega[i]) + gain.kff * command[i]);
    }

    auto s = example;
    s.rotor.axis[0] = {20., 10., .075, .05, 35.};
    s.transfer.axis[0] = {1.e-8, 0., 0., 0., 2.};
    s.wing.axis[0] = s.rotor.axis[0];
    for (double weight : {0., .25, std::nextafter(.5, 0.), .5, std::nextafter(.5, 1.), .75, 1.}) {
        p.roll_weight = p.pitch_weight = p.yaw_weight = weight;
        const auto r = checked(p, {}, s);
        for (unsigned i = 0; i < 3u; ++i) {
            const auto& low = (weight <= .5 ? s.rotor : s.transfer).axis[i];
            const auto& high = (weight <= .5 ? s.transfer : s.wing).axis[i];
            const double ratio = weight <= .5 ? 2. * weight : 2. * weight - 1.;
            for (auto field : fields)
                near(r.gains.axis[i].*field, (1. - ratio) * (low.*field) + ratio * (high.*field));
        }
    }
}

void common_origin()
{
    constexpr OtRateHistory last{1u, UINT32_MAX, {.2, .8, .498}};
    auto p = full; // wraps to frame zero
    p.pitch_weight = 0.;
    p.yaw_weight = .5;
    const auto growing = checked(p, last);
    assert(growing.flags == OT_RATE_SCHEDULE_ACTIVE);
    near(growing.issued.weight[0], .20375);
    near(growing.issued.weight[1], .79375);
    assert(growing.issued.weight[2] == .5);
    assert(same_rate_schedule_report(growing, checked(p, last)));

    for (bool local_gap : {false, true}) {
        p.hold = !local_gap;
        p.gap = local_gap;
        const auto held = checked(p, last);
        assert(held.flags == (OT_RATE_SCHEDULE_ACTIVE | OT_RATE_SCHEDULE_HELD));
        assert(held.goal[0] == 1. && held.issued.weight[0] == .2);
        near(held.issued.weight[1], .79375);
        assert(held.issued.weight[2] == .498);
        assert(held.gains.axis[0].kp == std::lerp(10., 9.6, .4));
        const auto first = checked(p);
        assert(first.flags == (held.flags | OT_RATE_SCHEDULE_RESET));
        for (double weight : first.issued.weight)
            assert(weight == 0.);
    }
    p.hold = p.gap = false;
    p.repeated_readback = true;
    const auto reused = checked(p, last);
    assert(reused.flags ==
           (OT_RATE_SCHEDULE_ACTIVE | OT_RATE_SCHEDULE_HELD | OT_RATE_SCHEDULE_REUSED_READBACK));
    assert(same_rate_history(reused.origin, last));
    assert(reused.issued.weight[0] == last.weight[0]);
    near(reused.issued.weight[1], .79375);
    assert(reused.issued.weight[2] == last.weight[2]);
    p.repeated_readback = false;
    p.frame = 17u;
    auto interrupted = checked(p, last);
    assert(interrupted.flags ==
           (OT_RATE_SCHEDULE_ACTIVE | OT_RATE_SCHEDULE_RESET | OT_RATE_SCHEDULE_HELD));
    assert(interrupted.issued.weight[0] == .2);
    near(interrupted.issued.weight[1], .79375);
    // The previous publication may be passed directly from the output.
    const auto saved = interrupted.issued;
    ++p.frame;
    assert(schedule_rates(example, interrupted.issued, p, interrupted));
    assert(same_rate_schedule_report(interrupted, checked(p, saved)));
    for (uint32_t bad : {UINT32_MAX, UINT32_MAX - 1u, UINT32_C(0x7fffffff)}) {
        p.frame = bad;
        rejected(example, last, p);
    }
}

void configuration()
{
    auto report = checked(full);
    assert(valid_rate_schedule({}) && valid_rate_history({}));
    rejected({}, report.issued, full);
    assert(schedule_rates({}, {}, {}, report) && same_rate_schedule_report({}, report));
    auto s = example;
    s.start_pa = 100.;
    s.full_pa = 200.;
    s.rise_per_s = .1;
    s.fall_per_s = 2.;
    assert(valid_rate_schedule(s));
    s.start_pa = 4900.;
    s.full_pa = 5000.;
    assert(valid_rate_schedule(s));
    s.full_pa = std::nextafter(5000., 0.);
    rejected(s, {}, full);
    for (auto field : {&OtRateSchedule::start_pa, &OtRateSchedule::full_pa,
                       &OtRateSchedule::rise_per_s, &OtRateSchedule::fall_per_s}) {
        s = example;
        s.*field = 0.;
        rejected(s, {}, full);
        s.*field = std::numeric_limits<double>::infinity();
        rejected(s, {}, full);
    }
    for (auto table : {&OtRateSchedule::rotor, &OtRateSchedule::transfer, &OtRateSchedule::wing})
        for (unsigned i = 0; i < 3u; ++i)
            for (auto field : fields) {
                s = {};
                (s.*table).axis[i].*field = .01;
                rejected(s, {}, full);
                s = example;
                (s.*table).axis[i].*field = std::numeric_limits<double>::quiet_NaN();
                rejected(s, {}, full);
            }
}

void invalid_inputs()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    rejected(example, {0u, 1u, {}}, full);
    rejected(example, {0u, 0u, {0., .1, 0.}}, full);
    rejected(example, {2u, UINT32_MAX, {}}, full);
    for (double bad : {nan, -.01, 1.01})
        for (unsigned i = 0; i < 3u; ++i) {
            OtRateHistory h{1u, UINT32_MAX, {}};
            h.weight[i] = bad;
            rejected(example, h, full);
        }
    for (auto field : {&RateOperatingPoint::density_kg_m3, &RateOperatingPoint::axial_mps,
                       &RateOperatingPoint::minimum_tilt_rad, &RateOperatingPoint::wing_support,
                       &RateOperatingPoint::roll_weight, &RateOperatingPoint::pitch_weight,
                       &RateOperatingPoint::yaw_weight}) {
        for (double bad : {nan, -2., 101.}) {
            auto p = full;
            p.*field = bad;
            rejected(example, {}, p);
        }
    }
}

void report_fields()
{
    const auto previous = checked(full, {1u, UINT32_MAX, {.5, .2, .3}});
    const auto differs = [&](auto edit) {
        auto changed = previous;
        edit(changed);
        assert(!same_rate_schedule_report(previous, changed));
    };
    differs([](auto& y) { ++y.flags; });
    for (auto field :
         {&OtRateScheduleReport::pressure_pa, &OtRateScheduleReport::pressure_fraction,
          &OtRateScheduleReport::tilt_fraction, &OtRateScheduleReport::support_fraction})
        differs([&](auto& y) { y.*field += .01; });
    for (auto field : {&OtRateScheduleReport::origin, &OtRateScheduleReport::issued}) {
        differs([&](auto& y) { ++(y.*field).frame; });
        differs([&](auto& y) { (y.*field).active = 0u; });
        for (unsigned i = 0; i < 3u; ++i)
            differs([&](auto& y) { (y.*field).weight[i] += .01; });
    }
    for (unsigned i = 0; i < 3u; ++i) {
        differs([&](auto& y) { y.goal[i] -= .01; });
        for (auto field : fields)
            differs([&](auto& y) { y.gains.axis[i].*field += .001; });
    }
}
} // namespace

int main()
{
    measurements();
    coefficients();
    common_origin();
    configuration();
    invalid_inputs();
    report_fields();
}
