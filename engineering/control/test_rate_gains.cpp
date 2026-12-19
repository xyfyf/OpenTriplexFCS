// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed FRD rate samples. Check gain changes independently of the plant.
#include "rate.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
#include <type_traits>

namespace
{
using Tuning = std::array<OtRateGains, 3>;
static_assert(std::is_standard_layout_v<OtRateGains>);
static_assert(std::is_trivially_copyable_v<OtRateGains>);
constexpr double dt = .005, tau = 6.283185307179586;
constexpr double zero[3]{}, command[]{.10, -.12, .03}, kp[]{8., 10., 1.8};
constexpr Tuning custom{
    {{2.1, 5.5, .010, .005, 2.}, {6.3, 10., .070, .030, 17.}, {1.9, .35, .075, .050, 35.}}};

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) < 1.e-13);
}

void same(const OtRate& a, const OtRate& b)
{
    // Compare every signal bit, including signed zero, without comparing padding.
    for (auto field :
         {&OtRate::integral, &OtRate::omega, &OtRate::filtered_accel, &OtRate::target, &OtRate::p,
          &OtRate::d, &OtRate::ff, &OtRate::prior_i, &OtRate::free_i, &OtRate::shortfall})
        assert(!std::memcmp(a.*field, b.*field, sizeof(a.*field)));
    assert(a.frame == b.frame && a.primed == b.primed && a.blocked == b.blocked);
    assert(a.mode == b.mode && a.reseed == b.reseed);
}

void defaults(unsigned mode)
{
    Tuning gains{};
    assert(ot_rate_default_gains(kp, gains.data()));
    for (unsigned i = 0; i < 3; ++i) {
        const auto& g = gains[i];
        assert(ot_rate_gains_valid(&g) && g.kp == kp[i]);
        assert(g.ki == (i == 2u ? .32 : 3.2) && g.kd == (i == 2u ? .03 : .075));
        assert(g.kff == (i == 2u ? .008 : .045) && g.cutoff_hz == (i == 2u ? 8. : 12.));
    }
    OtRate original{}, tuned{};
    constexpr double gyro[][3] = {{0., 0., 0.}, {.03, -.04, .02}, {-.25, .3, -.24}, {2., -2., 2.}};
    constexpr uint32_t frames[] = {UINT32_MAX, 0u, 3u, 4u};
    for (unsigned i = 0; i < 4; ++i) {
        ot_rate_frame(&original, frames[i]);
        ot_rate_frame(&tuned, frames[i]);
        double a[3]{}, b[3]{};
        assert(ot_rate_step(&original, mode, command, gyro[i], kp, a));
        assert(ot_rate_step_tuned(&tuned, mode, command, gyro[i], gains.data(), b));
        assert(!std::memcmp(a, b, sizeof a));
        same(original, tuned);
        assert(ot_rate_feedback_limited(&original, gyro[i], i, 1u << (i % 3u)));
        assert(ot_rate_feedback_limited(&tuned, gyro[i], i, 1u << (i % 3u)));
        same(original, tuned);
    }
}

void independent_axes()
{
    OtRate s{};
    constexpr double gyro[]{.025, -.04, .01};
    double accel[3]{};
    assert(ot_rate_step_tuned(&s, OT_CONVERSION_RATE, command, gyro, custom.data(), accel));
    for (unsigned i = 0; i < 3; ++i) {
        const auto& g = custom[i];
        const double error = command[i] - gyro[i];
        const double fraction = error / (i == 2u ? .24 : .6);
        near(s.p[i], g.kp * error);
        near(s.ff[i], g.kff * command[i]);
        assert(s.d[i] == 0. && s.prior_i[i] == 0.);
        near(s.free_i[i], g.ki * dt * error * (1. - fraction * fraction));
        near(accel[i], g.kp * error + g.kff * command[i]);
    }
    // Setpoint reversal with unchanged gyros cannot produce a D kick.
    constexpr double reverse[]{-4., 4., -4.};
    assert(ot_rate_step_tuned(&s, OT_CONVERSION_RATE, reverse, gyro, custom.data(), accel));
    near(s.target[0], .07);
    near(s.target[1], -.09);
    near(s.target[2], .02);
    for (double d : s.d)
        assert(d == 0.);

    constexpr double next[]{-.02, .05, .04};
    assert(ot_rate_step_tuned(&s, OT_CONVERSION_RATE, reverse, next, custom.data(), accel));
    const auto accelerated = s;
    auto changed = custom;
    for (unsigned i = 0; i < 3; ++i) {
        const double wt = tau * custom[i].cutoff_hz * dt;
        const double expected = (next[i] - gyro[i]) / dt * wt / (1. + wt);
        near(s.filtered_accel[i], expected);
        near(s.d[i], -custom[i].kd * expected);
        near(accel[i], s.p[i] + s.prior_i[i] + s.d[i] + s.ff[i]);
        changed[i].cutoff_hz = 6.;
        changed[i].kd = .015;
        changed[i].kff = 0.;
    }
    assert(ot_rate_step_tuned(&s, OT_CONVERSION_RATE, reverse, next, changed.data(), accel));
    for (unsigned i = 0; i < 3; ++i) {
        const double decay = accelerated.filtered_accel[i] / (1. + tau * 6. * dt);
        near(s.d[i], -.015 * decay);
        assert(s.ff[i] == 0.);
    }
}

void retained_trim(unsigned mode)
{
    OtRate s{};
    double accel[3]{};
    assert(ot_rate_step_tuned(&s, mode, command, zero, custom.data(), accel));
    const auto seed = s;
    auto frozen = custom, strong = custom;
    for (unsigned i = 0; i < 3; ++i) {
        frozen[i].ki = 0.;
        strong[i].ki = 10.;
        assert(seed.integral[i] != 0.);
    }
    // 同一份历史切换到不同 ki，本帧输出完全相同，只有下一帧积分不同。
    auto other = seed;
    double second[3]{};
    assert(ot_rate_step_tuned(&s, mode, command, zero, frozen.data(), accel));
    assert(ot_rate_step_tuned(&other, mode, command, zero, strong.data(), second));
    assert(!std::memcmp(accel, second, sizeof accel));
    for (unsigned i = 0; i < 3; ++i) {
        const double seconds = mode == OT_CONVERSION_RATE ? 4. : (i == 2u ? 2. : 1.);
        near(s.prior_i[i], seed.integral[i] * (1. - dt / seconds));
        assert(s.prior_i[i] == other.prior_i[i] && s.integral[i] == s.prior_i[i]);
        assert((other.integral[i] - s.integral[i]) * command[i] > 0.);
    }
    // Preserve real residuals while reserve masks independently restrict axes.
    constexpr double deficit[]{-.2, .2, .03};
    assert(ot_rate_feedback_limited(&other, deficit, 2u, 1u));
    assert(other.blocked == 7u && !std::memcmp(other.shortfall, deficit, sizeof deficit));
    assert(!std::memcmp(other.integral, s.prior_i, sizeof s.prior_i));
    assert(ot_rate_feedback(&other, zero) && !other.blocked);
    assert(!std::memcmp(other.integral, other.free_i, sizeof other.free_i));
}

void hover_and_gap()
{
    OtRate s{};
    double accel[3]{};
    ot_rate_frame(&s, 7u);
    assert(ot_rate_step_tuned(&s, OT_HOVER_RATE, zero, zero, custom.data(), accel));
    constexpr double gyro[]{.03, -.02, .05};
    ot_rate_frame(&s, 8u);
    assert(ot_rate_step_tuned(&s, OT_HOVER_RATE, zero, gyro, custom.data(), accel));
    const double pole = tau * 12. * dt;
    for (unsigned i = 0; i < 3; ++i) {
        const double filtered = gyro[i] * pole / (1. + pole);
        const double wt = tau * custom[i].cutoff_hz * dt;
        near(s.omega[i], filtered); // unchanged gyro pole
        near(s.d[i], -custom[i].kd * filtered / dt * wt / (1. + wt));
    }
    assert(s.integral[2] == 0.); // hover yaw braking still suppresses trim
    const auto last = s;
    ot_rate_frame(&s, 12u);
    assert(s.reseed && !ot_rate_feedback_limited(&s, zero, 7u, 7u));
    constexpr double fresh[]{-.15, .25, -.12};
    assert(ot_rate_step_tuned(&s, OT_HOVER_RATE, zero, fresh, custom.data(), accel));
    for (unsigned i = 0; i < 3; ++i) {
        assert(s.filtered_accel[i] == 0. && s.d[i] == 0. && s.omega[i] == fresh[i]);
        const double keep = 1. - dt / (i == 2u ? 2. : 1.);
        near(s.prior_i[i], last.integral[i] * std::pow(keep, 4.));
    }
}

void fixed_limits()
{
    constexpr OtRateGains high{20., 10., .075, .05, 35.};
    constexpr OtRateGains gains[]{high, high, high};
    constexpr double demand[]{4., -4., 4.};
    OtRate s{};
    double accel[3]{};
    assert(ot_rate_step_tuned(&s, OT_CONVERSION_RATE, demand, zero, gains, accel));
    assert(s.target[0] == .90 && s.target[1] == -.90 && s.target[2] == .40);
    assert(s.ff[0] == .05 * .90 && s.ff[1] == -.05 * .90 && s.ff[2] == .05 * .40);

    // Maximum ki still respects the fixed integral caps. Closing reserve
    // replaces the saturated candidates with the aged trim, once only.
    s = {};
    s.primed = 1u;
    s.mode = OT_CONVERSION_RATE;
    s.integral[0] = .18;
    s.integral[1] = -.18;
    s.integral[2] = .04;
    assert(ot_rate_step_tuned(&s, OT_CONVERSION_RATE, command, zero, gains, accel));
    assert(s.target[0] == .03 && s.target[1] == -.03 && s.target[2] == .01);
    assert(s.integral[0] == .18 && s.integral[1] == -.18 && s.integral[2] == .04);
    assert(ot_rate_feedback_limited(&s, zero, 2u, 5u) && s.blocked == 7u);
    assert(!std::memcmp(s.integral, s.prior_i, sizeof s.integral));
}

void invalid()
{
    assert(!ot_rate_gains_valid(nullptr));
    const OtRateGains low{std::nextafter(0., 1.), 0., 0., 0., 2.};
    const OtRateGains high{20., 10., .075, .05, 35.};
    assert(ot_rate_gains_valid(&low) && ot_rate_gains_valid(&high));
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double inf = std::numeric_limits<double>::infinity();
    Tuning defaults = custom;
    assert(!ot_rate_default_gains(nullptr, defaults.data()));
    assert(!ot_rate_default_gains(kp, nullptr));
    for (double bad : {nan, inf, -inf, 0., -1., std::nextafter(20., inf)}) {
        const double broken[]{1., 2., bad};
        assert(!ot_rate_default_gains(broken, defaults.data()));
        assert(!std::memcmp(defaults.data(), custom.data(), sizeof custom));
    }
    OtRate s{};
    double accel[3]{};
    assert(ot_rate_step_tuned(&s, OT_HOVER_RATE, command, zero, custom.data(), accel));
    const auto prior = s;
    double output[]{31., 32., 33.};
    const auto reject = [&](const OtRateGains *gains) {
        assert(!ot_rate_step_tuned(&s, OT_HOVER_RATE, command, zero, gains, output));
        same(s, prior);
        assert(output[0] == 31. && output[1] == 32. && output[2] == 33.);
    };
    reject(nullptr);
    for (auto field : {&OtRateGains::kp, &OtRateGains::ki, &OtRateGains::kd, &OtRateGains::kff,
                       &OtRateGains::cutoff_hz}) {
        for (double bad :
             {nan, inf, -inf, std::nextafter(low.*field, -inf), std::nextafter(high.*field, inf)}) {
            for (auto i : {0u, 1u, 2u}) {
                auto broken = custom;
                broken[i].*field = bad;
                assert(!ot_rate_gains_valid(&broken[i]));
                reject(broken.data());
            }
        }
    }
    assert(!ot_rate_step_tuned(nullptr, OT_HOVER_RATE, command, zero, custom.data(), output));
    assert(!ot_rate_step_tuned(&s, OT_HOVER_RATE, nullptr, zero, custom.data(), output));
    assert(!ot_rate_step_tuned(&s, OT_HOVER_RATE, command, nullptr, custom.data(), output));
    assert(!ot_rate_step_tuned(&s, OT_HOVER_RATE, command, zero, custom.data(), nullptr));
    assert(!ot_rate_step_tuned(&s, OT_CONVERSION_RATE, command, zero, custom.data(), output));
    same(s, prior);
    assert(output[0] == 31. && output[1] == 32. && output[2] == 33.);
}
} // namespace

int main()
{
    defaults(OT_HOVER_RATE);
    defaults(OT_CONVERSION_RATE);
    independent_axes();
    retained_trim(OT_HOVER_RATE);
    retained_trim(OT_CONVERSION_RATE);
    hover_and_gap();
    fixed_limits();
    invalid();
}
