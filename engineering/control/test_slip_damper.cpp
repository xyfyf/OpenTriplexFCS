// SPDX-License-Identifier: GPL-3.0-or-later
// Fixed single-frame checks for signs, Euler kinematics, limits and state transfer.
#include "SlipDamper.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <type_traits>

namespace
{
using namespace wing;
static_assert(std::is_standard_layout_v<OtSlipReport>);
static_assert(std::is_trivially_copyable_v<OtSlipReport>);
static_assert(std::is_standard_layout_v<OtSlipHistory>);
constexpr double step = .0005;

SlipInput cruise()
{
    return {.frame = 21u,
            .airspeed_mps = 60.,
            .density_kg_m3 = 1.225,
            .heading_blend = 1.,
            .enabled = true};
}

OtSlipHistory trim(double beta, double integral = 0.)
{
    return {.frame = 20u,
            .started = 1u,
            .active = 1u,
            .beta_rad = beta,
            .integral_rad_s = integral,
            .correction_rad_s = .18 * beta + integral};
}

void near(double actual, double expected)
{
    assert(std::abs(actual - expected) < 1.e-13);
}

OtSlipReport check(const SlipInput& x, OtSlipHistory h = {})
{
    OtSlipReport y{};
    const double previous = h.correction_rad_s;
    assert(slip_damper(h, x, y));
    assert(valid_slip_history(h) && valid_slip_report(y));
    assert(h.started && h.frame == x.frame && h.frame == y.history.frame);
    assert(h.active == y.history.active && h.beta_rad == y.history.beta_rad);
    assert(h.correction_rad_s == y.history.correction_rad_s);
    assert(h.rate_error_rad_s == y.history.rate_error_rad_s);
    assert(h.integral_rad_s == y.history.integral_rad_s);
    assert(y.base_rad_s == x.turn_rate_rad_s && std::abs(y.output_rad_s) <= .11);
    assert(y.base_rad_s + h.correction_rad_s == y.output_rad_s);
    assert(y.measured_r_rad_s == x.body_r_rad_s);
    assert(y.previous_yaw_residual_nm == x.previous_yaw_residual_nm);
    const double limit = .025 * y.weight;
    const double low = std::max(-limit, -.11 - y.base_rad_s);
    const double high = std::min(limit, .11 - y.base_rad_s);
    assert(h.correction_rad_s >= low && h.correction_rad_s <= high);
    const double start = std::clamp(previous, low, high);
    assert(std::abs(h.correction_rad_s - start) <= step + 1.e-15);
    return y;
}

void coordinated_turns()
{
    // At 60 m/s north with a 5 m/s tailwind and an 8 m/s crosswind,
    // the constrained turn and acceleration are already in the base.
    // Zero beta is compatible with nonzero crab.
    for (double hand : {-1., 1.}) {
        auto x = cruise();
        x.turn_rate_rad_s = hand * (55. * 1.4 + 8. * 1.6) / (55. * 55. + 64.);
        x.bank_rad = hand * .42;
        x.pitch_rad = -.31;
        const double yaw = std::cos(x.pitch_rad) * x.turn_rate_rad_s;
        const double c = std::cos(x.bank_rad), s = std::sin(x.bank_rad);
        for (double theta_dot : {-.17, 0., .19}) {
            x.body_q_rad_s = theta_dot * c + yaw * s;
            x.body_r_rad_s = -theta_dot * s + yaw * c;
            const auto y = check(x);
            near(y.pitch_rate_rad_s, theta_dot);
            near(y.coordinated_r_rad_s, x.body_r_rad_s);
            assert(y.history.rate_error_rad_s == 0. && y.output_rad_s == x.turn_rate_rad_s);
        }
        // A pure pitch manoeuvre at bank also registers on the yaw gyro.
        x.turn_rate_rad_s = 0.;
        x.body_q_rad_s = -.2 * c;
        x.body_r_rad_s = .2 * s;
        assert(check(x).output_rad_s == 0.);
    }
}

void signed_feedback()
{
    for (double hand : {-1., 1.}) {
        auto x = cruise();
        x.turn_rate_rad_s = hand * .06;
        // No extra acceleration while the planned turn is building.
        for (double rate : {0., .02, .06}) {
            x.body_r_rad_s = hand * rate;
            assert(check(x).output_rad_s == x.turn_rate_rad_s);
        }
        x.body_r_rad_s = hand * .08;
        const auto fast = check(x);
        near(fast.history.rate_error_rad_s, hand * -.02);
        near(fast.history.correction_rad_s, -hand * step);
        x.body_r_rad_s = hand * -.03;
        near(check(x).history.correction_rad_s, hand * step);

        x = cruise();
        x.beta_rad = hand * .05;
        x.body_r_rad_s = hand * .02;
        const auto first = check(x);
        near(first.history.correction_rad_s, hand * step);
        assert(first.flags & OT_SLIP_SLEW);
        assert(first.history.integral_rad_s == 0.);
        ++x.frame;
        x.beta_rad *= -1.;
        x.body_r_rad_s *= -1.;
        const auto second = check(x, first.history);
        near(second.history.beta_rad, hand * .046);
        near(second.history.rate_error_rad_s, hand * -.016);
        near(second.history.correction_rad_s, hand * 2. * step);
        assert(second.history.integral_rad_s == 0. && (second.flags & OT_SLIP_HELD));
    }
}

void engagement_and_limits()
{
    auto x = cruise();
    x.beta_rad = .001;
    x.heading_blend = .1;
    const auto joining = check(x);
    near(joining.weight, .5);
    near(joining.output_rad_s, .00009);
    x.heading_blend = .5;
    near(check(x).output_rad_s, .00018); // full heading blend is applied downstream
    x.airspeed_mps = 40.;
    x.density_kg_m3 = .8125;
    const auto thin = check(x);
    near(thin.pressure_pa, 650.);
    near(thin.weight, .5);
    near(thin.output_rad_s, .00009);
    x.density_kg_m3 = 1.5;
    x.airspeed_mps = 32.5;
    near(check(x).weight, .5);

    for (double hand : {-1., 1.}) {
        x = cruise();
        x.beta_rad = hand * .16;
        const auto fresh = check(x);
        assert((fresh.flags & OT_SLIP_LIMIT) && (fresh.flags & OT_SLIP_SLEW));
        auto prior = trim(x.beta_rad);
        prior.correction_rad_s = hand * .025;
        near(check(x, prior).output_rad_s, hand * .025);
        // A tighter total limit projects the old correction before slew.
        x.turn_rate_rad_s = hand * .09;
        const auto tight = check(x, prior);
        near(tight.output_rad_s, hand * .11);
        near(tight.history.correction_rad_s, hand * .02);
        assert(tight.flags & OT_SLIP_LIMIT);
        x.heading_blend = .1;
        near(check(x, prior).history.correction_rad_s, hand * .0125);
    }
}

void signed_anti_windup()
{
    for (double hand : {-1., 1.}) {
        auto x = cruise();
        x.beta_rad = hand * .01;
        const auto prior = trim(x.beta_rad, hand * .001);
        const double retained = hand * .001 * .999;
        const double update = .055 * .005 * x.beta_rad;
        x.previous_yaw_residual_nm = hand * 50.;
        const auto threshold = check(x, prior);
        near(threshold.history.integral_rad_s, retained + update);
        assert(!(threshold.flags & OT_SLIP_RESIDUAL));
        x.previous_yaw_residual_nm = hand * std::nextafter(50., 51.);
        const auto blocked = check(x, prior);
        near(blocked.history.integral_rad_s, retained);
        assert((blocked.flags & OT_SLIP_RESIDUAL) && (blocked.flags & OT_SLIP_HELD));

        // 允许反向退积分，不能穿过零继续进入力矩不足的方向。
        const auto unwind = check(x, trim(x.beta_rad, -hand * .001));
        near(unwind.history.integral_rad_s, -retained + update);
        const auto crossing = check(x, trim(x.beta_rad, -hand * 1.e-6));
        assert(crossing.history.integral_rad_s == 0. && (crossing.flags & OT_SLIP_HELD));
        x.previous_yaw_residual_nm *= -1.;
        near(check(x, prior).history.integral_rad_s, retained + update);

        // A current slew limit still applies with an opposite prior shortfall.
        auto lag = trim(x.beta_rad);
        lag.correction_rad_s = 0.;
        const auto limited = check(x, lag);
        assert(limited.history.integral_rad_s == 0. && (limited.flags & OT_SLIP_HELD));
        x.repeated_feedback = true;
        const auto repeated = check(x, prior);
        near(repeated.history.integral_rad_s, retained);
        assert((repeated.flags & OT_SLIP_REPEAT) && (repeated.flags & OT_SLIP_HELD));
    }
}

void resets()
{
    auto x = cruise();
    x.turn_rate_rad_s = -.04;
    x.beta_rad = .01;
    const auto prior = trim(x.beta_rad, .001);
    auto reset = [&](SlipInput changed, unsigned reason) {
        const auto y = check(changed, prior);
        assert((y.flags & reason) && !y.history.active && y.weight == 0.);
        assert(y.history.beta_rad == 0. && y.history.rate_error_rad_s == 0.);
        assert(y.history.integral_rad_s == 0. && y.history.correction_rad_s == 0.);
        assert(y.output_rad_s == x.turn_rate_rad_s);
        auto fresh = x;
        fresh.frame = changed.frame + 1u;
        const auto next = check(fresh, y.history);
        assert(next.history.active && next.history.integral_rad_s == 0.);
        near(next.history.correction_rad_s, step);
    };
    auto changed = x;
    changed.frame += 3u;
    reset(changed, OT_SLIP_GAP);
    changed = x;
    changed.frame_gap = true;
    reset(changed, OT_SLIP_GAP);
    changed = x;
    changed.enabled = false;
    reset(changed, OT_SLIP_DISABLED);
    changed = x;
    changed.heading_blend = 0.;
    reset(changed, OT_SLIP_DISABLED);
    changed = x;
    changed.beta_rad = -.22;
    reset(changed, OT_SLIP_DISABLED);
    changed = x;
    changed.airspeed_mps = 25.;
    reset(changed, OT_SLIP_LOW_AIR);
    changed.airspeed_mps = 30.;
    changed.density_kg_m3 = .7;
    reset(changed, OT_SLIP_LOW_AIR);
    auto wrap = prior;
    wrap.frame = UINT32_MAX;
    x.frame = 0u;
    assert(check(x, wrap).history.integral_rad_s > prior.integral_rad_s);
}

void invalid()
{
    const auto original = trim(.01, .001);
    const auto reject = [&](const SlipInput& x) {
        auto h = original;
        OtSlipReport y{.flags = 123u, .output_rad_s = -.052};
        assert(!slip_damper(h, x, y));
        assert(h.frame == original.frame && h.active == 1u && h.beta_rad == original.beta_rad);
        assert(h.integral_rad_s == original.integral_rad_s);
        assert(h.correction_rad_s == original.correction_rad_s);
        assert(y.flags == 123u && y.output_rad_s == -.052);
    };
    for (uint32_t delay : {0u, UINT32_C(0x80000000), UINT32_MAX}) {
        auto x = cruise();
        x.frame = original.frame + delay;
        reject(x);
    }
    auto outside = cruise();
    outside.turn_rate_rad_s = std::nextafter(.09, .1);
    reject(outside);
    outside = cruise();
    outside.body_q_rad_s = -2.01;
    reject(outside);
    outside = cruise();
    outside.heading_blend = 1.01;
    reject(outside);
    for (auto member :
         {&SlipInput::beta_rad, &SlipInput::bank_rad, &SlipInput::pitch_rad,
          &SlipInput::body_q_rad_s, &SlipInput::body_r_rad_s, &SlipInput::airspeed_mps,
          &SlipInput::density_kg_m3, &SlipInput::heading_blend, &SlipInput::turn_rate_rad_s,
          &SlipInput::previous_yaw_residual_nm}) {
        auto x = cruise();
        x.*member = std::numeric_limits<double>::quiet_NaN();
        reject(x);
        x.*member = std::numeric_limits<double>::infinity();
        reject(x);
    }
    auto bad = original;
    OtSlipReport y{};
    bad.correction_rad_s = .0251;
    assert(!slip_damper(bad, cruise(), y));
    bad = original;
    bad.active = 0u;
    assert(!valid_slip_history(bad));
    assert(valid_slip_report({}));
    const auto valid = check(cruise());
    const auto corrupt = [&](auto edit) {
        auto report = valid;
        edit(report);
        assert(!valid_slip_report(report));
    };
    corrupt([](auto& r) { r.flags |= OT_SLIP_GAP; });
    corrupt([](auto& r) { r.flags |= OT_SLIP_RESIDUAL; });
    corrupt([](auto& r) { r.flags |= OT_SLIP_SLEW; });
    corrupt([](auto& r) { r.flags |= 1024u; });
    corrupt([](auto& r) { r.weight = 0.; });
    corrupt([](auto& r) { r.pressure_pa = 350.; });
    corrupt([](auto& r) { r.history.started = 0u; });
    corrupt([](auto& r) { r.history.integral_rad_s = .0061; });
    corrupt([](auto& r) { r.output_rad_s = .0001; });
    corrupt([](auto& r) { r.output_rad_s = r.history.correction_rad_s = .001; });
}
} // namespace

int main()
{
    coordinated_turns();
    signed_feedback();
    engagement_and_limits();
    signed_anti_windup();
    resets();
    invalid();
}
