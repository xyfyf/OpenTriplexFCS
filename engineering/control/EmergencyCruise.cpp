// SPDX-License-Identifier: GPL-3.0-or-later
#include "EmergencyCruise.hpp"
#include "FlightCodec.hpp"
#include "FlightChecks.hpp"
#include "PowerEnvelope.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>

namespace opentriplex
{
namespace
{
constexpr double pi = std::numbers::pi;
constexpr double transit_margin = 1.25;

bool valid_site(const DiversionSite& site) noexcept
{
    return !site.enabled || (std::abs(site.north_m) <= 10000. && std::abs(site.east_m) <= 5000. &&
                             site.capture_height_m >= 2. && site.capture_height_m <= 80.);
}

bool single(const FaultEvidence& fault) noexcept
{
    return fault.state == IsolationState::Confirmed && fault.voters <= 7u &&
           std::popcount(fault.voters) >= 2 && std::has_single_bit(fault.confirmed_axes) &&
           fault.motor_off < 64u && fault.tilt_jam < 64u && fault.surface_lock < 16u &&
           fault.confirmed_axes == (fault.motor_off | (fault.tilt_jam << 6u) |
                                    (fault.surface_lock << 12u));
}

double bearing_error(const F11Sense& m, const DiversionSite& site) noexcept
{
    const double course = std::atan2(m.nav.v[1], m.nav.v[0]);
    const double desired = std::atan2(site.east_m - m.nav.p[1], site.north_m - m.nav.p[0]);
    return std::remainder(desired - course, 2. * pi);
}

// Upper bound on the synthetic electrical model for any point in the
// command box. Count each motor once across the two winding feeds.
double power(const StationValues& thrust, double speed) noexcept
{
    double kw = 0.;
    for (double force : thrust) {
        const double ratio = force / 4000.;
        kw += 200. * ratio * std::sqrt(ratio) + force * speed / 830.;
    }
    return kw;
}

bool capacity(const SensorFrame& x, const CruiseResources& resources, const EnvelopeProfile& profile,
              unsigned failed, double speed, ThrustLimits& limits, CruiseReport& report) noexcept
{
    // Equal electrical share before thermal and station constraints.
    // Bisection never rounds a box upward into the reserved power.
    double lo = 0., hi = 7000.;
    for (unsigned k = 0; k < 40u; ++k) {
        const double trial = .5 * (lo + hi);
        StationValues test{};
        for (unsigned j = 0; j < F11_STATIONS; ++j)
            if (!(failed & (1u << j)))
                test[j] = trial;
        if (power(test, speed) <= resources.available_kw)
            lo = trial;
        else
            hi = trial;
    }
    for (unsigned i = 0; i < F11_STATIONS; ++i) {
        const double temperature = resources.winding_c[i];
        const double reserve = std::clamp((profile.trip_c - temperature) /
                                          (profile.trip_c - profile.warn_c), 0., 1.);
        if (reserve < 1.)
            report.derated_stations |= 1u << i;
        const double external = x.thrust_limits ? x.thrust_limits->upper_n[i] : 7000.;
        limits.upper_n[i] = failed & (1u << i) ? 0. : std::min(external, reserve * lo);
        report.thrust_ceiling_n += limits.upper_n[i];
    }
    return power(limits.upper_n, speed) <= resources.available_kw + 1.e-8;
}

struct RouteCost {
    double kwh{};
    bool captured{true}, usable{true};
};

void evaluate(RouteCost& cost, const F11Sense& m, const DiversionSite& site,
              double tas, double power_kw, double bank, double capture_radius) noexcept
{
    if (!cost.usable || !site.enabled) {
        cost.usable = false;
        return;
    }
    const double dn = site.north_m - m.nav.p[0], de = site.east_m - m.nav.p[1];
    const double distance = std::hypot(dn, de);
    if (distance <= capture_radius)
        return;
    cost.captured = false;
    const double wind = (m.wind[0] * dn + m.wind[1] * de) / distance;
    const double cross = (m.wind[0] * de - m.wind[1] * dn) / distance;
    const double ground = std::sqrt(std::max(0., tas * tas - cross * cross)) + wind;
    const double angle = std::abs(bearing_error(m, site));
    if (ground < 15. || std::abs(cross) >= tas || (bank < .01 && angle > .03)) {
        cost.usable = false;
        return;
    }
    const double turn_s = angle * tas / (F11_G * std::tan(std::max(.01, bank)));
    const double climb_s = std::abs(site.capture_height_m + m.nav.p[2]) / .75;
    const double seconds = turn_s + std::max(distance / ground, climb_s);
    cost.kwh = std::max(cost.kwh, transit_margin * seconds * power_kw / 3600.);
}

void steer(RateSample& lane, const DiversionSite& site, double target_tas, double bank_limit,
           double ceiling, double tilt, const PowerEnvelope& budget) noexcept
{
    const auto& m = lane.sense;
    const auto& q = m.nav.q;
    const double pitch = std::asin(std::clamp(2. * (q[0] * q[2] - q[1] * q[3]), -1., 1.));
    const double roll = std::atan2(2. * (q[0] * q[1] + q[2] * q[3]),
                                   1. - 2. * (q[1] * q[1] + q[2] * q[2]));
    const double north = m.nav.v[0] - m.wind[0], east = m.nav.v[1] - m.wind[1];
    const double climb = m.wind[2] - m.nav.v[2];
    const double horizontal = std::hypot(north, east);
    const double tas = std::hypot(horizontal, climb);
    const double up = std::clamp(.35 * (site.capture_height_m + m.nav.p[2]), -.75,
                                 std::min(.75, std::max(0., budget.maximum_climb_mps)));
    const double acceleration = std::clamp(.6 * (target_tas - tas), -1., 1.);
    const double thrust = (budget.drag_n + m.mass * (acceleration + F11_G * up / tas)) /
                          std::max(.9, std::cos(pitch));
    lane.forward_n = std::clamp(thrust, 0., ceiling * std::sin(tilt));
    lane.up_n = lane.forward_n * std::cos(tilt) / std::sin(tilt);
    const double normal = F11_G + std::clamp(1.2 * (up + m.nav.v[2]), -.65, .65);
    const double lift = m.mass * normal / std::max(.9, std::cos(roll)) -
                        lane.forward_n * std::sin(pitch) - lane.up_n * std::cos(pitch);
    const double cl = lift / (7. * m.density * m.speed * m.speed);
    const double gamma = std::atan2(climb, horizontal);
    const double pitch_target = std::clamp(gamma + (cl - .22) / 4., -.08, .20);
    const double bank = std::clamp(1.2 * bearing_error(m, site), -bank_limit, bank_limit);
    const double turn = F11_G * std::tan(roll) / tas;
    lane.target_rad_s = {std::clamp(2. * (bank - roll), -.25, .25) - turn * std::sin(pitch),
                         std::clamp(3.6 * (pitch_target - pitch), -.30, .30) +
                             turn * std::sin(roll) * std::cos(pitch),
                         turn * std::cos(roll) * std::cos(pitch)};
}
} // namespace

bool EmergencyCruise::start(const DiversionPlan& plan, const Actuators& last,
                            FrameNumber frame, Microseconds release) noexcept
{
    if (active_ || !plan.envelope.admits(plan.aircraft) || !last.valid_command() ||
        last.tilt_radians[0] < 1.46 || !plan.envelope.require_temperature ||
        !valid_site(plan.home) || !valid_site(plan.alternate) ||
        !(plan.handoff_m >= 450. && plan.handoff_m <= 5000.) ||
        !(plan.reserve_kwh >= 0. && plan.reserve_kwh <= 500.) ||
        !(plan.target_tas_mps >= 55. && plan.target_tas_mps <= 75.) ||
        !control_.start(Configuration::TiltSix, codec::pack(last), frame, {4800., 6200., 8700.}))
        return false;
    active_ = true;
    next_ = frame;
    release_ = release;
    previous_ = last;
    plan_ = plan;
    return true;
}

CruiseReport EmergencyCruise::step(const SensorFrame& x, const FaultEvidence& fault,
                                   const CruiseResources& resources) noexcept
{
    if (!active_ || next_ != x.number || release_ != x.release_us || !single(fault) ||
        fault.frame != next_ || resources.frame != next_ ||
        (fault_ && fault_ != fault.confirmed_axes) ||
        !(resources.remaining_kwh >= 0. && resources.remaining_kwh <= 1000.) ||
        !(resources.available_kw > 0. && resources.available_kw <= 4000.) ||
        (x.thrust_limits && !x.thrust_limits->valid()))
        return {};
    const unsigned mask = fault.voters & (voters_ ? voters_ : 7u);
    if (std::popcount(mask) < 2)
        return {};
    double hottest = -80.;
    for (double temperature : resources.winding_c) {
        if (!(temperature >= -80. && temperature <= 300.))
            return {};
        hottest = std::max(hottest, temperature);
    }
    auto samples = x;
    samples.thrust_limits.reset(); // failed motor may go straight to zero
    RateFrame frame{.frame = next_};
    double speed_bound = plan_.target_tas_mps;
    for (unsigned i = 0; i < lane_count; ++i) {
        if (!(mask & (1u << i)))
            continue;
        auto& s = samples.lanes[i];
        if (!s.qualified || s.frame != next_ || s.navigation.time_us != release_ ||
            s.air.time_us != release_ || s.readback_time_us != release_ ||
            !s.hottest_winding_c || !(*s.hottest_winding_c >= -80. && *s.hottest_winding_c <= 300.) ||
            (s.air.wind_time_us && *s.air.wind_time_us != release_))
            return {};
        s.hottest_winding_c = std::max(hottest, *s.hottest_winding_c);
        auto m = codec::estimate(s, plan_.aircraft, release_);
        if (!pilot::usable_measurement(&m))
            return {};
        m.unavailable = fault.motor_off;
        m.jammed = fault.tilt_jam;
        m.locked_surface = fault.surface_lock;
        frame.lane[i] = {next_, true, m};
        speed_bound = std::max(speed_bound, m.speed);
    }

    CruiseReport report{};
    report.envelope = assess_envelope(plan_.envelope, plan_.aircraft, samples, mask, previous_);
    const double tilt = previous_.tilt_radians[0];
    if (!report.envelope.allowed() || report.envelope.max_tilt_rad < tilt ||
        report.envelope.min_tilt_rad > tilt) {
        report.decision = CruiseDecision::EnvelopeStop;
        return report;
    }
    ThrustLimits limits{};
    report.decision = CruiseDecision::InsufficientPower;
    if (!capacity(x, resources, plan_.envelope, fault.motor_off, speed_bound, limits, report))
        return report;
    frame.limits = limits.encode();
    report.bank_limit_rad = report.envelope.hold() ? 0. : .20;
    std::array<PowerEnvelope, lane_count> budget{};
    for (unsigned i = 0; i < lane_count; ++i) {
        if (!frame.lane[i].fresh)
            continue;
        const auto& m = frame.lane[i].sense;
        if (power(samples.lanes[i].measured.thrust_newtons, speed_bound) > resources.available_kw)
            return report;
        const double tas = std::hypot(m.nav.v[0] - m.wind[0], m.nav.v[1] - m.wind[1],
                                      m.nav.v[2] - m.wind[2]);
        if (tas < 1.)
            return report;
        const double axial = std::min(1., m.speed / tas);
        const auto b = power_envelope({m.mass, m.density, tas, 0., 0.,
                                       report.thrust_ceiling_n * axial * std::sin(tilt), 0., axial});
        if (!b || !b->lift_available || !b->level_possible)
            return report;
        budget[i] = *b;
        report.minimum_tas_mps = std::max(report.minimum_tas_mps, b->minimum_tas_mps);
        const double ratio = b->minimum_tas_mps / tas;
        const double load = std::min(report.envelope.positive_load_g, 1. / (ratio * ratio));
        report.bank_limit_rad = std::min(report.bank_limit_rad, std::acos(1. / load));
    }
    RouteCost home{}, alternate{};
    const double target = std::max(plan_.target_tas_mps, report.minimum_tas_mps);
    for (const auto& s : frame.lane)
        if (s.fresh) {
            evaluate(home, s.sense, plan_.home, target, resources.available_kw, report.bank_limit_rad,
                     plan_.handoff_m);
            evaluate(alternate, s.sense, plan_.alternate, target, resources.available_kw,
                     report.bank_limit_rad, plan_.handoff_m);
        }
    const double available = resources.remaining_kwh - plan_.reserve_kwh;
    const bool can_home = home.usable && home.kwh <= available;
    const bool can_divert = alternate.usable && alternate.kwh <= available;
    // Prefer the shorter screened transit. Reconsider a latched choice
    // only when it becomes infeasible.
    const bool divert = destination_ == CruiseDecision::Divert || !can_home ||
        (destination_ == CruiseDecision::Invalid && can_divert && alternate.kwh < home.kwh);
    if (!can_home && !can_divert) {
        report.decision = CruiseDecision::ForcedLandingRequired;
        return report;
    }
    const bool use_alternate = divert && can_divert;
    const auto& cost = use_alternate ? alternate : home;
    report.estimated_kwh = cost.kwh;
    report.alternate_selected = use_alternate;
    if (cost.captured) {
        report.decision = CruiseDecision::HandoffRequired;
        return report;
    }
    for (unsigned i = 0; i < lane_count; ++i)
        if (frame.lane[i].fresh)
            steer(frame.lane[i], use_alternate ? plan_.alternate : plan_.home, target, report.bank_limit_rad,
                  report.thrust_ceiling_n, tilt, budget[i]);
    auto staged = control_;
    report.allocation = staged.step(frame, report.preview);
    if (report.allocation != PreviewStatus::Transient && report.allocation != PreviewStatus::Settled) {
        report.decision = CruiseDecision::ControlRejected;
        report.preview = {};
        return report;
    }
    previous_ = codec::unpack(report.preview.trial);
    control_ = staged;
    fault_ = fault.confirmed_axes;
    voters_ = report.preview.voters;
    ++next_;
    release_ += 5000u;
    destination_ = report.decision = use_alternate ? CruiseDecision::Divert : CruiseDecision::ReturnHome;
    return report;
}
} // namespace opentriplex
