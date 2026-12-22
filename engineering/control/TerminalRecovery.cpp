// SPDX-License-Identifier: GPL-3.0-or-later
#include "TerminalRecovery.hpp"
#include "FlightChecks.hpp"
#include "FlightCodec.hpp"
#include "ResponseModel.hpp"
#include <algorithm>
#include <bit>
#include <cmath>

namespace opentriplex
{
namespace
{
double clip(double v, double limit) noexcept { return std::clamp(v, -limit, limit); }

struct Track {
    double roll, pitch, forward, side, distance, cross, height;
};

Track observe(const F11Sense& m, const LandingPlan& p) noexcept
{
    const auto& n = m.nav;
    const auto& q = n.q;
    const double roll = std::atan2(2. * (q[0]*q[1]+q[2]*q[3]), 1. - 2. * (q[1]*q[1]+q[2]*q[2]));
    const double pitch = std::asin(clip(2. * (q[0]*q[2]-q[1]*q[3]), 1.));
    const double yaw = std::atan2(2. * (q[0]*q[3]+q[1]*q[2]), 1. - 2. * (q[2]*q[2]+q[3]*q[3]));
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double dn = p.north_m - n.p[0], de = p.east_m - n.p[1];
    return {roll, pitch, c*n.v[0]+s*n.v[1], c*n.v[1]-s*n.v[0],
            c*dn+s*de, c*de-s*dn, -n.p[2]};
}

double schedule(double speed) noexcept
{
    constexpr double knots[][2] = {{0.,0.},{8.,0.},{25.,.095},{35.,.18},{40.,.30},
                                    {45.,.47},{50.,.72},{55.,1.10},{60.,F11_HALF_PI}};
    for (unsigned i = 1; i < std::size(knots); ++i)
        if (speed <= knots[i][0]) {
            const auto& a = knots[i-1];
            const auto& b = knots[i];
            return std::lerp(a[1], b[1], (speed-a[0])/(b[0]-a[0]));
        }
    return F11_HALF_PI;
}

// Longitudinal force balance normal to the measured shaft. The lift
// approximation selects pitch only. Collective uses observed wing support.
double trim_pitch(double tilt, double gamma, double pressure_area,
                  double horizontal, double vertical) noexcept
{
    double lo = -.18, hi = std::min(.23, .225 + gamma);
    for (unsigned i = 0; i < 18; ++i) {
        const double pitch = .5 * (lo + hi);
        const double lift = pressure_area * std::clamp(.22 + 4.*(pitch-gamma), -.9, 1.2);
        const double error = (vertical-lift)*std::sin(tilt-pitch) - horizontal*std::cos(tilt-pitch);
        if (error > 0.)
            lo = pitch;
        else
            hi = pitch;
    }
    return .5 * (lo + hi);
}

void guide(RateSample& lane, const LandingPlan& plan, TerminalPhase phase, double escape,
           double prior, double minimum, double maximum, double& ax, double extra_up_n,
           double sink_limit) noexcept
{
    const auto& m = lane.sense;
    const auto t = observe(m, plan);
    const auto& p = plan.profile;
    const double brake = p.stop.deceleration_mps2;
    const double speed = std::min({60., std::sqrt(2.*brake*std::max(0., t.distance)),
                                   std::max(-2., .45*t.distance)});
    const double feed = speed > 2.*brake/.45 && speed < 60. ? brake : 0.;
    const double goal_ax = clip(.85*(speed-t.forward)-feed, 1.5);
    ax += clip(goal_ax-ax, p.stop.jerk_mps3*F11_DT);
    const double lookahead = std::max(4., 3.*std::abs(t.forward));
    const double course_error = std::atan2(t.cross, std::max(lookahead, t.distance));
    const double ay = clip(1.25*(clip(.45*course_error*lookahead, 2.)-t.side), 1.2);
    double up = clip(.55*(plan.approach_height_m-t.height), 1.);
    if (phase == TerminalPhase::Descent || phase == TerminalPhase::Flare)
        up = -std::min(sink_limit,std::clamp(.5*t.height, p.flare_mps, p.sink_mps));
    if (phase == TerminalPhase::GoAround || phase == TerminalPhase::EscapeHold)
        up = clip(.65*(escape-t.height), p.climb_mps);
    const double vertical = m.mass*(F11_G + clip(2.*(up + m.nav.v[2]), 1.6));
    const double qs = 7.*m.density*m.speed*m.speed;
    const double cl = qs > 1. ? clip(m.wing_fraction*m.mass*F11_G/qs, 1.2) : 0.;
    const double drag = qs*(.04 + .065*cl*cl + .95/14.);
    const double horizontal = m.mass*ax + drag;
    const double lift = m.mass*F11_G*m.wing_fraction + extra_up_n;
    const double gamma = std::atan2(m.wind[2]-m.nav.v[2], std::max(8., m.speed));
    double target{};
    if (tilting(p.type)) {
        const double goal = schedule(m.speed*std::sqrt(m.density/1.225));
        lane.return_tilt_rad = std::clamp(goal, std::max(minimum, prior-p.return_rate*F11_DT),
                                         std::min(maximum, prior));
        const double tilt = m.feedback.tilt[0];
        target = trim_pitch(tilt, gamma, qs, horizontal, vertical);
        const double angle = tilt-t.pitch;
        const double z = (vertical-lift)/std::cos(t.roll);
        const double projection = z*std::cos(angle) + horizontal*std::sin(angle);
        const double blend = std::clamp((tilt-.55)/.55, 0., 1.);
        const double force = std::clamp(std::lerp(z/std::max(.3,std::cos(angle)), projection, blend),
                                        0., 42000.);
        lane.forward_n = force*std::sin(tilt);
        lane.up_n = force*std::cos(tilt);
    } else {
        // Fixed lift and pusher axes can be commanded independently.
        target = clip(-std::min(0., horizontal)/(m.mass*F11_G), .16);
        lane.forward_n = std::clamp(horizontal*std::cos(t.pitch)+(vertical-lift)*std::sin(t.pitch),
                                    0., 14000.);
        lane.up_n = std::clamp(((vertical-lift)-lane.forward_n*std::sin(t.pitch)) /
                               (std::cos(t.pitch)*std::cos(t.roll)), 0., 28000.);
    }
    const double roll = std::atan2(ay, F11_G);
    const double yaw_rate = m.speed > 12. ? F11_G*std::tan(t.roll)/m.speed +
                            .8*std::atan2(t.side,m.speed) : 0.;
    lane.target_rad_s = {clip(3.*(roll-t.roll), .35)-yaw_rate*std::sin(t.pitch),
                         clip(3.6*(target-t.pitch), .35), yaw_rate};
}
} // namespace

std::optional<ForcedSite> select_forced_site(const LandingPlan& plan, const F11Sense& m,
        const std::array<DiversionSite, 3>& sites, double remaining) noexcept
{
    const auto& p = plan.profile;
    if (!p.valid() || !tilting(p.type) || !pilot::usable_measurement(&m) ||
        m.mass != plan.aircraft.mass_kg || !(remaining > 0. && remaining <= 1000.))
        return {};
    std::optional<ForcedSite> choice;
    for (unsigned i = 0; i < sites.size(); ++i) {
        const auto& site = sites[i];
        if (!site.enabled || !(std::abs(site.north_m) <= 10000. && std::abs(site.east_m) <= 5000. &&
                               site.capture_height_m >= 3. && site.capture_height_m <= 80.))
            continue;
        auto candidate = plan;
        candidate.north_m = site.north_m;
        candidate.east_m = site.east_m;
        const auto t = observe(m, candidate);
        const auto d = stopping_distance(p.stop, t.forward+p.stop.speed_margin_mps);
        if (!d || t.forward < 40. || t.forward > 65. || t.distance < d->total_m ||
            std::abs(t.cross) > 25. || std::abs(t.height-site.capture_height_m) > 2.)
            continue;
        const double seconds = (t.distance-d->total_m)/t.forward + d->increase_s + d->steady_s +
            d->release_s + p.stop.response_s + site.capture_height_m/p.sink_mps + 20.;
        const double budget = seconds*p.thermal.maximum_kw/3600.;
        if (budget <= remaining && (!choice || budget < choice->budget_kwh))
            choice = ForcedSite{i, t.distance, budget};
    }
    return choice;
}

bool RecoveryProfile::valid() const noexcept
{
    if (!thermal.valid() || !actuators.valid() || !valid_approach(stop, 60.) ||
        !(sink_mps >= .4 && sink_mps <= 1.5 && flare_mps >= .1 && flare_mps <= .35 &&
          climb_mps >= .5 && climb_mps <= 1.5))
        return false;
    for (unsigned i = 0; i < 3; ++i)
        if (!(gains[i] >= 1. && gains[i] <= 20. && inertia[i] >= 1. && inertia[i] <= 1.e6 &&
              inertia[i] <= inertia[(i+1)%3]+inertia[(i+2)%3]))
            return false;
    return (tilting(type) && return_rate >= .1 && return_rate <= .30) ||
           (type == Configuration::LiftFourCruiseTwo && return_rate == 0.);
}

bool TerminalRecovery::start(const LandingPlan& p, const Actuators& a, FrameNumber frame,
                             Microseconds release) noexcept
{
    const auto& c = p.profile;
    const auto& cg = p.aircraft.center_of_gravity_m;
    if (active_ || !c.valid() || !example_envelope.admits(p.aircraft) ||
        !(std::abs(p.north_m) <= 10000. && std::abs(p.east_m) <= 5000. &&
          p.approach_height_m >= 3. && p.approach_height_m <= 80. &&
          p.reserve_kwh >= 0. && p.reserve_kwh <= 500.) ||
        (tilting(c.type) && !a.valid_command()) ||
        (c.type != Configuration::TiltSix && (cg.forward != 0. || cg.right != 0. || cg.down != 0.)) ||
        !control_.start(c.type, codec::pack(a), frame, c.inertia, c.actuators, c.gains))
        return false;
    active_ = true;
    plan_ = p;
    previous_ = a;
    next_ = frame;
    release_ = release;
    return true;
}

TerminalReport TerminalRecovery::step(const SensorFrame& x, const FaultEvidence& f,
                                       const ThermalReport& heat, PadObservation pad,
                                       std::optional<AssistFeedback> assist) noexcept
{
    TerminalReport r{};
    const auto& p = plan_.profile;
    const bool tilt = tilting(p.type);
    const bool assisted = p.type == Configuration::AssistedTilt;
    if (!active_ || phase_ == TerminalPhase::Rest || x.number != next_ || x.release_us != release_ ||
        f.frame != next_ || pad.frame != next_ || pad.weight_on_wheels > 7u ||
        f.voters > 7u || heat.frame != next_ || !heat.consistent(p.thermal) ||
        (x.thrust_limits && !x.thrust_limits->valid()))
        return r;
    if (assisted != assist.has_value() || (assist && (assist->frame != next_ ||
        !(assist->measured_n >= 0. && assist->measured_n <= assist_rating_n &&
          assist->available_n >= 0. && assist->available_n <= assist_rating_n &&
          assist->bus_limit_kw > 0. && assist->bus_limit_kw <= 4000.))))
        return r;
    unsigned lost = f.motor_off;
    if (assisted && f.state == IsolationState::Ambiguous && f.confirmed_axes < 64u &&
        std::popcount(f.confirmed_axes) == 2 && !f.motor_off && !f.tilt_jam && !f.surface_lock &&
        f.joint_motor_witnesses == f.voters) {
        lost = f.confirmed_axes;
    } else if (f.state == IsolationState::Ambiguous || std::popcount(f.confirmed_axes) > 1) {
        r.stop = TerminalStop::MultipleFaults;
        return r;
    } else if (f.state != IsolationState::Confirmed || f.tilt_jam || f.surface_lock ||
               !std::has_single_bit(lost) || lost >= 64u || lost != f.confirmed_axes)
        return r;
    if ((motor_ & lost) != motor_ || (phase_ == TerminalPhase::Unload && lost != motor_))
        return r;
    r.isolated_motors = lost;
    const unsigned mask = f.voters & (voters_ ? voters_ : 7u);
    if (std::popcount(mask) < 2)
        return r;
    if (heat.trips || !(heat.available_kw > 0. && heat.available_kw <= p.thermal.maximum_kw &&
        heat.draw_kw >= 0. && heat.draw_kw <= heat.available_kw &&
        heat.state.remaining_kwh > 0. && heat.state.remaining_kwh <= 1000.)) {
        r.stop = TerminalStop::Power;
        return r;
    }
    auto limits = heat.limits;
    double minimum_cap = 7000.;
    for (unsigned j = 0; j < 6; ++j) {
        if (x.thrust_limits)
            limits.upper_n[j] = std::min(limits.upper_n[j], x.thrust_limits->upper_n[j]);
        if (lost & (1u<<j))
            limits.upper_n[j] = 0.;
        else if (tilt || j < 4u)
            minimum_cap = std::min(minimum_cap, limits.upper_n[j]);
    }
    r.required_station_n = required_n_;
    double trim_kw = trim_kw_;
    if (lost != motor_) {
        const auto& a = plan_.aircraft;
        if (assisted) {
            const auto trim = assisted_trim(a.mass_kg, lost, assist_hold_n);
            if (!trim.balanced) {
                r.stop = TerminalStop::NoHoverTrim;
                return r;
            }
            r.required_station_n = trim.peak_n;
            trim_kw = trim.power_kw;
        } else if (tilt) {
            F11Hover h{};
            if (!f11_hover(a.mass_kg, a.center_of_gravity_m.forward, a.center_of_gravity_m.right,
                           f.motor_off, 7000., &h))
                return r;
            r.required_station_n = h.cap_required;
        } else {
            if (f.motor_off & 15u) {
                r.stop = TerminalStop::NoHoverTrim;
                return r;
            }
            r.required_station_n = a.mass_kg*F11_G/4.;
        }
    }
    const double capacity = assist ? std::min(heat.available_kw, assist->bus_limit_kw) : heat.available_kw;
    if (trim_kw > capacity || heat.draw_kw > capacity ||
        (assist && std::min(assist->available_n,heat.assist_limit_n) < assist_hold_n)) {
        r.stop = TerminalStop::Power;
        return r;
    }
    if (r.required_station_n > minimum_cap) {
        r.stop = TerminalStop::NoHoverTrim;
        return r;
    }

    RateFrame rates{.frame = next_, .limits = limits.encode()};
    bool captured = true, flare = true, safe = true, escape = true, displaced = false, quiet = true;
    double height{}, minimum{}, maximum = F11_HALF_PI;
    for (unsigned i = 0; i < 3; ++i) {
        if (!(mask & (1u<<i)))
            continue;
        const auto& s = x.lanes[i];
        const auto& nav = s.navigation;
        if (!s.qualified || s.frame != next_ || nav.time_us != release_ || s.air.time_us != release_ ||
            s.air.wind_time_us != release_ || s.readback_time_us != release_ ||
            !nav.clearance || nav.clearance->time_us != release_ || !s.hottest_winding_c ||
            !(*s.hottest_winding_c >= -80. && *s.hottest_winding_c < 110.))
            return r;
        auto m = codec::estimate(s, plan_.aircraft, release_);
        if (!pilot::usable_measurement(&m) || !dynamic::axes_valid(p.type, m.feedback))
            return r;
        m.unavailable = lost;
        rates.lane[i] = {next_, true, m};
        const auto t = observe(m, plan_);
        if (!(nav.clearance->vertical_m >= 0. && std::abs(nav.clearance->vertical_m-t.height) <= .35)) {
            r.stop = TerminalStop::CommonBias;
            return r;
        }
        if (*s.hottest_winding_c > *std::max_element(heat.state.motor_c.begin(),
                                                    heat.state.motor_c.end()) + 2. &&
            *s.hottest_winding_c >= p.thermal.motor.warn_c) {
            r.stop = TerminalStop::Power;
            return r;
        }
        if (std::abs(t.roll) > .4 || std::abs(t.pitch) > .32 || t.height < -.2 ||
            t.height > 85. || (!tilt && m.speed > 8.)) {
            r.stop = TerminalStop::OutsideEnvelope;
            return r;
        }
        if (!motor_ && t.forward > 2.) {
            const auto stop = stopping_distance(p.stop, t.forward+p.stop.speed_margin_mps);
            if (!stop)
                return r;
            r.required_distance_m = std::max(r.required_distance_m, stop->total_m);
            if (t.distance < stop->total_m || std::abs(t.cross) > 25.) {
                r.stop = TerminalStop::TooLate;
                return r;
            }
        }
        const double offset = std::hypot(t.distance, t.cross), speed = std::hypot(t.forward, t.side);
        displaced |= offset > 1. || speed > .6;
        quiet &= speed < .1 && std::abs(m.nav.v[2]) < .1;
        for (double rate : m.nav.omega)
            quiet &= std::abs(rate) < .05;
        height = std::max(height, t.height);
        captured &= offset < .5 && speed < .25 && std::abs(m.nav.v[2]) < .2 &&
                    (!tilt || m.feedback.tilt[0] < .01) && std::abs(t.height-plan_.approach_height_m)<.4;
        flare &= t.height <= 3.;
        safe &= offset < 1. && speed < .5 && std::abs(t.roll) < .10 && std::abs(t.pitch) < .10 &&
                std::abs(m.nav.v[2]) < .5 && t.height < .1;
        escape &= std::abs(t.height-escape_height_) < .3 && std::abs(m.nav.v[2]) < .2;
    }
    if (tilt) {
        const auto env = assess_envelope(example_envelope, plan_.aircraft, x, mask, previous_);
        minimum = env.min_tilt_rad;
        maximum = env.max_tilt_rad;
        if (!env.allowed() || minimum > previous_.tilt_radians[0] ||
            maximum < previous_.tilt_radians[0]-p.return_rate*F11_DT) {
            r.stop = TerminalStop::OutsideEnvelope;
            return r;
        }
    }

    auto phase = phase_;
    const bool contact = std::popcount(pad.weight_on_wheels) >= 2;
    const bool forced = forced_ || pad.forced || heat.state.remaining_kwh <= plan_.reserve_kwh;
    unsigned dwell = dwell_;
    double target = escape_height_;
    if (contact || phase == TerminalPhase::Unload) {
        if (!contact || !safe || (phase != TerminalPhase::Flare && phase != TerminalPhase::Unload)) {
            r.stop = TerminalStop::UnsafeContact;
            return r;
        }
        if (phase != TerminalPhase::Unload)
            dwell = 0u;
        phase = TerminalPhase::Unload;
    } else if (phase == TerminalPhase::GoAround || phase == TerminalPhase::EscapeHold) {
        if (escape)
            phase = TerminalPhase::EscapeHold;
    } else if (!pad.clear || pad.abort || (displaced &&
               (phase == TerminalPhase::Descent || phase == TerminalPhase::Flare))) {
        if (forced || phase == TerminalPhase::Approach || height < 1.) {
            r.stop = TerminalStop::PadBlocked;
            return r;
        }
        target = std::clamp(height+4., 12., 84.);
        phase = TerminalPhase::GoAround;
    } else if (phase == TerminalPhase::Approach || phase == TerminalPhase::Capture) {
        dwell = captured ? dwell+1u : 0u;
        phase = !captured ? TerminalPhase::Approach :
                dwell < 100u ? TerminalPhase::Capture : TerminalPhase::Descent;
    } else if (flare)
        phase = TerminalPhase::Flare;

    auto control = control_;
    auto acceleration = acceleration_;
    auto vertical = vertical_;
    // Ramp into the sink reference. An immediate 1.3 m/s demand caused
    // a large temporary support deficit immediately after capture.
    const double sink_limit = assisted && phase == TerminalPhase::Descent ?
        std::min(p.sink_mps,descent_reference_+.33*F11_DT) : p.sink_mps;
    double assist_target{};
    if (assist) {
        // All supporters must be slow enough to bring in the central pair.
        // Command slew and a readback tracking test constrain the handover.
        double fastest{};
        for (const auto& lane : rates.lane)
            if (lane.fresh)
                fastest = std::max(fastest, lane.sense.speed);
        const double ratio = std::clamp((48.-fastest)/27., 0., 1.);
        const double goal = phase == TerminalPhase::Unload ? 0. :
                            assist_hold_n*ratio*ratio*(3.-2.*ratio);
        const double step = phase == TerminalPhase::Unload ? 200. : 15.;
        assist_target = assist_command_ + clip(goal-assist_command_, step);
        if (phase != TerminalPhase::Unload && std::abs(assist->measured_n-assist_command_) > 350.) {
            r.stop = TerminalStop::Power;
            return r;
        }
    }
    if (phase == TerminalPhase::Unload) {
        // Once supported by the pad, progressively scale the last voted
        // trim vector. An airborne moment solver would fight the ground.
        auto idle = previous_;
        const auto& thrust = idle.thrust_newtons;
        const double peak = *std::max_element(thrust.begin(), thrust.end());
        const double scale = peak > F11_THRUST_STEP_N ? 1. - F11_THRUST_STEP_N/peak : 0.;
        for (double& force : idle.thrust_newtons)
            force *= scale;
        if (limits.exceeded_by(idle))
            return r;
        r.preview.frame = next_;
        r.preview.voters = mask;
        r.preview.selected = static_cast<unsigned>(std::countr_zero(mask));
        r.preview.trial = codec::pack(idle);
    } else {
        for (unsigned i = 0; i < 3; ++i) {
            auto& lane = rates.lane[i];
            if (!lane.fresh)
                continue;
            // Predict between noisy fixes using the measured specific
            // force. Safety gates and voting still see raw navigation.
            const auto& nav = x.lanes[i].navigation;
            if (!nav.specific_force_mps2)
                return {};
            const auto& a = *nav.specific_force_mps2;
            const auto& q = nav.attitude;
            const double down = F11_G + 2.*(q.x*q.z-q.w*q.y)*a.forward +
                2.*(q.y*q.z+q.w*q.x)*a.right + (1.-2.*(q.x*q.x+q.y*q.y))*a.down;
            if (!(std::abs(down) < 30.))
                return {};
            auto& v = vertical[i];
            if (!motor_)
                v = {-nav.clearance->vertical_m, nav.velocity_mps.down};
            else {
                v.down += v.velocity*F11_DT;
                v.velocity += down*F11_DT;
                v.down += .025*(nav.position_m.down-v.down);
                v.velocity += .035*(nav.velocity_mps.down-v.velocity);
            }
            auto filtered = lane;
            double extra_up_n{};
            if (assist) {
                const double projection = 1.-2.*(q.x*q.x+q.y*q.y);
                extra_up_n = assist->measured_n*projection;
                // Keep aerodynamic measurements unchanged for the
                // independent support check and moment reconstruction.
                filtered.assist_support = std::min(assist_target, assist->measured_n)*
                                          projection/(lane.sense.mass*F11_G);
            }
            filtered.sense.nav.p[2] = v.down;
            filtered.sense.nav.v[2] = v.velocity;
            guide(filtered, plan_, phase, target, previous_.tilt_radians[0], minimum, maximum,
                  acceleration[i], extra_up_n, sink_limit);
            filtered.sense = lane.sense;
            lane = filtered;
        }
        r.allocation = control.step(rates, r.preview);
        if (!r.preview.voters || r.allocation == PreviewStatus::SupportShortfall) {
            r.stop = TerminalStop::NoAgreement;
            r.preview = {};
            return r;
        }
    }
    const auto& a = r.preview.trial;
    double zones[4]{}, kw{};
    for (const auto& lane : rates.lane)
        if (lane.fresh) {
            if (!f11_zone_power(0, 0, a.thrust, a.tilt, lane.sense.speed, zones))
                return {};
            kw = std::max(kw, zones[0]+zones[1]+zones[2]+zones[3]);
        }
    if (kw + assist_power(assist_target) > capacity) {
        r.stop = TerminalStop::Power;
        r.preview = {};
        return r;
    }
    if (phase == TerminalPhase::Unload) {
        bool idle = std::all_of(std::begin(a.thrust), std::end(a.thrust), [](double t){return t == 0.;});
        for (const auto& lane : rates.lane)
            if (lane.fresh)
                for (double thrust : lane.sense.feedback.thrust)
                    idle &= thrust < 5.;
        idle &= !assist || (assist_target == 0. && assist->measured_n < 5.);
        dwell = idle && quiet ? dwell+1u : 0u;
        if (dwell >= 40u)
            phase = TerminalPhase::Rest;
    }
    previous_ = codec::unpack(a);
    acceleration_ = acceleration;
    vertical_ = vertical;
    control_ = control;
    phase_ = r.phase = phase;
    forced_ = r.forced = forced;
    motor_ = lost;
    trim_kw_ = trim_kw;
    descent_reference_ = phase == TerminalPhase::Descent ? sink_limit : 0.;
    assist_command_ = r.assist_command_n = assist_target;
    required_n_ = r.required_station_n;
    voters_ = r.preview.voters;
    dwell_ = dwell;
    escape_height_ = target;
    ++next_;
    release_ += 5000u;
    r.stop = TerminalStop::None;
    return r;
}
} // namespace opentriplex
