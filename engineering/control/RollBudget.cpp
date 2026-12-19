// SPDX-License-Identifier: GPL-3.0-or-later
// 横向截获 / Conservative local acquisition bound in the mission tangent frame.
#include "RollBudget.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace opentriplex
{
namespace
{
constexpr double gravity = 9.80665;
constexpr double bank_limit_rad = .24;
constexpr double slew_limit_rad_s = .30;
constexpr double max_crab_rad = .34;
constexpr double min_forward_mps = 5.;
constexpr double horizon_s = 30.; // beyond this, no credit for reaching the corrective bank
constexpr double roundoff = 1.e-12;

bool valid(const RollBudgetInput& r) noexcept
{
    // Rotation to track coordinates preserves the norm. Each original
    // north/east wind component can be as large as 30 m/s.
    return std::abs(r.bank_rad) <= .70 && r.vertical_mps2 >= gravity &&
           r.vertical_mps2 <= gravity + 2. && r.roll_rate_rad_s >= 0. &&
           r.roll_rate_rad_s <= slew_limit_rad_s &&
           std::hypot(r.wind_along_mps, r.wind_across_mps) <= std::hypot(30., 30.) + roundoff;
}

void flag(TrackCaptureReport& result, CaptureLimit reason) noexcept
{
    result.flags |= static_cast<unsigned>(reason);
}

struct AirProjection {
    double measured{}, braking{};
};

AirProjection projection(const TrackCaptureInput& x, const RollBudgetInput& r) noexcept
{
    // Ground drift already contains wind. Wind changes the direction
    // of available lift, and must never be added to that drift again.
    const double forward = x.along_mps - r.wind_along_mps;
    if (forward <= 0.)
        return {};
    const double side = x.across_mps - r.wind_across_mps;
    const double measured = forward / std::hypot(forward, side);
    const double crosswind = std::abs(r.wind_across_mps);
    if (forward < min_forward_mps || crosswind > forward * std::tan(max_crab_rad) + roundoff)
        return {measured, 0.};
    // Use the worse projection between current air direction and the
    // air direction needed at zero cross-track ground velocity.
    const double aligned = forward / std::hypot(forward, crosswind);
    return {measured, std::min(measured, aligned)};
}

struct Response {
    double duration_s{}, extra_mps{}, extra_m{};
    bool exhausted{};
};

double roll_seconds(double angle, double rate) noexcept
{
    if (angle <= 0.)
        return 0.;
    return angle >= rate * horizon_s ? horizon_s : angle / rate;
}

Response response(const TrackCaptureInput& x, const RollBudgetInput& r, double measured,
                  double command_limit, RollBudget& result) noexcept
{
    // In this coordinate positive bank closes the edge under review.
    // Neutral is the bank sustaining the parallel arc, not wings level.
    const double sign = result.capture.edge_sign;
    const double bank = sign * r.bank_rad;
    const double normal = r.vertical_mps2 * measured;
    const double turn = sign * result.capture.turn_mps2;
    const double trim = turn == 0. ? 0. : std::atan2(turn, normal);
    const double target = -std::atan2(command_limit, r.vertical_mps2);
    const double travel = std::max(0., bank - target);
    const double adverse = normal * std::tan(bank) - turn;
    result.outward_mps2 = adverse > roundoff ? adverse : 0.;
    const double reversal = result.outward_mps2 > 0. ? std::clamp(bank - trim, 0., travel) : 0.;
    const double rate = r.roll_rate_rad_s;
    const double total = roll_seconds(travel, rate);
    result.reverse_s = roll_seconds(reversal, rate);
    result.establish_s = total - result.reverse_s;

    // Reaction delay holds the measured adverse acceleration. During
    // reversal d(K tan(bank))/dt = -K rate sec²(bank) <= -K rate.
    // Integrate that affine upper bound exactly. From neutral to full
    // correction assume coasting, with no credit for partial braking.
    const double delay = x.response_s;
    const double t = result.reverse_s;
    const double a = result.outward_mps2;
    const double slope = normal * rate;
    const double delay_gain = a * delay;
    const double roll_gain = std::max(0., t * (a - .5 * slope * t));
    const double roll_extra = std::max(0., t * t * (.5 * a - slope * t / 6.));
    const double gain = delay_gain + roll_gain;
    const double extra =
        .5 * delay_gain * delay + delay_gain * total + roll_extra + roll_gain * result.establish_s;
    const double closing = sign * x.across_mps;
    result.drift_mps = std::max(0., closing + gain);
    // For initially inward drift, only charge displacement beyond the
    // starting position. A negative response cannot create extra room.
    result.delay_m = std::max(0., delay * (closing + .5 * delay_gain));
    result.roll_m = std::max(0., closing * (delay + total) + extra - result.delay_m);
    result.capture.response_m = result.delay_m + result.roll_m;
    if (result.capture.response_m > capture_distance_cap_m) {
        // The display ceiling exceeds the largest admissible edge distance.
        // Clipping cannot turn an overrun into a positive margin.
        flag(result.capture, CaptureLimit::Capped);
        result.delay_m = std::min(result.delay_m, capture_distance_cap_m);
        result.roll_m = capture_distance_cap_m - result.delay_m;
        result.capture.response_m = capture_distance_cap_m;
    }
    return {delay + total, gain, extra, travel > rate * horizon_s};
}

double max_closing(double room, double available, const Response& s) noexcept
{
    // Solve v*T + extra_m + (v + extra_mps)^2/(2*A) <= room for v >= 0.
    // The rationalized root avoids subtracting two nearly equal terms.
    const double rhs = 2. * available * (room - s.extra_m) - s.extra_mps * s.extra_mps;
    if (rhs <= 0. || available <= 0.)
        return 0.;
    const double offset = available * s.duration_s + s.extra_mps;
    return rhs / (std::sqrt(offset * offset + rhs) + offset);
}

double required(double energy, double divisor, double cap, TrackCaptureReport& y) noexcept
{
    if (divisor <= 0. || energy > cap * divisor) {
        flag(y, CaptureLimit::Capped);
        return cap;
    }
    return energy / divisor;
}

RollBudget assess_edge(const TrackCaptureInput& x, const RollBudgetInput& r, AirProjection air,
                       double turn, double side) noexcept
{
    RollBudget result{};
    result.wind_projection = air.braking;
    auto& y = result.capture;
    y.edge_sign = side;
    y.turn_mps2 = turn;
    const double command =
        std::min(x.lateral_limit_mps2, r.vertical_mps2 * std::tan(bank_limit_rad));
    const auto roll = response(x, r, air.measured, command, result);
    const double normal = command * air.braking;
    // On the inside edge the arc assists braking. On the outside
    // edge part of the same bank is already committed to the turn.
    y.available_mps2 = !roll.exhausted && normal > 0. ? std::max(0., normal + side * turn) : 0.;
    if (std::abs(x.error_m) > x.half_width_m)
        flag(y, CaptureLimit::Outside);
    if (x.along_mps <= 0. || x.along_mps - r.wind_along_mps < min_forward_mps)
        flag(y, CaptureLimit::NonForward);
    if (std::abs(turn) > normal)
        flag(y, CaptureLimit::TurnLimit);
    if (roll.exhausted)
        flag(y, CaptureLimit::Capped);
    if (y.available_mps2 == 0.)
        flag(y, CaptureLimit::NoAuthority);

    const double room = x.half_width_m - side * x.error_m;
    const double remaining = room - y.response_m;
    const bool outward = side * x.error_m >= 0.;
    // Keep the measured outward component even if opposite bank
    // threatens the other edge later in the same response interval.
    if (std::copysign(1., x.across_mps) * x.error_m >= 0.)
        y.outward_mps = std::abs(x.across_mps);
    y.max_closing_mps = max_closing(room, y.available_mps2, roll);
    if (result.drift_mps > 0.) {
        const double energy = .5 * result.drift_mps * result.drift_mps;
        if (remaining <= 0.)
            flag(y, CaptureLimit::Response);
        if (remaining <= 0. || y.available_mps2 <= 0. || energy > y.available_mps2 * remaining)
            flag(y, CaptureLimit::InsufficientRoom);
        y.stopping_m = required(energy, y.available_mps2, capture_distance_cap_m, y);
        y.required_mps2 = required(energy, remaining, capture_accel_cap_mps2, y);
    }
    y.margin_m = remaining - y.stopping_m;
    y.correction_mps2 = -side * y.required_mps2;
    // Map the required ground-normal force back to the bank command.
    // Losing the projection cannot manufacture a feasible correction.
    const double demand = y.turn_mps2 + y.correction_mps2;
    if (air.braking > 0. && !roll.exhausted)
        y.lateral_mps2 = std::clamp(demand / air.braking, -command, command);
    else
        y.lateral_mps2 =
            result.drift_mps > 0. ? -side * command : std::clamp(turn, -command, command);
    if (y.flags)
        y.status = CaptureStatus::Restricted;
    else if (result.drift_mps == 0.)
        y.status = CaptureStatus::Clear;
    else
        y.status = outward ? CaptureStatus::Correcting : CaptureStatus::Recovering;
    return result;
}

// If both edges can be lost, a larger eventual miss on the far side
// must not reverse the correction while the first edge is still closing.
// Credit the measured opposing bank only for this ordering test. The
// reported margins and the achievable acceleration remain unchanged.
bool first_edge_unavoidable(const TrackCaptureInput& x, const RollBudget& first,
                            const RollBudget& opposite) noexcept
{
    const double speed = first.capture.edge_sign * x.across_mps;
    if (speed <= 0.)
        return false;
    const double room = x.half_width_m - first.capture.edge_sign * x.error_m;
    if (room <= 0.)
        return true;
    const double brake = opposite.outward_mps2;
    // During the response interval a helpful bank may stop the drift
    // completely. Compare energy without dividing by a tiny acceleration.
    if (speed <= brake * x.response_s)
        return .5 * speed * speed > brake * room;
    const double after = speed - brake * x.response_s;
    const double remaining = room - .5 * (speed + after) * x.response_s;
    // Even instantaneous access to the stronger of measured and allowed
    // braking cannot prevent this first crossing. Ignore any extra time
    // that would be required to acquire that stronger bank.
    const double strongest = std::max(brake, first.capture.available_mps2);
    return remaining <= 0. || .5 * after * after > strongest * remaining;
}
} // namespace

RollBudgetInput roll_observation(double course, double bank, double vertical, double north,
                                 double east) noexcept
{
    // The rotated wind norm alone cannot reject an invalid source axis.
    // Preserve invalidity through the value-returning observation API.
    if (!(std::abs(course) <= std::numbers::pi && std::abs(north) <= 30. && std::abs(east) <= 30.))
        return {.vertical_mps2 = 0.};
    const double c = std::cos(course), s = std::sin(course);
    return {.bank_rad = bank,
            .vertical_mps2 = vertical,
            .wind_along_mps = north * c + east * s,
            .wind_across_mps = east * c - north * s};
}

RollBudget assess_roll_budget(const TrackCaptureInput& x, const RollBudgetInput& r) noexcept
{
    if (!valid(r))
        return {};
    const auto geometry = assess_track_capture(x);
    if (geometry.status == CaptureStatus::Invalid)
        return {.capture = geometry};
    const auto air = projection(x, r);
    const auto primary = assess_edge(x, r, air, geometry.turn_mps2, geometry.edge_sign);
    const auto other = assess_edge(x, r, air, geometry.turn_mps2, -geometry.edge_sign);
    // With a strong adverse bank the near edge may close again even if
    // the sample shows a small velocity towards the centreline.
    if (other.drift_mps == 0. ||
        (primary.drift_mps > 0. && primary.capture.margin_m <= other.capture.margin_m))
        return primary;
    if (primary.capture.has(CaptureLimit::InsufficientRoom) &&
        other.capture.has(CaptureLimit::InsufficientRoom) &&
        first_edge_unavoidable(x, primary, other))
        return primary;
    return other;
}
} // namespace opentriplex
