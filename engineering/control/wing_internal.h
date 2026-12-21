// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef OT_WING_INTERNAL_H
#define OT_WING_INTERNAL_H
#include "route.h"
#include <math.h>

namespace opentriplex
{
enum class LaunchConstraint;
}

namespace wing
{
constexpr double dt = .005, g = 9.80665, pi = 3.14159265358979323846;
constexpr double half_pi = pi / 2., area = 14., cl_limit = 1.08;
inline double clamp(double x, double lo, double hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}
inline bool ok(double x, double lo, double hi)
{
    return x >= lo && x <= hi;
}
inline bool bounded(double x, double limit)
{
    return ok(x, -limit, limit);
}
inline bool valid_cruise_split(const OtCruiseSplit& s)
{
    if (s.outer == 0. && s.middle == 0. && s.inner == 0.)
        return true;
    return ok(s.outer, .10, .50) && ok(s.middle, .10, .50) && ok(s.inner, .10, .50) &&
           fabs(s.outer + s.middle + s.inner - 1.) <= 1.e-12;
}
inline bool valid_envelope(const OtEnvelopeLimits& e)
{
    if (!e.active)
        return !e.hold && e.tilt_ceiling_rad == 0. && e.positive_load_g == 0.;
    return e.active == 1u && e.hold <= 1u && ok(e.tilt_ceiling_rad, 0., half_pi) &&
           ok(e.positive_load_g, 1., 4.) && (!e.hold || e.positive_load_g == 1.);
}
inline bool valid_projected_support(double fraction)
{
    return fraction == 0. || ok(fraction, .90, 1.);
}
inline bool valid_attitude_limits(const OtAttitudeLimits& x)
{
    return (x.roll_accel_rad_s2 == 0. && x.pitch_accel_rad_s2 == 0.) ||
           (ok(x.roll_accel_rad_s2, .10, 10.) && ok(x.pitch_accel_rad_s2, .10, 10.));
}
inline bool valid_moment_floor(const OtMomentFloor& floor, double support)
{
    if (floor.roll_nm == 0. && floor.pitch_nm == 0. && floor.yaw_nm == 0.)
        return !floor.coupled;
    return floor.coupled <= 1u && ok(support, .90, 1.) && ok(floor.roll_nm, .01, 1.e5) &&
           ok(floor.pitch_nm, .01, 1.e5) && ok(floor.yaw_nm, .01, 1.e5);
}
inline double ramp(double x, double low, double high)
{
    const double a = clamp((x - low) / (high - low), 0., 1.);
    return a * a * (3. - 2. * a);
}
inline double mix(double a, double b, double w)
{
    return a + w * (b - a);
}
inline double wrap(double x)
{
    return atan2(sin(x), cos(x));
}
inline unsigned increment(unsigned n, unsigned limit)
{
    return n < limit ? n + 1u : limit;
}

constexpr double lift_margin = 1.08, acquisition_margin = 1.18;
constexpr double max_tas_target = 77., max_crab = .34;
constexpr double speed_margin = 1.06;
constexpr double height_slope_peak = 1.875, height_accel_bound = 5.774;
constexpr double planned_turn_limit = 1.25; // leave part of 1.4 m/s^2 for capture

// Only the pilot may reconcile a terminal crossing. These decisions
// cannot release a brake or authorize hover above the speed threshold.
enum class ApproachCrossing {
    Local,
    BeginBraking,
    WaitForStop,
    WaitForBrake,
    BeginLeg,
    WaitForLeg
};
bool follow(const OtPlan *plan, OtCursor *cursor, const OtPosition *position, OtSetpoint *out,
            ApproachCrossing crossing, opentriplex::LaunchConstraint launch);

bool valid_flow(const OtFlowHistory& history);
bool valid_flow_report(const OtFlowProtection& report);
bool flow_pitch_matches(const OtFlowProtection& report, double measured_pitch);
bool flow_consistent(const OtWingCommand& command);
void protect_flow(OtWing& state, const OtWingInput& input, OtWingCommand& command, bool fresh);
void measure_airspeed(OtWing& s, const OtWingInput& x, OtWingCommand& y, bool fresh);
void predict_lift(const OtWing& s, const OtWingInput& x, OtWingCommand& y);
// Used only by the managed law when the proposed allocation limits transfer.
// Neither condition is a substitute for a physical readback.
enum class AllocationHold { None, Tilt, Support, Moments };
// Optional capture for the vector controller. Scalar wing clients
// continue to use the last accepted axial and pitch deficits.
struct EnergyRetained {
    double power_w_kg{}, balance_mps{};
};
bool advance_wing(OtWing *state, const OtWingInput *input, OtWingCommand *out, AllocationHold hold,
                  EnergyRetained *retained = nullptr);
void airspeed_reference(const OtWing& s, const OtWingInput& x, OtWingCommand& y);
bool energy(OtWing& s, const OtWingInput& x, OtWingCommand& y, bool fresh,
            EnergyRetained *retained = nullptr);
bool reserve_turn_authority(OtWing& s, const OtWingInput& x, OtWingCommand& y);
double lift_limited_turn(const OtWingLoad& load, double budget, double bank_fraction,
                         double positive_load_g = 0.) noexcept;
bool load_consistent(const OtWingCommand& y);
double coordinated_yaw_rate(const OtTrackSample& sample, double lateral, double longitudinal = 0.);
bool preview_turn(const OtPlan& plan, OtCursor& cursor, double progress, OtTurnPreview& turn);
bool valid_preview(const OtFlightRequest& request);
bool capture(double& value, double& rate, double target, double target_rate, double peak,
             double limit, double lower, double upper);
// Shed the published acceleration without starting an opposite ramp.
void release_acceleration(double& speed, double& acceleration) noexcept;
bool guided_track(const OtPath& path, const OtTrackSample& sample, const OtTurnPreview& turn,
                  OtTrack& result);
} // namespace wing
#endif
