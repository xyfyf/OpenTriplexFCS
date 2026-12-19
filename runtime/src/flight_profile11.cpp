/* SPDX-License-Identifier: GPL-3.0-or-later
 * Task references for measured conversion. Mission phase is an intent,
 * never evidence that the rotors, surfaces or wing are ready. */
#include "flight_profile11.h"
#include "tilt_internal.h"

#if defined(OT_RATE_PID) && OT_RATE_PID
#include "route.h"
static void height_change(M11Record *r, double elapsed, double duration, double metres)
{
    double u = bound(elapsed / duration, 0., 1.);
    /* Quintic position with zero end velocity and acceleration. */
    r->target.altitude += metres * u * u * u * (10. + u * (-15. + 6. * u));
    r->target.climb += metres * 30. * u * u * (1. - u) * (1. - u) / duration;
    r->climb_accel += metres * 60. * u * (1. - u) * (1. - 2. * u) / (duration * duration);
}

bool f11_profile(M11Run *s, const M11Input *in, M11Record *r)
{
    if (!valid(in->wing_climb, -6., 8.) || (!in->managed && in->wing_climb != 0.))
        return false;
    if (!s->next) {
        s->managed = in->managed;
        s->wing_climb = in->wing_climb;
        s->cruise_setting = in->cruise_mps;
    }
    if (s->managed != in->managed || s->wing_climb != in->wing_climb)
        return false;
    if (!s->managed)
        return true;
    if (s->cruise_setting != in->cruise_mps)
        return false;
    const double t = F11_DT * (double)r->frame;
    height_change(r, t - 54., 10., s->wing_climb);
    height_change(r, t - 65., 14., -s->wing_climb);
    return valid(r->target.altitude, 0., 80.) && valid(r->target.climb, -4., 4.) &&
           valid(r->climb_accel, -.5, .5);
}

bool f11_abort_reference(const M11Run *s, M11Record *r)
{
    if (!s || !r || r->frame < s->abort_frame || !valid(s->abort_height, 0., 80.) ||
        !valid(s->abort_speed, 0., 80.) || !valid(s->abort_accel, -3., 3.) ||
        !valid(s->abort_climb, -1.5, 1.5))
        return false;
    double t = (double)(r->frame - s->abort_frame) * F11_DT;
    OtBrake brake;
    if (!ot_brake(s->abort_speed, s->abort_accel, t, &brake))
        return false;
    const double capture = 7.;
    const double u = bound((double)(r->frame - s->abort_frame) * F11_DT / capture, 0., 1.);
    const double h = s->abort_height + s->abort_climb * capture * u * (1. - u + u * u / 3.);
    if (!valid(h, 0., 80.))
        return false;
    r->target = F11Target{.speed = brake.speed,
                          .acceleration = brake.acceleration,
                          .altitude = h,
                          .climb = s->abort_climb * (1. - u) * (1. - u)};
    r->climb_accel = -2. * s->abort_climb * (1. - u) / capture;
    return true;
}

F11Flight f11_flight_request(const M11Run *s, const M11Record *r)
{
    unsigned intent = OT_VERTICAL;
    switch (r->phase) {
    case M11_OUTBOUND:
        intent = OT_OUTBOUND;
        break;
    case M11_CRUISE:
        intent = OT_CRUISE;
        break;
    case M11_INBOUND:
        intent = OT_INBOUND;
        break;
    case M11_ABORT:
    case M11_FORWARD:
    case M11_RETAIN:
    case M11_FIXED:
        intent = OT_INHIBIT;
        break;
    default:
        break;
    }
    const F11Target *t = &r->target;
    F11Flight flight = {.previous = s->last_command,
                        .climb_accel =
                            intent == OT_INHIBIT && r->phase != M11_ABORT ? 0. : r->climb_accel};
    flight.request =
        OtFlightRequest{.frame = r->frame,
                        .intent = intent,
                        .path = {.kind = OT_TANGENT,
                                 .north = t->path_n,
                                 .east = t->path_e,
                                 .course = t->course,
                                 .curvature = t->speed > 1. ? t->course_rate / t->speed : 0.},
                        .heading_limit = .64};
    return flight;
}
#endif
