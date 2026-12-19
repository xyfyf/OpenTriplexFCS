/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef FLIGHT_PROFILE11_H
#define FLIGHT_PROFILE11_H
#include "mission11.h"
#if defined(OT_RATE_PID) && OT_RATE_PID
bool f11_profile(M11Run *s, const M11Input *in, M11Record *r);
bool f11_abort_reference(const M11Run *s, M11Record *r);
F11Flight f11_flight_request(const M11Run *s, const M11Record *r);
#endif
#endif
