/* SPDX-License-Identifier: GPL-3.0-or-later
 * Vendor declarations, if available, remain in the external project. */
#ifndef BINDING11_H
#define BINDING11_H
#if defined(P11_VXWORKS653)==defined(P11_INTEGRITY178)
#error P11_SELECT_ONE_FAMILY
#endif
#if defined(P11_HOST) && defined(P11_EXTERNAL)
#error P11_NO_MIXED_BINDINGS
#elif defined(P11_HOST)
#include "host/fixture11.h"
#elif defined(P11_EXTERNAL)
#include <p11_project.h>
#if defined(OTF11_REPLAY_MATH)
#error OTF11_REPLAY_HOST_ONLY
#endif
#if defined(P11_FIXTURE) || !defined(P11_MAPPING_REVIEWED) || P11_MAPPING_REVIEWED != 1
#error P11_EXTERNAL_REVIEW_REQUIRED
#endif
#else
#error P11_NO_IMPLICIT_FIXTURE
#endif
#if defined(P11_VXWORKS653) && P11_FAMILY_ID != 653
#error P11_WRONG_FAMILY
#elif defined(P11_INTEGRITY178) && P11_FAMILY_ID != 178
#error P11_WRONG_FAMILY
#endif
#if !defined(P11_TICK_NS) || !defined(P11_STACK_UNITS) || !defined(P11_PRIORITY) || !defined(P11_HM_CODE)
#error P11_PLATFORM_FIELDS_REQUIRED
#endif

#if !defined(P11_STACK_UNIT_BYTES) || P11_STACK_UNIT_BYTES < 1 || P11_STACK_UNIT_BYTES > 32
#error P11_STACK_UNITS_UNKNOWN
#endif
#if !defined(P11_UNSET_PORT_ID) || !defined(P11_UNSET_PROCESS_ID)
#error P11_UNUSED_ID_SENTINELS_REQUIRED
#endif

#include "services11.h"

/* A project's mapping header can translate service identifiers/types. A
 * signed 64-bit APEX time model with an exact fundamental tick is required. */
_Static_assert(sizeof(SYSTEM_TIME_TYPE)==8&&((SYSTEM_TIME_TYPE)-1)<0,"signed APEX time");
_Static_assert(P11_TICK_NS>0&&P11_TICK_NS<=1000,"tick outside experiment");
_Static_assert(L11_PERIOD_NS%P11_TICK_NS==0&&L11_PREPARE_NS%P11_TICK_NS==0&&
               L11_MAX_AGE_NS%P11_TICK_NS==0&&L11_FINISH_NS%P11_TICK_NS==0&&
               L11_START_NS%P11_TICK_NS==0,"inexact APEX timing");
_Static_assert(P11_PRIORITY>0&&P11_STACK_UNITS>0,"process resource fields");
#endif
