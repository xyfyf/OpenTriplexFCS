/* SPDX-License-Identifier: GPL-3.0-or-later
 * Compiled with values from the normalized project records. This validates
 * constants and a minimum data size. It does not inspect a linker map. */
#include "launch11.h"
#include "binding11.h"
#include <limits.h>

/* A numerically correct stack or priority constant can still be truncated by
 * a narrower attribute member in the actual C binding. */
#define P11_FIELD_MAX(x) _Generic((x), \
    signed char: SCHAR_MAX, unsigned char: UCHAR_MAX, \
    short: SHRT_MAX, unsigned short: USHRT_MAX, \
    int: INT_MAX, unsigned int: UINT_MAX, \
    long: LONG_MAX, unsigned long: ULONG_MAX, \
    long long: LLONG_MAX, unsigned long long: ULLONG_MAX, default: 0)
_Static_assert(P11_STACK_UNITS<=P11_FIELD_MAX(((PROCESS_ATTRIBUTE_TYPE *)0)->STACK_SIZE),
               "P11_STACK_FIELD_RANGE");
_Static_assert(P11_PRIORITY<=P11_FIELD_MAX(((PROCESS_ATTRIBUTE_TYPE *)0)->BASE_PRIORITY),
               "P11_PRIORITY_FIELD_RANGE");
_Static_assert(P11_HM_CODE>=0 && P11_HM_CODE<=P11_FIELD_MAX((ERROR_CODE_TYPE)0),
               "P11_ERROR_CODE_RANGE");
_Static_assert(sizeof(NAME_TYPE)>=sizeof "T11_SIL_REVIEW","P11_PORT_NAME");
_Static_assert(sizeof(((PROCESS_ATTRIBUTE_TYPE *)0)->NAME)>=sizeof "T11_SIL","P11_PROCESS_NAME");

_Static_assert(sizeof(PROCESS_ID_TYPE)==P11_REVIEW_PROCESS_ID_BYTES,"P11_REVIEW_PROCESS_ID_BYTES");
_Static_assert(sizeof(SAMPLING_PORT_ID_TYPE)==P11_REVIEW_PORT_ID_BYTES,"P11_REVIEW_PORT_ID_BYTES");
_Static_assert(sizeof(NAME_TYPE)==P11_REVIEW_NAME_BYTES,"P11_REVIEW_NAME_BYTES");
_Static_assert(sizeof(MESSAGE_SIZE_TYPE)==P11_REVIEW_MESSAGE_SIZE_BYTES,"P11_REVIEW_MESSAGE_SIZE_BYTES");
_Static_assert(P11_TICK_NS==P11_REVIEW_TICK_NS,"P11_REVIEW_TICK_NS");
_Static_assert(P11_PRIORITY==P11_REVIEW_PRIORITY,"P11_REVIEW_PRIORITY");
_Static_assert(P11_STACK_UNITS==P11_REVIEW_STACK_UNITS,"P11_REVIEW_STACK_UNITS");
_Static_assert(P11_STACK_UNIT_BYTES==P11_REVIEW_STACK_UNIT_BYTES,"P11_REVIEW_STACK_UNIT_BYTES");
_Static_assert(P11_HM_CODE==P11_REVIEW_HM_CODE,"P11_REVIEW_HM_CODE");
_Static_assert(sizeof(P11Images)<=P11_REVIEW_STATE_BYTES,"P11_REVIEW_STATE_BYTES");
_Static_assert(sizeof(P11Mission)<=P11_REVIEW_STATE_BYTES,"P11_REVIEW_STATE_BYTES");
_Static_assert(sizeof(S11Trial)<=P11_REVIEW_STATE_BYTES,"P11_REVIEW_STATE_BYTES");
_Static_assert(L11_PERIOD_NS==5000000&&L11_START_NS==250000&&L11_PREPARE_NS==3200000&&
               L11_FINISH_NS==3500000&&L11_SIZE==48&&L11_MAX_AGE_NS==2000000,"P11_REVIEW_PORT");
