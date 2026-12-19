/* SPDX-License-Identifier: GPL-3.0-or-later
 * Compiled with values from the normalized project records. This validates
 * constants and a minimum data size. It does not inspect a linker map. */
#include "launch11.h"
#include "binding11.h"
#include <limits>

/* A numerically correct stack or priority constant can still be truncated by
 * a narrower attribute member in the actual C binding. */
template<class T> constexpr bool fits(unsigned long long value)
{
    return std::numeric_limits<T>::is_integer &&
           value<=static_cast<unsigned long long>(std::numeric_limits<T>::max());
}
static_assert(fits<decltype(PROCESS_ATTRIBUTE_TYPE::STACK_SIZE)>(P11_STACK_UNITS),"P11_STACK_FIELD_RANGE");
static_assert(fits<decltype(PROCESS_ATTRIBUTE_TYPE::BASE_PRIORITY)>(P11_PRIORITY),"P11_PRIORITY_FIELD_RANGE");
static_assert(P11_HM_CODE>=0&&fits<ERROR_CODE_TYPE>(P11_HM_CODE),"P11_ERROR_CODE_RANGE");
static_assert(sizeof(NAME_TYPE)>=sizeof "T11_SIL_REVIEW","P11_PORT_NAME");
static_assert(sizeof(PROCESS_ATTRIBUTE_TYPE::NAME)>=sizeof "T11_SIL","P11_PROCESS_NAME");

static_assert(sizeof(PROCESS_ID_TYPE)==P11_REVIEW_PROCESS_ID_BYTES,"P11_REVIEW_PROCESS_ID_BYTES");
static_assert(sizeof(SAMPLING_PORT_ID_TYPE)==P11_REVIEW_PORT_ID_BYTES,"P11_REVIEW_PORT_ID_BYTES");
static_assert(sizeof(NAME_TYPE)==P11_REVIEW_NAME_BYTES,"P11_REVIEW_NAME_BYTES");
static_assert(sizeof(MESSAGE_SIZE_TYPE)==P11_REVIEW_MESSAGE_SIZE_BYTES,"P11_REVIEW_MESSAGE_SIZE_BYTES");
static_assert(P11_TICK_NS==P11_REVIEW_TICK_NS,"P11_REVIEW_TICK_NS");
static_assert(P11_PRIORITY==P11_REVIEW_PRIORITY,"P11_REVIEW_PRIORITY");
static_assert(P11_STACK_UNITS==P11_REVIEW_STACK_UNITS,"P11_REVIEW_STACK_UNITS");
static_assert(P11_STACK_UNIT_BYTES==P11_REVIEW_STACK_UNIT_BYTES,"P11_REVIEW_STACK_UNIT_BYTES");
static_assert(P11_HM_CODE==P11_REVIEW_HM_CODE,"P11_REVIEW_HM_CODE");
static_assert(sizeof(P11Images)<=P11_REVIEW_STATE_BYTES,"P11_REVIEW_STATE_BYTES");
static_assert(sizeof(P11Mission)<=P11_REVIEW_STATE_BYTES,"P11_REVIEW_STATE_BYTES");
static_assert(sizeof(S11Trial)<=P11_REVIEW_STATE_BYTES,"P11_REVIEW_STATE_BYTES");
static_assert(L11_PERIOD_NS==5000000&&L11_START_NS==250000&&L11_PREPARE_NS==3200000&&
               L11_FINISH_NS==3500000&&L11_SIZE==48&&L11_MAX_AGE_NS==2000000,"P11_REVIEW_PORT");
