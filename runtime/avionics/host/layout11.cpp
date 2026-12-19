/* SPDX-License-Identifier: GPL-3.0-or-later
 * Inspect synthetic ABI dimensions on the compiler actually used. */
#include "mission_port11.h"
#include "sil11.h"
#include "binding11.h"
#include <stddef.h>
#include <stdio.h>
#ifndef P11_HOST
#error P11_HOST_ONLY
#endif
int main(void)
{
    printf("family_id=%u tick_ns=%u stack_units=%u stack_unit_bytes=%u priority=%u "
           "hm_code=%u process_id_bytes=%zu port_id_bytes=%zu message_size_bytes=%zu "
           "name_bytes=%zu process_attr_bytes=%zu entry_offset=%zu name_offset=%zu "
           "priority_offset=%zu hover_storage=%zu tilt_storage=%zu "
           "hover_image=%zu tilt_image=%zu review_bytes=%zu\n",
           (unsigned)P11_FAMILY_ID,(unsigned)P11_TICK_NS,(unsigned)P11_STACK_UNITS,
           (unsigned)P11_STACK_UNIT_BYTES,(unsigned)P11_PRIORITY,(unsigned)P11_HM_CODE,
           sizeof(PROCESS_ID_TYPE),sizeof(SAMPLING_PORT_ID_TYPE),sizeof(MESSAGE_SIZE_TYPE),
           sizeof(NAME_TYPE),sizeof(PROCESS_ATTRIBUTE_TYPE),
           offsetof(PROCESS_ATTRIBUTE_TYPE,ENTRY_POINT),offsetof(PROCESS_ATTRIBUTE_TYPE,NAME),
           offsetof(PROCESS_ATTRIBUTE_TYPE,BASE_PRIORITY),sizeof(S11Trial),sizeof(P11Mission),
           sizeof(T10Run),sizeof(M11Run),sizeof(P11Review));
    return 0;
}
