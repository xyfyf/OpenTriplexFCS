/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef OT_CASES12_H
#define OT_CASES12_H

#include "bench12.h"

typedef struct {
    const char *name;
    unsigned onset, span, lanes, node;
} S12Case;

#ifdef __cplusplus
extern "C" {
#endif
unsigned s12_count(void);
bool s12_lookup(const char *name, S12Case *out);
const char *s12_name(unsigned index);
bool s12_stimulus(const S12Case *scenario, unsigned frame, M11Input *input, B12Faults *faults);
#ifdef __cplusplus
}
#endif
#endif
