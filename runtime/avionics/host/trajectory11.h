/* SPDX-License-Identifier: GPL-3.0-or-later
 * Host-only stream for comparing the committed SIL state. No port binding. */
#ifndef TRAJECTORY11_H
#define TRAJECTORY11_H
#include "mission11.h"
#ifdef __cplusplus
extern "C" {
#endif

bool trajectory11_open(void);
bool trajectory11_write(const M11Run *run);

#ifdef __cplusplus
}
#endif
#endif
