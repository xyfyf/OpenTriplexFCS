/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef STATS11_H
#define STATS11_H
#ifdef __cplusplus
extern "C" {
#endif

void host_begin11(void);
void host_end11(void);
void host_report11(const char *scenario,unsigned fixture,unsigned frames);

#ifdef __cplusplus
}
#endif
#endif
