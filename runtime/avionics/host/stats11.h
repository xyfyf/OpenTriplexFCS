/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef STATS11_H
#define STATS11_H
void host_begin11(void);
void host_end11(void);
void host_report11(const char *scenario,unsigned fixture,unsigned frames);
#endif
