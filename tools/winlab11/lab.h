/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef OTF_LAB_H
#define OTF_LAB_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { const wchar_t *file; const char *digest; } Image;
typedef struct {
    const char *id, *group;
    unsigned image;
    const char *arguments;
    unsigned expected_exit;
    const char *expected;
    bool demo;
} Trial;
typedef struct {
    char line[65536];
    unsigned exit_code;
} Observation;
bool bind_images(const Image *images, size_t n);
bool invoke_trial(const Trial *t, Observation *o);
void unbind_images(void);
void write_text(const char *s);

#ifdef __cplusplus
}
#endif
#endif
