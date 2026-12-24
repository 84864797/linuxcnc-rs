// SPDX-License-Identifier: GPL-2.0-only
// C interface to rust/inifile/src/lib.rs (INI scanner core).
#ifndef INIFILE_RUST_H
#define INIFILE_RUST_H

#include <stddef.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif
int rust_inifile_find(FILE *fp, const char *tag, const char *section, int num,
                      char *out, size_t out_cap, int *lineno);
int rust_inifile_parse_int(const char *s, int *out);
int rust_inifile_parse_double(const char *s, double *out);
int rust_inifile_lookup_int(const void *pairs, const char *s, int *out);
int rust_inifile_lookup_double(const void *pairs, const char *s, double *out);
#ifdef __cplusplus
}
#endif
#endif
