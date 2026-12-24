/*
** This file is part of a refactor of internal tool data management.
**
** Copyright: 2021
** Author:    Dewey Garrett <dgarrett@panix.com>
**
** This program is free software; you can redistribute it and/or modify
** it under the terms of the GNU General Public License as published by
** the Free Software Foundation; either version 2 of the License, or
** (at your option) any later version.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
** GNU General Public License for more details.
**
** You should have received a copy of the GNU General Public License
** along with this program; if not, write to the Free Software
** Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
*/
#ifndef TOOLDATA_RUST_H
#define TOOLDATA_RUST_H

#include "tooldata.hh"
#include <stdio.h>

/* Module-level state owned by C, read and written by the Rust algorithms.
** Layout must match `struct ToolState` in rust/tooldata/src/lib.rs. */
struct tooldata_common_state {
    int is_random_toolchanger;
    int nonrandom_idx;
    int add_init_initialized;
    int db_mode;
};

#ifdef __cplusplus
extern "C" {
#endif
void rust_tooldata_entry_init(struct CANON_TOOL_TABLE *out);
void rust_tooldata_init(struct tooldata_common_state *state, int random_toolchanger);
void rust_tooldata_set_db(struct tooldata_common_state *state, int mode);
void rust_tooldata_add_init(struct tooldata_common_state *state, int nonrandom_start_idx);
int  rust_tooldata_read_entry(const char *input_line,
                              char *ttcomments[],
                              struct tooldata_common_state *state);
void rust_tooldata_format_toolline(int idx,
                                   int ignore_zero_values,
                                   const struct CANON_TOOL_TABLE *tdata,
                                   char *ttcomments[],
                                   char *formatted_line,
                                   int formatted_line_len,
                                   const struct tooldata_common_state *state);
int  rust_tooldata_load(const char *filename,
                        char *ttcomments[],
                        struct tooldata_common_state *state);
int rust_tooldata_db_message(int kind, int tool, int pocket, const CANON_TOOL_TABLE *entry,
                             char *out, size_t capacity);
int rust_tooldata_write(FILE *fp, char **comments, const struct tooldata_common_state *state);
int  rust_tooldata_save(const char *filename,
                        char *ttcomments[],
                        struct tooldata_common_state *state);
int  rust_tooldata_find_index(const struct CANON_TOOL_TABLE *table,
                              int count,
                              int toolno,
                              int random,
                              int zero_special);
#ifdef __cplusplus
}
#endif

#endif
