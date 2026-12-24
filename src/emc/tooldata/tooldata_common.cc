/*
** This file is part of a refactor of internal  tool data management
** and incorporates work from removed files:
**     src/emc/ini/initool.cc
**     src/emc/rs274ngc/tool_parse.cc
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
**
** The tool table grammar, formatting, load/save loops and find_index logic
** live in rust/tooldata/src/lib.rs. C keeps the public ABI, the module state
** and the bridges to the storage backend (mmap or NML).
*/
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <unistd.h>
#include <limits.h>
#include <string.h>
#include <rtapi_string.h>
#include "tooldata.hh"
#include "tooldata_rust.h"

static struct tooldata_common_state td_state;

void tooldata_init(bool random_toolchanger)
{
    rust_tooldata_init(&td_state, random_toolchanger ? 1 : 0);
} // tooldata_init

struct CANON_TOOL_TABLE tooldata_entry_init()
{
    struct CANON_TOOL_TABLE tdata;
    rust_tooldata_entry_init(&tdata);
    return tdata;
} // tooldata_entry_init()

void tooldata_set_db(tooldb_t mode)
{
    rust_tooldata_set_db(&td_state, mode);
} //tooldata_set_db()

void tooldata_add_init(int nonrandom_start_idx)
{
    rust_tooldata_add_init(&td_state, nonrandom_start_idx);
} // tooldata_add_init()

int tooldata_read_entry(const char *input_line,
                        char *ttcomments[])
{
    return rust_tooldata_read_entry(input_line, ttcomments, &td_state);
} // tooldata_read_entry()

void tooldata_format_toolline (int idx,
                               bool ignore_zero_values,
                               CANON_TOOL_TABLE tdata,
                               char * ttcomments[],
                               char formatted_line[CANON_TOOL_ENTRY_LEN]
                               )
{
    rust_tooldata_format_toolline(idx,
                                  ignore_zero_values ? 1 : 0,
                                  &tdata,
                                  ttcomments,
                                  formatted_line,
                                  CANON_TOOL_ENTRY_LEN,
                                  &td_state);
} // tooldata_format_toolline()

int tooldata_load(const char *filename,
                  char *ttcomments[])
{
    return rust_tooldata_load(filename, ttcomments, &td_state);
} // tooldata_load()

int tooldata_save(const char *filename,
                  char *ttcomments[CANON_POCKETS_MAX])
{
    // Preserve symlink targets, hard links, devices and files owned by others.
    // For a regular, user-owned table publish only after a successful flush.
    const char *path = td_state.db_mode == DB_ACTIVE ? "./db_spindle.tbl" : filename;
    struct stat st;
    if ((td_state.db_mode == DB_ACTIVE && !td_state.is_random_toolchanger)
        || !path || lstat(path, &st) || !S_ISREG(st.st_mode)
        || st.st_nlink != 1 || st.st_uid != geteuid()) {
        return rust_tooldata_save(filename, ttcomments, &td_state);
    }
    if (access(path, W_OK)) return -1;
    char tmp[PATH_MAX];
    int n = snprintf(tmp, sizeof tmp, "%s.XXXXXX", path);
    if (n < 0 || n >= (int)sizeof tmp) return -1;
    int fd = mkstemp(tmp);
    if (fd < 0) return -1;
    FILE *fp = fdopen(fd, "w");
    if (!fp) {
        close(fd);
        unlink(tmp);
        return -1;
    }
    bool ok = rust_tooldata_write(fp, ttcomments, &td_state) == 0
              && fflush(fp) == 0 && fchmod(fd, st.st_mode & 0777) == 0
              && fsync(fd) == 0;
    if (fclose(fp) || !ok || rename(tmp, path)) {
        unlink(tmp);
        return -1;
    }
    return 0;
} // tooldata_save()

/* Storage bridges for the Rust algorithms. The storage backend (mmap or NML)
** provides tooldata_get/put/reset/last_index_set and the db_getall hook. */
#ifdef __cplusplus
extern "C" {
#endif
int tooldata_bridge_get(void *pdata, int idx)
{
    return (int)tooldata_get((CANON_TOOL_TABLE *)pdata, idx);
}
int tooldata_bridge_put(const void *pdata, int idx)
{
    return (int)tooldata_put(*(const CANON_TOOL_TABLE *)pdata, idx);
}
void tooldata_bridge_reset(void)
{
    tooldata_reset();
}
void tooldata_bridge_last_index_set(int idx)
{
    tooldata_last_index_set(idx);
}
int tooldata_bridge_db_getall(void)
{
    return tooldata_db_getall();
}
#ifdef __cplusplus
}
#endif
