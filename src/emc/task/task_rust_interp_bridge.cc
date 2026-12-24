// SPDX-License-Identifier: GPL-2.0-only
// Interpreter ABI bridges for the Rust emctask.cc plan adapter functions
// (rust/task/src/lib.rs).  Only calls into the C++ interpreter object and
// canon helpers are kept here.
#include <cstdio>
#include <cstring>
#include "emc.hh"
#include "linuxcnc.h"
#include "rs274ngc_interp.hh"
#include "canon.hh"

extern InterpBase *pinterp;

extern "C" {
int task_rust_interp_open(const char *filename)
{
    return (*pinterp).open(filename);
}

int task_rust_interp_read(void)
{
    return (*pinterp).read();
}

int task_rust_interp_execute(const char *command)
{
    return (*pinterp).execute(command);
}

int task_rust_interp_execute_line(const char *command, int line)
{
    return (*pinterp).execute(command, line);
}

int task_rust_interp_synch(void)
{
    return (*pinterp).synch();
}

int task_rust_interp_close(void)
{
    return (*pinterp).close();
}

int task_rust_interp_reset(void)
{
    return (*pinterp).reset();
}

int task_rust_interp_line(void)
{
    return (*pinterp).line();
}

int task_rust_interp_call_level(void)
{
    return (*pinterp).call_level();
}

void task_rust_interp_command(char *dst)
{
    char buf[LINELEN];
    const char *s = (*pinterp).command(buf, LINELEN);
    snprintf(dst, LINELEN, "%s", s ? s : "");
}

int task_rust_interp_on_abort(int reason, const char *message)
{
    return (*pinterp).on_abort(reason, message);
}

void task_rust_interp_exit(void)
{
    if (pinterp != 0) {
        (void)(*pinterp).exit();
    }
}

void task_rust_canon_finish(void)
{
    FINISH();
}

void task_rust_canon_set_optional_stop(int state)
{
    SET_OPTIONAL_PROGRAM_STOP(state != 0);
}

void task_rust_canon_set_block_delete(int state)
{
    SET_BLOCK_DELETE(state != 0);
}
}
