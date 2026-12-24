// SPDX-License-Identifier: GPL-2.0-only
// Bridges from the Rust io state machine (rust/io/src/lib.rs) to the C++
// tooldata API. Compiled once and linked into both io and iov2.
#include "tooldata.hh"

extern "C" {
int io_bridge_tooldata_get(void *out, int idx)
{
    return (int)tooldata_get((CANON_TOOL_TABLE *)out, idx);
}
int io_bridge_tooldata_put(const void *in, int idx)
{
    return (int)tooldata_put(*(const CANON_TOOL_TABLE *)in, idx);
}
void io_bridge_tooldata_entry_init(void *out)
{
    *(CANON_TOOL_TABLE *)out = tooldata_entry_init();
}
int io_bridge_tooldata_load(const char *filename, char **ttcomments)
{
    return tooldata_load(filename, ttcomments);
}
int io_bridge_tooldata_save(const char *filename, char **ttcomments)
{
    return tooldata_save(filename, ttcomments);
}
int io_bridge_tooldata_db_notify(int notify, int toolno, int pocket,
                                 const void *tdata)
{
    return tooldata_db_notify((tool_notify_t)notify, toolno, pocket,
                              *(const CANON_TOOL_TABLE *)tdata);
}
int io_bridge_tooldata_last_index_get(void)
{
    return tooldata_last_index_get();
}
int io_bridge_tooldata_find_index_for_tool(int toolno)
{
    return tooldata_find_index_for_tool(toolno);
}
}
