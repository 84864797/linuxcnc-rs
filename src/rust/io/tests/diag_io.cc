// SPDX-License-Identifier: GPL-2.0-only
#include <filesystem>
#include <unistd.h>
// State-machine differential driver for the io/ioV2 migration.
// Compiled with -DVERSION=1|2, and with -DBASELINE to include the baseline
// ioControl source (IO_BASELINE_V1/V2 macro expands to its path).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <unistd.h>
#include "tooldata.hh"

#if defined(BASELINE)
#if VERSION == 1
#define main baseline_io_main
#include IO_BASELINE_V1
#undef main
#else
#define main baseline_io_main
#include IO_BASELINE_V2
#undef main
#endif
#else
#include "io_rust.h"
#endif

struct NPins {
    bool user_enable_out;
    bool emc_enable_in;
    bool user_request_enable;
    bool coolant_mist;
    bool coolant_flood;
    bool lube;
    bool lube_level;
    bool tool_prepare;
    bool tool_prepared;
    bool tool_change;
    bool tool_changed;
    bool emc_abort;
    bool emc_abort_ack;
    bool toolchanger_fault;
    bool toolchanger_fault_ack;
    bool start_change;
    bool start_change_ack;
    bool toolchanger_faulted;
    bool toolchanger_clear_fault;
    int tool_prep_pocket;
    int tool_from_pocket;
    int tool_prep_index;
    int tool_prep_number;
    int tool_number;
    int emc_reason;
    int toolchanger_reason;
    int state;
};

struct NStatus {
    int status;
    int command_type;
    int echo_serial_number;
    int heartbeat;
    int reason;
    int fault;
    int estop;
    int lube_on;
    int lube_level;
    int coolant_mist;
    int coolant_flood;
    int tool_in_spindle;
    int pocket_prepped;
    int tool_from_pocket;
};

struct NRuntime {
    int random;
    int proto;
    int tool_nml;
    int support_start_change;
    int toolchanger_reason;
    int db_mode;
};

static NPins P;
static NStatus S;
static NRuntime R;

#if !defined(BASELINE)
static char io_tool_table_file[256] = "diag.tbl";
static char *ttcomments[CANON_POCKETS_MAX];
static struct io_rust_pins io_pins;
static struct io_rust_status io_status;
static struct io_rust_runtime io_rt;
#endif

static void reset_table(int random)
{
    tooldata_reset();
    tooldata_add_init(1);
    CANON_TOOL_TABLE t = tooldata_entry_init();
    t.toolno = random ? 0 : -1;
    t.pocketno = 0;
    tooldata_put(t, 0);
    t = tooldata_entry_init();
    t.toolno = 5;
    t.pocketno = 1;
    tooldata_put(t, 1);
    t = tooldata_entry_init();
    t.toolno = 6;
    t.pocketno = 2;
    tooldata_put(t, 2);
    tooldata_last_index_set(2);
}

#if defined(BASELINE)
static void sync_in(void)
{
    emcioStatus.status = S.status;
    emcioStatus.command_type = (NMLTYPE)S.command_type;
    emcioStatus.echo_serial_number = S.echo_serial_number;
    emcioStatus.heartbeat = (uint32_t)S.heartbeat;
    emcioStatus.reason = S.reason;
    emcioStatus.fault = S.fault;
    emcioStatus.aux.estop = S.estop;
    emcioStatus.lube.on = S.lube_on;
    emcioStatus.lube.level = S.lube_level;
    emcioStatus.coolant.mist = S.coolant_mist;
    emcioStatus.coolant.flood = S.coolant_flood;
    emcioStatus.tool.toolInSpindle = S.tool_in_spindle;
    emcioStatus.tool.pocketPrepped = S.pocket_prepped;
    emcioStatus.tool.toolFromPocket = S.tool_from_pocket;
    random_toolchanger = R.random;
#if VERSION == 2
    proto = R.proto;
    toolchanger_reason = R.toolchanger_reason;
#endif
}

static void sync_out(void)
{
    S.status = emcioStatus.status;
    S.command_type = emcioStatus.command_type;
    S.echo_serial_number = emcioStatus.echo_serial_number;
    S.heartbeat = (int)emcioStatus.heartbeat;
    S.reason = emcioStatus.reason;
    S.fault = emcioStatus.fault;
    S.estop = emcioStatus.aux.estop;
    S.lube_on = emcioStatus.lube.on;
    S.lube_level = emcioStatus.lube.level;
    S.coolant_mist = emcioStatus.coolant.mist;
    S.coolant_flood = emcioStatus.coolant.flood;
    S.tool_in_spindle = emcioStatus.tool.toolInSpindle;
    S.pocket_prepped = emcioStatus.tool.pocketPrepped;
    S.tool_from_pocket = emcioStatus.tool.toolFromPocket;
#if VERSION == 2
    R.toolchanger_reason = toolchanger_reason;
#endif
}
#else
static void sync_in(void)
{
    io_status.status = S.status;
    io_status.command_type = S.command_type;
    io_status.echo_serial_number = S.echo_serial_number;
    io_status.heartbeat = S.heartbeat;
    io_status.reason = S.reason;
    io_status.fault = S.fault;
    io_status.estop = S.estop;
    io_status.lube_on = S.lube_on;
    io_status.lube_level = S.lube_level;
    io_status.coolant_mist = S.coolant_mist;
    io_status.coolant_flood = S.coolant_flood;
    io_status.tool_in_spindle = S.tool_in_spindle;
    io_status.pocket_prepped = S.pocket_prepped;
    io_status.tool_from_pocket = S.tool_from_pocket;
    io_rt.random = R.random;
    io_rt.proto = R.proto;
    io_rt.tool_nml = R.tool_nml;
    io_rt.support_start_change = R.support_start_change;
    io_rt.toolchanger_reason = R.toolchanger_reason;
    io_rt.db_mode = R.db_mode;
    io_rt.ttcomments = ttcomments;
    io_rt.tool_table_file = io_tool_table_file;
    io_rt.emc_debug = NULL;
}

static void sync_out(void)
{
    S.status = io_status.status;
    S.command_type = io_status.command_type;
    S.echo_serial_number = io_status.echo_serial_number;
    S.heartbeat = io_status.heartbeat;
    S.reason = io_status.reason;
    S.fault = io_status.fault;
    S.estop = io_status.estop;
    S.lube_on = io_status.lube_on;
    S.lube_level = io_status.lube_level;
    S.coolant_mist = io_status.coolant_mist;
    S.coolant_flood = io_status.coolant_flood;
    S.tool_in_spindle = io_status.tool_in_spindle;
    S.pocket_prepped = io_status.pocket_prepped;
    S.tool_from_pocket = io_status.tool_from_pocket;
    R.toolchanger_reason = io_rt.toolchanger_reason;
}
#endif

static void impl_setup(void)
{
    memset(&P, 0, sizeof P);
    memset(&S, 0, sizeof S);
#if defined(BASELINE)
    iocontrol_data = (iocontrol_str *)calloc(1, sizeof(iocontrol_str));
    iocontrol_data->user_enable_out = &P.user_enable_out;
    iocontrol_data->emc_enable_in = &P.emc_enable_in;
    iocontrol_data->user_request_enable = &P.user_request_enable;
    iocontrol_data->coolant_mist = &P.coolant_mist;
    iocontrol_data->coolant_flood = &P.coolant_flood;
    iocontrol_data->lube = &P.lube;
    iocontrol_data->lube_level = &P.lube_level;
    iocontrol_data->tool_prepare = &P.tool_prepare;
    iocontrol_data->tool_prep_pocket = &P.tool_prep_pocket;
#if VERSION == 1
    iocontrol_data->tool_from_pocket = &P.tool_from_pocket;
#endif
    iocontrol_data->tool_prep_index = &P.tool_prep_index;
    iocontrol_data->tool_prep_number = &P.tool_prep_number;
    iocontrol_data->tool_number = &P.tool_number;
    iocontrol_data->tool_prepared = &P.tool_prepared;
    iocontrol_data->tool_change = &P.tool_change;
    iocontrol_data->tool_changed = &P.tool_changed;
#if VERSION == 2
    iocontrol_data->emc_abort = &P.emc_abort;
    iocontrol_data->emc_abort_ack = &P.emc_abort_ack;
    iocontrol_data->emc_reason = &P.emc_reason;
    iocontrol_data->toolchanger_fault = &P.toolchanger_fault;
    iocontrol_data->toolchanger_fault_ack = &P.toolchanger_fault_ack;
    iocontrol_data->toolchanger_reason = &P.toolchanger_reason;
    iocontrol_data->start_change = &P.start_change;
    iocontrol_data->start_change_ack = &P.start_change_ack;
    iocontrol_data->toolchanger_faulted = &P.toolchanger_faulted;
    iocontrol_data->toolchanger_clear_fault = &P.toolchanger_clear_fault;
    iocontrol_data->state = &P.state;
    progname = "diag";
#endif
    strcpy(io_tool_table_file, "diag.tbl");
    for (int i = 0; i < CANON_POCKETS_MAX; i++) {
        ttcomments[i] = (char *)calloc(1, CANON_TOOL_ENTRY_LEN);
    }
#else
    memset(&io_pins, 0, sizeof io_pins);
    io_pins.user_enable_out = &P.user_enable_out;
    io_pins.emc_enable_in = &P.emc_enable_in;
    io_pins.user_request_enable = &P.user_request_enable;
    io_pins.coolant_mist = &P.coolant_mist;
    io_pins.coolant_flood = &P.coolant_flood;
    io_pins.lube = &P.lube;
    io_pins.lube_level = &P.lube_level;
    io_pins.tool_prepare = &P.tool_prepare;
    io_pins.tool_prep_pocket = &P.tool_prep_pocket;
    io_pins.tool_from_pocket = &P.tool_from_pocket;
    io_pins.tool_prep_index = &P.tool_prep_index;
    io_pins.tool_prep_number = &P.tool_prep_number;
    io_pins.tool_number = &P.tool_number;
    io_pins.tool_prepared = &P.tool_prepared;
    io_pins.tool_change = &P.tool_change;
    io_pins.tool_changed = &P.tool_changed;
    io_pins.emc_abort = &P.emc_abort;
    io_pins.emc_abort_ack = &P.emc_abort_ack;
    io_pins.emc_reason = &P.emc_reason;
    io_pins.toolchanger_fault = &P.toolchanger_fault;
    io_pins.toolchanger_fault_ack = &P.toolchanger_fault_ack;
    io_pins.toolchanger_reason = &P.toolchanger_reason;
    io_pins.start_change = &P.start_change;
    io_pins.start_change_ack = &P.start_change_ack;
    io_pins.toolchanger_faulted = &P.toolchanger_faulted;
    io_pins.toolchanger_clear_fault = &P.toolchanger_clear_fault;
    io_pins.state = &P.state;
    strcpy(io_tool_table_file, "diag.tbl");
    for (int i = 0; i < CANON_POCKETS_MAX; i++) {
        ttcomments[i] = (char *)calloc(1, CANON_TOOL_ENTRY_LEN);
    }
#endif
}

static void impl_apply(void)
{
#if defined(BASELINE)
    random_toolchanger = R.random;
#if VERSION == 2
    proto = R.proto;
    toolchanger_reason = R.toolchanger_reason;
#endif
#else
    io_rt.random = R.random;
    io_rt.proto = R.proto;
    io_rt.tool_nml = R.tool_nml;
    io_rt.support_start_change = R.support_start_change;
    io_rt.toolchanger_reason = R.toolchanger_reason;
    io_rt.db_mode = R.db_mode;
    io_rt.ttcomments = ttcomments;
    io_rt.tool_table_file = io_tool_table_file;
#endif
}

static void impl_initial_tooldata(void)
{
#if defined(BASELINE)
    if (!random_toolchanger) {
        ttcomments[0][0] = '\0';
        CANON_TOOL_TABLE tdata = tooldata_entry_init();
        tdata.pocketno = 0;
        tdata.toolno = -1;
        if (tooldata_put(tdata, 0) != IDX_OK) {
        }
    }
#else
    impl_apply();
    rust_io_initial_tooldata(&io_rt);
#endif
}

static int impl_init_state(void)
{
#if defined(BASELINE)
    sync_in();
    emcioStatus.aux.estop = 1;
    emcioStatus.tool.pocketPrepped = -1;
    if (random_toolchanger) {
        CANON_TOOL_TABLE tdata;
        if (tooldata_get(&tdata, 0) != IDX_OK) {
            return -1;
        }
        emcioStatus.tool.toolInSpindle = tdata.toolno;
    } else {
        emcioStatus.tool.toolInSpindle = 0;
    }
    emcioStatus.coolant.mist = 0;
    emcioStatus.coolant.flood = 0;
    emcioStatus.lube.on = 0;
    emcioStatus.lube.level = 1;
#if VERSION == 1
    *(iocontrol_data->tool_number) = emcioStatus.tool.toolInSpindle;
#endif
    sync_out();
    return 0;
#else
    sync_in();
    impl_apply();
    int r = rust_io_init_state(&io_pins, &io_status, &io_rt);
    sync_out();
    return r;
#endif
}

#if VERSION == 1
static int impl_read_hal(void)
{
#if defined(BASELINE)
    sync_in();
    int r = read_hal_inputs();
    sync_out();
    return r;
#else
    sync_in();
    impl_apply();
    int r = rust_io_read_hal_inputs(&io_pins, &io_status, &io_rt);
    sync_out();
    return r != 0 ? 1 : 0;
#endif
}

static int impl_read_tool(void)
{
#if defined(BASELINE)
    sync_in();
    int r = read_tool_inputs();
    sync_out();
    return r;
#else
    sync_in();
    impl_apply();
    int r = rust_io_read_tool_inputs(&io_pins, &io_status, &io_rt);
    sync_out();
    return r;
#endif
}
#else
static int impl_read_inputs_v2(void)
{
#if defined(BASELINE)
    sync_in();
    int r = read_inputs();
    sync_out();
    return r;
#else
    sync_in();
    impl_apply();
    int a = rust_io_read_hal_inputs(&io_pins, &io_status, &io_rt);
    int b = rust_io_read_tool_inputs(&io_pins, &io_status, &io_rt);
    sync_out();
    return a | b;
#endif
}
#endif

static void impl_load_tool(int idx)
{
#if defined(BASELINE)
    sync_in();
    load_tool(idx);
    sync_out();
#else
    sync_in();
    impl_apply();
    rust_io_load_tool(idx, &io_status, &io_rt);
    sync_out();
#endif
}

static void impl_reload_tool_number(int toolno)
{
#if defined(BASELINE)
    sync_in();
    reload_tool_number(toolno);
    sync_out();
#else
    sync_in();
    impl_apply();
    rust_io_reload_tool_number(toolno, &io_status, &io_rt);
    sync_out();
#endif
}

static void dump(const char *tag)
{
    printf("%s S st=%d estop=%d lon=%d lvl=%d mist=%d flood=%d tis=%d prepped=%d fromp=%d fault=%d reason=%d ct=%d echo=%d hb=%d\n",
           tag, S.status, S.estop, S.lube_on, S.lube_level, S.coolant_mist,
           S.coolant_flood, S.tool_in_spindle, S.pocket_prepped, S.tool_from_pocket,
           S.fault, S.reason, S.command_type, S.echo_serial_number, S.heartbeat);
    printf("%s P enout=%d enin=%d req=%d cmist=%d cflood=%d lube=%d lubein=%d tprep=%d tprepd=%d tchg=%d tchgd=%d abort=%d abortack=%d abreason=%d fault=%d faultack=%d treason=%d start=%d startack=%d faulted=%d clearf=%d prepidx=%d preppocket=%d prepnum=%d tnum=%d fromp=%d state=%d\n",
           tag, P.user_enable_out, P.emc_enable_in, P.user_request_enable,
           P.coolant_mist, P.coolant_flood, P.lube, P.lube_level,
           P.tool_prepare, P.tool_prepared, P.tool_change, P.tool_changed,
           P.emc_abort, P.emc_abort_ack, P.emc_reason, P.toolchanger_fault,
           P.toolchanger_fault_ack, P.toolchanger_reason, P.start_change,
           P.start_change_ack, P.toolchanger_faulted, P.toolchanger_clear_fault,
           P.tool_prep_index, P.tool_prep_pocket, P.tool_prep_number,
           P.tool_number, P.tool_from_pocket, P.state);
    for (int i = 0; i < 3; i++) {
        CANON_TOOL_TABLE t;
        if (tooldata_get(&t, i) == IDX_OK) {
            printf("%s T%d tool=%d pocket=%d\n", tag, i, t.toolno, t.pocketno);
        } else {
            printf("%s T%d ERR\n", tag, i);
        }
    }
}

static void both_read_and_dump(const char *tag)
{
#if VERSION == 1
    int rh = impl_read_hal();
    printf("%s read_hal=%d\n", tag, rh);
    int rt = impl_read_tool();
    printf("%s read_tool=%d\n", tag, rt);
#else
    int r = impl_read_inputs_v2();
    // main() piggybacks fault/reason into emcioStatus after read_inputs
    S.fault = P.toolchanger_faulted;
    S.reason = R.toolchanger_reason;
    printf("%s read_inputs=%d\n", tag, r);
#endif
    dump(tag);
}

int main(int argc, char **argv)
{
    int random = argc > 1 ? atoi(argv[1]) : 0;
    printf("random=%d version=%d\n", random, VERSION);
    const char *tmp = getenv("TMPDIR");
    std::string dir = std::string(tmp ? tmp : "/tmp") + "/lcnc-io-XXXXXX";
    if (!mkdtemp(dir.data())) return 3;
    setenv("HOME", dir.c_str(), 1);

    if (chdir(dir.c_str()) != 0) return 3;
    R.random = random;
    R.proto = VERSION;
    R.tool_nml = 0;
    R.support_start_change = 0;
    R.toolchanger_reason = 0;
    R.db_mode = 0;

    tool_mmap_creator(NULL, random);
    tooldata_init(random != 0);
    tooldata_add_init(1);
    impl_setup();
    reset_table(random);
    impl_apply();
    impl_initial_tooldata();
    dump("after-initial");
    impl_apply();
    int r = impl_init_state();
    printf("init_state=%d\n", r);
    dump("after-init");

    P.emc_enable_in = false;
    P.lube_level = false;
    S.lube_level = 1;
    both_read_and_dump("hal-false");
    P.emc_enable_in = true;
    P.lube_level = true;
    both_read_and_dump("hal-true");

#if VERSION == 1
    P.tool_prep_index = 1;
    P.tool_prepare = true;
    P.tool_prepared = true;
    both_read_and_dump("prepare-complete");
    P.tool_change = true;
    P.tool_changed = true;
    both_read_and_dump("change-complete");
    impl_load_tool(2);
    dump("load-2");
    impl_reload_tool_number(5);
    dump("reload-5");
    impl_load_tool(0);
    dump("load-0");
#else
    P.toolchanger_fault = true;
    P.toolchanger_reason = 7;
    both_read_and_dump("fault");
    P.toolchanger_fault = false;
    P.toolchanger_clear_fault = true;
    both_read_and_dump("fault-clear");
    P.toolchanger_clear_fault = false;

    P.tool_prep_index = 1;
    P.tool_prepare = true;
    P.tool_prepared = false;
    both_read_and_dump("preparing");
    P.tool_prepared = true;
    both_read_and_dump("prepare-complete");
    P.tool_change = true;
    P.tool_changed = false;
    both_read_and_dump("changing");
    P.tool_changed = true;
    both_read_and_dump("change-complete");

    // fault asserted while a change is pending
    S.pocket_prepped = 1;
    P.tool_change = true;
    P.tool_changed = false;
    P.toolchanger_faulted = true;
    P.toolchanger_reason = 9;
    both_read_and_dump("change-fault");
    P.emc_abort_ack = true;
    both_read_and_dump("abort-ack");
    P.emc_abort_ack = false;
    P.start_change = true;
    P.start_change_ack = false;
    both_read_and_dump("start-change");
    P.start_change_ack = true;
    both_read_and_dump("start-change-ack");
    P.start_change_ack = false;

    impl_load_tool(2);
    dump("load-2");
    impl_reload_tool_number(5);
    dump("reload-5");
    impl_load_tool(0);
    dump("load-0");
#endif

    tool_mmap_close();
    if (chdir("/") != 0) return 3;
    std::filesystem::remove_all(dir);
    return 0;
}
