/********************************************************************
 * Description: IoControl.cc
 *           Simply accepts NML messages sent to the IO controller
 *           outputs those to a HAL pin,
 *           and sends back a "Done" message.
 *
 *
 *  ENABLE logic:  this module exports three HAL pins related to ENABLE.
 *  The first is emc-enable-in.  It is an input from the HAL, when FALSE,
 *  EMC will go into the STOPPED state (regardless of the state of
 *  the other two pins).  When it goes TRUE, EMC will go into the
 *  ESTOP_RESET state (also known as READY).
 *
 *  The second HAL pin is an output to the HAL.  It is controlled by
 *  the NML messages ESTOP_ON and ESTOP_OFF, which normally result from
 *  user actions at the GUI.  For the simplest system, loop user-enable-out
 *  back to emc-enable-in in the HAL.  The GUI controls user-enable-out, and EMC
 *  responds to that once it is looped back.
 *
 *  If external ESTOP inputs are desired, they can be
 *  used in a classicladder rung, in series with user-enable-out.
 *  It will look like this:
 *
 *  -----|UEO|-----|EEST|--+--|EEI|--+--(EEI)----
 *                         |         |
 *                         +--|URE|--+
 *  UEO=user-enable-out
 *  EEST=external ESTOP circuitry
 *  EEI=machine is enabled
 *  URE=user request enable
 *
 *  This will work like this: EMC will be enabled (by EEI, emc-enabled-in),
 *  only if UEO, EEST are closed when URE gets strobed.
 *  If any of UEO (user requested stop) or EEST (external estop) have been
 *  opened, then EEI will open as well.
 *  After restoring normal condition (UEO and EEST closed), an additional
 *  URE (user-request-enable) is needed, this is either sent by the GUI
 *  (using the EMC_AUX_ESTOP_RESET NML message), or by a hardware button
 *  connected to the ladder driving URE.
 *
 *  NML messages are sent usually from the user hitting F1 on the GUI.
 *
 *   Derived from a work by Fred Proctor & Will Shackleford
 *
 * Author:
 * License: GPL Version 2
 * System: Linux
 *
 * Copyright (c) 2004 All rights reserved.
 *
 * Last change: Michael Haberler 1/2011 - rework & add v2 protocol support
 ********************************************************************/

#include <stdio.h>
#include <sys/types.h>
#include <unistd.h>
#include <string.h>
#include <stdlib.h>
#include <signal.h>
#include <ctype.h>
#include <getopt.h>

#include "hal.h"                /* access to HAL functions/definitions */
#include "rtapi.h"                /* rtapi_print_msg */
#include "rcs.hh"                /* RCS_CMD_CHANNEL */
#include "emc.hh"                /* EMC NML */
#include "emc_nml.hh"
#include "emcglb.h"                /* EMC_NMLFILE, EMC_INIFILE, TOOL_TABLE_FILE */
#include "inifile.hh"                /* INIFILE */
#include "nml_oi.hh"
#include "timer.hh"
#include "rcs_print.hh"
#include <rtapi_string.h>
#include "tooldata.hh"
#include "io_rust.h"

static bool io_debug = 0;
#define UNEXPECTED_MSG fprintf(stderr,"UNEXPECTED %s %d\n",__FILE__,__LINE__);

static RCS_CMD_CHANNEL *emcioCommandBuffer = 0;
static RCS_CMD_MSG *emcioCommand = 0;
static RCS_STAT_CHANNEL *emcioStatusBuffer = 0;
static EMC_IO_STAT emcioStatus;
static NML *emcErrorBuffer = 0;

static char io_tool_table_file[LINELEN] = "tool.tbl"; // default
static char *ttcomments[CANON_POCKETS_MAX];
static int      random_toolchanger  = 0;
static tooldb_t io_db_mode          = DB_NOTUSED;
static char     db_program[LINELEN] = {0};

static int support_start_change = 0;
static const char *progname;

typedef enum {
    V1 = 1,
    V2 = 2
} version_t;
static int proto = V2;

// extend  EMC_IO_ABORT_REASON_ENUM from emc.hh
enum {
    EMC_ABORT_BY_TOOLCHANGER_FAULT = EMC_ABORT_USER + 1
};

static const char *strcs[] = { "invalid","RCS_DONE","RCS_EXEC","RCS_ERROR"};

// read_inputs() returns a mask of changes observed
enum {
    TI_PREPARING = 1,
    TI_PREPARE_COMPLETE = 2,
    TI_CHANGING = 4,
    TI_CHANGE_COMPLETE = 8,
    TI_TC_FAULT = 16,
    TI_TC_ABORT = 32,
    TI_EMC_ABORT_SIGNALED = 64,
    TI_EMC_ABORT_ACKED = 128,
    TI_ESTOP_CHANGED = 256,
    TI_LUBELEVEL_CHANGED = 512,
    TI_START_CHANGE = 1024,
    TI_START_CHANGE_ACKED = 2048
};

// iocontrol states. Reflected in state pin
typedef  enum {
    ST_IDLE = 0,
    ST_PREPARING = 1,
    ST_START_CHANGE = 2, // V2 only
    ST_CHANGING = 3,
    ST_WAIT_FOR_ABORT_ACK = 4, // V2 only
} iostate_t;
static const char *strstate[] = { "IDLE","PREPARING","START_CHANGE", "CHANGING","WAIT_FOR_ABORT_ACK"};


// predicates for testing toolchanger fault conditions
#define TC_FAULT  (*(iocontrol_data->toolchanger_faulted))
#define TC_HARDFAULT (TC_FAULT && (toolchanger_reason <= 0))
#define TC_SOFTFAULT (TC_FAULT && (toolchanger_reason > 0))

struct iocontrol_str {
    hal_bit_t *user_enable_out;        /* output, TRUE when EMC wants stop */
    hal_bit_t *emc_enable_in;        /* input, TRUE on any external stop */
    hal_bit_t *user_request_enable;        /* output, used to reset ENABLE latch */
    hal_bit_t *coolant_mist;        /* coolant mist output pin */
    hal_bit_t *coolant_flood;        /* coolant flood output pin */
    hal_bit_t *lube;                /* lube output pin */
    hal_bit_t *lube_level;        /* lube level input pin */

    // the following pins are needed for toolchanging
    //tool-prepare
    hal_bit_t *tool_prepare;        /* output, pin that notifies HAL it needs to prepare a tool */
    hal_s32_t *tool_prep_pocket;/* output, pin that holds the P word from the tool table entry matching the tool to be prepared,
                                   only valid when tool-prepare=TRUE */
    hal_s32_t *tool_prep_index; /* output, internal index (idx) of prepped tool above */
    hal_s32_t *tool_prep_number;/* output, pin that holds the tool number to be prepared, only valid when tool-prepare=TRUE */
    hal_s32_t *tool_number;     /* output, pin that holds the tool number currently in the spindle */
    hal_bit_t *tool_prepared;        /* input, pin that notifies that the tool has been prepared */
    //tool-change
    hal_bit_t *tool_change;        /* output, notifies a tool-change should happen (emc should be in the tool-change position) */
    hal_bit_t *tool_changed;        /* input, notifies tool has been changed */

    // v2 protocol
    // iocontrolv2 -> toolchanger
    hal_bit_t *emc_abort;         /* output, signals emc-originated abort to toolchanger */
    hal_bit_t *emc_abort_ack;         /* input, handshake line to acknowledge abort_tool_change */
    hal_s32_t *emc_reason;             /* output, convey cause for EMC-originated abort to toolchanger.
                                 * UI informational. Valid during emc-abort True.
                                 */
    // toolchanger -> iocontrolv2
    hal_bit_t *toolchanger_fault;        /* input, toolchanger signals fault . Always monitored.
                                         * A fault is recorded in the toolchange_faulted pin
                                         */
    hal_bit_t *toolchanger_fault_ack;        /* handshake line for above signal. will be set by iocontrol
                                         * after above fault line is recognized and deasserted when
                                         * toolchanger-fault drops. Toolchanger is free to interpret
                                         * the ack; reading the -ack lines assures fault has been
                                         * received and acted upon.
                                         */
    hal_s32_t *toolchanger_reason;         /* input, convey reason code for toolchanger-originated
                                            * fault to iocontrol. read during toolchanger-fault True.
                                            * on a toolchange abort, the reason is passed to EMC in the
                                            * emcioStat message.
                                            * a positive value causes an OperatorDisplay text
                                            * a negative value causes an OperatorError text
                                            * a zero value does not cause any display
                                            */

    hal_bit_t *start_change;              /* signal begin of M6 cycle even before move to toolchange
                                           * position starts
                                           */
    hal_bit_t *start_change_ack;          /* acknowledge line for start_change */

    // other:
    hal_bit_t *toolchanger_faulted;         /* output. signals toolchanger-faul line has toggled
                                         * The next M6 will abort if True.
                                         */
    hal_bit_t *toolchanger_clear_fault;        /* input. resets TC fault condition.
                                         * Deasserts toolchanger-faulted if toolchanger-fault is line False.
                                         * Usage: UI - e.g. 'clear TC fault' button
                                         */
    hal_s32_t *state;                         /* output. Internal state for debugging */

    // note: spindle control has been moved to motion
} *iocontrol_data;                        //pointer to the HAL-struct

static int comp_id;                                /* component ID */

/* state mirror between emcioStatus and rust/io/src/lib.rs */
static struct io_rust_pins io_pins;
static struct io_rust_status io_status;
static struct io_rust_runtime io_rt;
static struct io_rust_command io_cmd;

static void fill_rust_pins(void)
{
    memset(&io_pins, 0, sizeof io_pins);
    io_pins.user_enable_out = iocontrol_data->user_enable_out;
    io_pins.emc_enable_in = iocontrol_data->emc_enable_in;
    io_pins.user_request_enable = iocontrol_data->user_request_enable;
    io_pins.coolant_mist = iocontrol_data->coolant_mist;
    io_pins.coolant_flood = iocontrol_data->coolant_flood;
    io_pins.lube = iocontrol_data->lube;
    io_pins.lube_level = iocontrol_data->lube_level;
    io_pins.tool_prepare = iocontrol_data->tool_prepare;
    io_pins.tool_prep_pocket = iocontrol_data->tool_prep_pocket;
    io_pins.tool_from_pocket = NULL; // not present in the v2 pin struct
    io_pins.tool_prep_index = iocontrol_data->tool_prep_index;
    io_pins.tool_prep_number = iocontrol_data->tool_prep_number;
    io_pins.tool_number = iocontrol_data->tool_number;
    io_pins.tool_prepared = iocontrol_data->tool_prepared;
    io_pins.tool_change = iocontrol_data->tool_change;
    io_pins.tool_changed = iocontrol_data->tool_changed;
    io_pins.emc_abort = iocontrol_data->emc_abort;
    io_pins.emc_abort_ack = iocontrol_data->emc_abort_ack;
    io_pins.emc_reason = iocontrol_data->emc_reason;
    io_pins.toolchanger_fault = iocontrol_data->toolchanger_fault;
    io_pins.toolchanger_fault_ack = iocontrol_data->toolchanger_fault_ack;
    io_pins.toolchanger_reason = iocontrol_data->toolchanger_reason;
    io_pins.start_change = iocontrol_data->start_change;
    io_pins.start_change_ack = iocontrol_data->start_change_ack;
    io_pins.toolchanger_faulted = iocontrol_data->toolchanger_faulted;
    io_pins.toolchanger_clear_fault = iocontrol_data->toolchanger_clear_fault;
    io_pins.state = iocontrol_data->state;
}

static void load_rust_status(void)
{
    io_status.status = emcioStatus.status;
    io_status.command_type = emcioStatus.command_type;
    io_status.echo_serial_number = emcioStatus.echo_serial_number;
    io_status.heartbeat = (int)emcioStatus.heartbeat;
    io_status.reason = emcioStatus.reason;
    io_status.fault = emcioStatus.fault;
    io_status.estop = emcioStatus.aux.estop;
    io_status.lube_on = emcioStatus.lube.on;
    io_status.lube_level = emcioStatus.lube.level;
    io_status.coolant_mist = emcioStatus.coolant.mist;
    io_status.coolant_flood = emcioStatus.coolant.flood;
    io_status.tool_in_spindle = emcioStatus.tool.toolInSpindle;
    io_status.pocket_prepped = emcioStatus.tool.pocketPrepped;
    io_status.tool_from_pocket = emcioStatus.tool.toolFromPocket;
}

static void store_rust_status(void)
{
    emcioStatus.status = io_status.status;
    emcioStatus.command_type = io_status.command_type;
    emcioStatus.echo_serial_number = io_status.echo_serial_number;
    emcioStatus.heartbeat = (uint32_t)io_status.heartbeat;
    emcioStatus.reason = io_status.reason;
    emcioStatus.fault = io_status.fault;
    emcioStatus.aux.estop = io_status.estop;
    emcioStatus.lube.on = io_status.lube_on;
    emcioStatus.lube.level = io_status.lube_level;
    emcioStatus.coolant.mist = io_status.coolant_mist;
    emcioStatus.coolant.flood = io_status.coolant_flood;
    emcioStatus.tool.toolInSpindle = io_status.tool_in_spindle;
    emcioStatus.tool.pocketPrepped = io_status.pocket_prepped;
    emcioStatus.tool.toolFromPocket = io_status.tool_from_pocket;
}

static void fill_rust_command(NMLTYPE type)
{
    memset(&io_cmd, 0, sizeof io_cmd);
    io_cmd.cmd_type = (int)type;
    switch (type) {
    case EMC_TOOL_ABORT_TYPE:
        io_cmd.reason = ((EMC_TOOL_ABORT *)emcioCommand)->reason;
        break;
    case EMC_TOOL_PREPARE_TYPE:
        io_cmd.tool = ((EMC_TOOL_PREPARE *)emcioCommand)->tool;
        break;
    case EMC_TOOL_LOAD_TOOL_TABLE_TYPE:
        io_cmd.file = ((EMC_TOOL_LOAD_TOOL_TABLE *)emcioCommand)->file;
        break;
    case EMC_TOOL_SET_OFFSET_TYPE: {
        EMC_TOOL_SET_OFFSET *m = (EMC_TOOL_SET_OFFSET *)emcioCommand;
        io_cmd.pocket = m->pocket;
        io_cmd.toolno = m->toolno;
        memcpy(io_cmd.offset, &m->offset, sizeof io_cmd.offset);
        io_cmd.diameter = m->diameter;
        io_cmd.frontangle = m->frontangle;
        io_cmd.backangle = m->backangle;
        io_cmd.orientation = m->orientation;
        break;
    }
    case EMC_TOOL_SET_NUMBER_TYPE:
        io_cmd.tool = ((EMC_TOOL_SET_NUMBER *)emcioCommand)->tool;
        break;
    case EMC_SET_DEBUG_TYPE:
        io_cmd.debug = ((EMC_SET_DEBUG *)emcioCommand)->debug;
        break;
    default:
        break;
    }
}

static void log_io_command(NMLTYPE type, const struct io_rust_command *cmd)
{
    switch (type) {
    case EMC_IO_INIT_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_IO_INIT\n");
        break;
    case EMC_TOOL_HALT_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_TOOL_HALT\n");
        break;
    case EMC_TOOL_ABORT_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_TOOL_ABORT reason=%d\n", cmd->reason);
        break;
    case EMC_TOOL_PREPARE_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_TOOL_PREPARE tool=%d\n", cmd->tool);
        break;
    case EMC_TOOL_LOAD_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_TOOL_LOAD loaded=%d prepped=%d\n",
                        emcioStatus.tool.toolInSpindle,
                        emcioStatus.tool.pocketPrepped);
        break;
    case EMC_TOOL_UNLOAD_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_TOOL_UNLOAD\n");
        break;
    case EMC_TOOL_LOAD_TOOL_TABLE_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_TOOL_LOAD_TOOL_TABLE\n");
        break;
    case EMC_TOOL_SET_OFFSET_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG,
            "EMC_TOOL_SET_OFFSET idx=%d toolno=%d zoffset=%lf, xoffset=%lf, diameter=%lf, "
            "frontangle=%lf, backangle=%lf, orientation=%d\n",
            cmd->pocket, cmd->toolno, cmd->offset[2], cmd->offset[0],
            cmd->diameter, cmd->frontangle, cmd->backangle, cmd->orientation);
        break;
    case EMC_TOOL_START_CHANGE_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_START_CHANGE\n");
        break;
    case EMC_COOLANT_MIST_ON_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_COOLANT_MIST_ON\n");
        break;
    case EMC_COOLANT_MIST_OFF_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_COOLANT_MIST_OFF\n");
        break;
    case EMC_COOLANT_FLOOD_ON_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_COOLANT_FLOOD_ON\n");
        break;
    case EMC_COOLANT_FLOOD_OFF_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_COOLANT_FLOOD_OFF\n");
        break;
    case EMC_AUX_ESTOP_ON_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_AUX_ESTOP_ON\n");
        break;
    case EMC_AUX_ESTOP_OFF_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_AUX_ESTOP_OFF\n");
        break;
    case EMC_AUX_ESTOP_RESET_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_AUX_ESTOP_RESET\n");
        break;
    case EMC_LUBE_ON_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_LUBE_ON\n");
        break;
    case EMC_LUBE_OFF_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_LUBE_OFF\n");
        break;
    case EMC_SET_DEBUG_TYPE:
        rtapi_print_msg(RTAPI_MSG_DBG, "EMC_SET_DEBUG\n");
        break;
    default:
        break;
    }
}


/********************************************************************
 *
 * Description: emcIoNmlGet()
 *                Attempts to connect to NML buffers and set the relevant
 *                pointers.
 *
 * Return Value: Zero on success or -1 if can not connect to a buffer.
 *
 * Side Effects: None.
 *
 * Called By: main()
 *
 ********************************************************************/
static int emcIoNmlGet()
{
    int retval = 0;

    /* Try to connect to EMC IO command buffer */
    if (emcioCommandBuffer == 0) {
        emcioCommandBuffer =
            new RCS_CMD_CHANNEL(emcFormat, "toolCmd", "tool", emc_nmlfile);
        if (!emcioCommandBuffer->valid()) {
            rtapi_print_msg(RTAPI_MSG_ERR,
                            "emcToolCmd buffer not available\n");
            delete emcioCommandBuffer;
            emcioCommandBuffer = 0;
            retval = -1;
        } else {
            /* Get our command data structure */
            emcioCommand = emcioCommandBuffer->get_address();
        }
    }

    /* try to connect to EMC IO status buffer */
    if (emcioStatusBuffer == 0) {
        emcioStatusBuffer =
            new RCS_STAT_CHANNEL(emcFormat, "toolSts", "tool",
                                 emc_nmlfile);
        if (!emcioStatusBuffer->valid()) {
            rtapi_print_msg(RTAPI_MSG_ERR,
                            "toolSts buffer not available\n");
            delete emcioStatusBuffer;
            emcioStatusBuffer = 0;
            retval = -1;
        } else {
            /* initialize and write status */
            emcioStatus.heartbeat = 0;
            emcioStatus.command_type = 0;
            emcioStatus.echo_serial_number = 0;
            emcioStatus.status = RCS_DONE;
            emcioStatusBuffer->write(&emcioStatus);
        }
    }

    /* try to connect to EMC error buffer */
    if (emcErrorBuffer == 0) {
        emcErrorBuffer =
            new NML(nmlErrorFormat, "emcError", "tool", emc_nmlfile);
        if (!emcErrorBuffer->valid()) {
            rtapi_print_msg(RTAPI_MSG_ERR,
                            "emcError buffer not available\n");
            delete emcErrorBuffer;
            emcErrorBuffer = 0;
            retval = -1;
        }
    }

    return retval;
}

static int iniLoad(const char *filename)
{
    IniFile inifile;
    const char *inistring;

    /* Open the INI file */
    if (inifile.Open(filename) == false) {
        return -1;
    }

    if (NULL != (inistring = inifile.Find("TOOL_TABLE", "EMCIO"))) {
        strncpy(io_tool_table_file, inistring, sizeof(io_tool_table_file)-1);
    }

    if (NULL != (inistring = inifile.Find("DEBUG", "EMC"))) {
        /* copy to global */
        if (1 != sscanf(inistring, "%i", &emc_debug)) {
            emc_debug = 0;
        }
    } else {
        /* not found, use default */
        emc_debug = 0;
    }

    // make it verbose if debugging RCS
    if (emc_debug & EMC_DEBUG_IOCONTROL) {
        rtapi_set_msg_level(RTAPI_MSG_DBG);
    }

    if (NULL != (inistring = inifile.Find("NML_FILE", "EMC"))) {
        rtapi_strxcpy(emc_nmlfile, inistring);
    } else {
        // not found, use default
    }

    double temp;
    temp = emc_io_cycle_time;
    if (NULL != (inistring = inifile.Find("CYCLE_TIME", "EMCIO"))) {
        if (1 == sscanf(inistring, "%lf", &emc_io_cycle_time)) {
            // found it
        } else {
            // found, but invalid
            emc_io_cycle_time = temp;
            rtapi_print
                ("invalid [EMCIO] CYCLE_TIME in %s (%s); using default %f\n",
                 filename, inistring, emc_io_cycle_time);
        }
    } else {
        // not found, using default
        rtapi_print
            ("[EMCIO] CYCLE_TIME not found in %s; using default %f\n",
             filename, emc_io_cycle_time);
    }

    inifile.Find(&proto, "PROTOCOL_VERSION", "EMCIO");
    rtapi_print_msg(RTAPI_MSG_DBG,"%s: [EMCIO] using v%d protocol\n",progname,proto);

    inifile.Find(&random_toolchanger, "RANDOM_TOOLCHANGER", "EMCIO");

    io_db_mode = DB_NOTUSED;
    if(NULL != (inistring = inifile.Find("DB_PROGRAM", "EMCIO"))) {
        rtapi_strxcpy(db_program,inistring);
        io_db_mode = DB_ACTIVE;
    }
    // close it
    inifile.Close();

    return 0;
}

static int done = 0;

/********************************************************************
 *
 * Description: quit(int sig)
 *                Signal handler for SIGINT - Usually generated by a
 *                Ctrl C sequence from the keyboard.
 *
 * Return Value: None.
 *
 * Side Effects: Sets the termination condition of the main while loop.
 *
 * Called By: Operating system.
 *
 ********************************************************************/
static void quit(int sig)
{
    done = 1;
}

#define BITPIN(dir,fmt,ptr)                                                \
    if ((retval = hal_pin_bit_newf(dir,ptr,comp_id, fmt,n)) < 0) {        \
        snprintf(buf, sizeof(buf),fmt,n);                                \
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: ERROR: %s - export failed error=%d\n",progname,buf,retval); \
        goto HAL_EXIT;                                                        \
    }
#define S32PIN(dir,fmt,ptr)                                                \
    if ((retval = hal_pin_s32_newf(dir,ptr,comp_id, fmt,n)) < 0) {        \
        snprintf(buf, sizeof(buf),fmt,n);                                \
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: ERROR: %s - export failed error=%d\n",progname,buf,retval); \
        goto HAL_EXIT;                                                        \
    }


/********************************************************************
 *
 * Description: iocontrol_hal_init(void)
 *
 * Side Effects: Exports HAL pins.
 *
 * Called By: main
 ********************************************************************/
static int iocontrol_hal_init(void)
{
    int n = 0;                //n - number of the hal component (only one for iocotrol)
    int retval = -1;
    char buf[100];

    // initialise the hal component
    if ((comp_id = hal_init("iocontrol")) < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR,"%s: ERROR: hal_init() failed - error=%d\n",progname,comp_id);
        goto FAIL;
    }

    // allocate shared memory for iocontrol data
    if ((iocontrol_data = (iocontrol_str *) hal_malloc(sizeof(iocontrol_str))) == NULL) {
        rtapi_print_msg(RTAPI_MSG_ERR,"%s: ERROR: hal_malloc() failed\n",progname);
        goto HAL_EXIT;
    }

    BITPIN( HAL_OUT, "iocontrol.%d.user-enable-out", &(iocontrol_data->user_enable_out));
    BITPIN( HAL_OUT, "iocontrol.%d.user-request-enable", &(iocontrol_data->user_request_enable));
    BITPIN( HAL_OUT, "iocontrol.%d.coolant-flood", &(iocontrol_data->coolant_flood));
    BITPIN( HAL_OUT, "iocontrol.%d.coolant-mist", &(iocontrol_data->coolant_mist));
    BITPIN( HAL_OUT, "iocontrol.%d.lube", &(iocontrol_data->lube));
    S32PIN( HAL_OUT, "iocontrol.%d.tool-number", &(iocontrol_data->tool_number));
    S32PIN( HAL_OUT, "iocontrol.%d.tool-prep-number", &(iocontrol_data->tool_prep_number));
    S32PIN( HAL_OUT, "iocontrol.%d.tool-prep-pocket", &(iocontrol_data->tool_prep_pocket));

    // tool-prep-index (idx)
    retval = hal_pin_s32_newf(HAL_OUT, &(iocontrol_data->tool_prep_index), comp_id,
                                "iocontrol.%d.tool-prep-index", n);
    if (retval < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR,
                        "IOCONTROL: ERROR: iocontrol %d pin tool-prep-index export failed with err=%i\n",
                        n, retval);
        hal_exit(comp_id);
        return -1;
    }

    BITPIN( HAL_OUT, "iocontrol.%d.tool-prepare", &(iocontrol_data->tool_prepare));
    BITPIN( HAL_IN , "iocontrol.%d.tool-prepared", &(iocontrol_data->tool_prepared));
    BITPIN( HAL_OUT, "iocontrol.%d.tool-change", &(iocontrol_data->tool_change));
    BITPIN( HAL_IN , "iocontrol.%d.tool-changed", &(iocontrol_data->tool_changed));
    BITPIN( HAL_IN , "iocontrol.%d.emc-enable-in", &(iocontrol_data->emc_enable_in));
    BITPIN( HAL_IN , "iocontrol.%d.lube_level", &(iocontrol_data->lube_level));

    S32PIN( HAL_OUT, "iocontrol.%d.state", &(iocontrol_data->state));

    // v2 pins
    if (proto > V1) {
        BITPIN( HAL_OUT, "iocontrol.%d.emc-abort", &(iocontrol_data->emc_abort));
        BITPIN( HAL_IN , "iocontrol.%d.emc-abort-ack", &(iocontrol_data->emc_abort_ack));
        S32PIN( HAL_OUT, "iocontrol.%d.emc-reason", &(iocontrol_data->emc_reason));
        BITPIN( HAL_IN , "iocontrol.%d.toolchanger-fault", &(iocontrol_data->toolchanger_fault));
        BITPIN( HAL_OUT, "iocontrol.%d.toolchanger-fault-ack", &(iocontrol_data->toolchanger_fault_ack));
        S32PIN( HAL_IN , "iocontrol.%d.toolchanger-reason", &(iocontrol_data->toolchanger_reason));
        BITPIN( HAL_OUT, "iocontrol.%d.toolchanger-faulted", &(iocontrol_data->toolchanger_faulted));
        BITPIN( HAL_IN , "iocontrol.%d.toolchanger-clear-fault", &(iocontrol_data->toolchanger_clear_fault));
        BITPIN( HAL_OUT, "iocontrol.%d.start-change", &(iocontrol_data->start_change));
        BITPIN( HAL_IN , "iocontrol.%d.start-change-ack", &(iocontrol_data->start_change_ack));
    }
    rtapi_print_msg(RTAPI_MSG_DBG, "%s: iocontrol_hal_init() complete\n",progname);
    hal_ready(comp_id);
    return(0);

HAL_EXIT:
    hal_exit(comp_id);
FAIL:
    return retval;
}


/********************************************************************
 *
 * Description: hal_init_pins(void)
 *
 * Side Effects: Sets HAL pins default values.
 *
 * Called By: main
 ********************************************************************/
static void do_hal_exit(void) {
    hal_exit(comp_id);
}


static void update_status(int status, int serial)
{
    static int status_reported = -1;

    emcioStatus.status = status;
    if (status_reported != status) {
        rtapi_print_msg(RTAPI_MSG_DBG, "%s: updating status=%s state=%s fault=%d reason=%d\n",
                        progname,strcs[emcioStatus.status],strstate[*(iocontrol_data->state)],
                        emcioStatus.fault, emcioStatus.reason
                        );
        status_reported = emcioStatus.status;  // just print this once
    }
    emcioStatus.command_type = EMC_IO_STAT_TYPE;
    emcioStatus.echo_serial_number = serial;
    emcioStatus.heartbeat++;
    emcioStatusBuffer->write(&emcioStatus);
}

/********************************************************************
 *
 * Description: main(int argc, char * argv[])
 *                Connects to NML buffers and enters an endless loop
 *                processing NML IO commands. Print statements are
 *                sent to the console indicating which IO command was
 *                executed if debug level is set to RTAPI_MSG_DBG.
 *
 * Exit Value:  Zero or -1 if INI file not found or failure to connect
 *                to NML buffers.
 *
 * Side Effects: None.
 *
 * Called By:
 *
 ********************************************************************/

int main(int argc, char *argv[])
{
#ifdef TOOL_NML //{
  #define TOOL_DATA "nml"
#else //}{
  #define TOOL_DATA "mmap"
#endif //}

    if (getenv( (char*)"IO_DEBUG" )) { getpid(),io_debug = 1; }
    if (io_debug) {
        fprintf(stderr,"%8d IOV2: %s\n",getpid(),TOOL_DATA);
        fprintf(stderr,"         EMC_STAT      size=%8ld\n",sizeof(EMC_STAT));
        fprintf(stderr,"         EMC_IO_STAT   size=%8ld\n",sizeof(EMC_IO_STAT));
        fprintf(stderr,"         EMC_TOOL_STAT size=%8ld\n",sizeof(EMC_TOOL_STAT));
        fprintf(stderr,"         CANON_POCKETS_MAX =%8d\n",CANON_POCKETS_MAX);
    }

    int input_status;
    NMLTYPE type;

    progname = argv[0];
    for (int t = 1; t < argc; t++) {
        if (!strcmp(argv[t], "-support-start-change")) {
            support_start_change = 1;
            continue;
        }
        if (!strcmp(argv[t], "-ini")) {
            if (t == argc - 1) {
                return -1;
            } else {
                if (strlen(argv[t+1]) >= LINELEN) {
                    rtapi_print_msg(RTAPI_MSG_ERR, "INI file name too long (max %d)\n", LINELEN);
                    rtapi_print_msg(RTAPI_MSG_ERR, "    %s\n", argv[t+1]);
                    return -1;
                }
                rtapi_strxcpy(emc_inifile, argv[t + 1]);
                t++;
            }
            continue;
        }
        /* do other args similarly here */
    }

    /* Register the routine that catches the SIGINT signal */
    signal(SIGINT, quit);
    /* catch SIGTERM too - the run script uses it to shut things down */
    signal(SIGTERM, quit);

    if (0 != iniLoad(emc_inifile)) {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: can't open INI file %s\n",progname,emc_inifile);
        exit(-1);
    }

    if (iocontrol_hal_init() != 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: can't initialize the HAL\n",progname);
        exit(-1);
    }

    fill_rust_pins();

    atexit(do_hal_exit);
#ifdef TOOL_NML //{
#else //}{
    atexit(tool_mmap_close);
#endif //}

    if (0 != emcIoNmlGet()) {
        rtapi_print_msg(RTAPI_MSG_ERR,
                        "%s:can't connect to NML buffers in %s\n",progname,emc_inifile);
        exit(-1);
    }
    for(int i = 0; i < CANON_POCKETS_MAX; i++) {
        ttcomments[i] = (char *)malloc(CANON_TOOL_ENTRY_LEN);
    }

    tooldata_init(random_toolchanger);
    tooldata_set_db(io_db_mode);

    io_rt.proto = proto;
    io_rt.random = random_toolchanger;
    io_rt.support_start_change = support_start_change;
#ifdef TOOL_NML
    io_rt.tool_nml = 1;
#else
    io_rt.tool_nml = 0;
#endif
    io_rt.toolchanger_reason = 0;
    io_rt.ttcomments = ttcomments;
    io_rt.tool_table_file = io_tool_table_file;
    io_rt.emc_debug = &emc_debug;

    // io process must be started before task
#ifdef TOOL_NML //{
    tool_nml_register( (CANON_TOOL_TABLE*)&(emcioStatus.tool.toolTable));
    if (io_debug) {
        fprintf(stderr,"IOV2: REGISTER %p\n",
                (CANON_TOOL_TABLE*)&(emcioStatus.tool.toolTable));
    }
#else //}{
    tool_mmap_creator((EMC_TOOL_STAT*)&(emcioStatus.tool), random_toolchanger);
    if (io_debug) {
        fprintf(stderr,"IOV2: CREATOR  random_toolchanger=%d\n",random_toolchanger);
    }
#endif //}

    if (io_db_mode == DB_ACTIVE) {
        if (tooldata_db_init(db_program,random_toolchanger)) {
            fprintf(stderr,"\n%5d IOV2::tooldata_db_init() FAIL\n\n",getpid());
            io_db_mode = DB_NOTUSED;
        }
    }
    io_rt.db_mode = (int)io_db_mode;

    // on nonrandom machines, always start by assuming the spindle is empty
    rust_io_initial_tooldata(&io_rt);

    if (0 != tooldata_load(io_tool_table_file, ttcomments)) {
        rcs_print_error("%s: can't load tool table.\n",progname);
    }

    done = 0;

    /* set status values to 'normal' */
    load_rust_status();
    fill_rust_pins();
    if (rust_io_init_state(&io_pins, &io_status, &io_rt) != 0) {
        return -1;
    }
    store_rust_status();

    while (!done) {
        /* check for inputs from HAL (updates emcioStatus) */
        load_rust_status();
        fill_rust_pins();
        int hal_status = rust_io_read_hal_inputs(&io_pins, &io_status, &io_rt);
        fill_rust_pins();
        int tool_status = rust_io_read_tool_inputs(&io_pins, &io_status, &io_rt);
        input_status = hal_status | tool_status;
        store_rust_status();

        if (input_status & (TI_ESTOP_CHANGED|TI_LUBELEVEL_CHANGED)) {
            if (input_status & TI_ESTOP_CHANGED) {
                rtapi_print_msg(RTAPI_MSG_DBG, "%s:ESTOP changed to %d\n",progname,emcioStatus.aux.estop);
            }
            if (input_status & TI_LUBELEVEL_CHANGED)
                rtapi_print_msg(RTAPI_MSG_DBG, "%s:lube_level changed to %d\n",progname,emcioStatus.lube.level);
        }

        struct io_rust_actions actions;
        fill_rust_pins();
        rust_io_v2_actions(&io_pins, &io_rt, input_status,
                           emcioCommand->serial_number, &actions);
        for (int a = 0; a < actions.count; a++) {
            update_status(actions.actions[a].status,
                          emcioCommand->serial_number + actions.actions[a].serial_delta);
        }
        load_rust_status();

        /* read NML, run commands */
        if (-1 == emcioCommandBuffer->read()) {
            /* bad command, wait until next cycle */
            esleep(emc_io_cycle_time);
            /* and repeat */
            continue;
        }

        if (0 == emcioCommand ||        // bad command pointer
            0 == emcioCommand->type ||        // bad command type
            emcioCommand->serial_number == emcioStatus.echo_serial_number) {        // command already finished
            /* wait until next cycle */
            esleep(emc_io_cycle_time);
            /* and repeat */
            continue;
        }

        type = emcioCommand->type;
        fill_rust_command(type);
        log_io_command(type, &io_cmd);
        fill_rust_pins();
        int unknown = rust_io_handle_command(&io_pins, &io_status, &io_rt, &io_cmd,
                                             input_status);
        store_rust_status();
        if (unknown) {
            rtapi_print("IO: unknown command %s\n", emcSymbolLookup(type));
        }

        // ack for the received command
        emcioStatus.command_type = type;
        emcioStatus.echo_serial_number = emcioCommand->serial_number;
        emcioStatus.heartbeat++;
        emcioStatus.reason = io_rt.toolchanger_reason;  // always piggyback current fault code
        emcioStatusBuffer->write(&emcioStatus);

        esleep(emc_io_cycle_time);
        /* clear reset line to allow for a later rising edge */
        *(iocontrol_data->user_request_enable) = 0;
    }

    if (emcErrorBuffer != 0) {
        delete emcErrorBuffer;
        emcErrorBuffer = 0;
    }

    if (emcioStatusBuffer != 0) {
        delete emcioStatusBuffer;
        emcioStatusBuffer = 0;
    }

    if (emcioCommandBuffer != 0) {
        delete emcioCommandBuffer;
        emcioCommandBuffer = 0;
    }

    for(int i=0; i<CANON_POCKETS_MAX; i++) {
        free(ttcomments[i]);
    }
    rtapi_print("%s: exiting\n",progname);
    exit(0);
}
