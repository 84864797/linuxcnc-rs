// SPDX-License-Identifier: GPL-2.0-only
// C interface to rust/io/src/lib.rs (iocontrol / iocontrolv2 state machine).
#ifndef IO_RUST_H
#define IO_RUST_H

#include "hal.h"

#ifdef __cplusplus
extern "C" {
#endif
struct io_rust_pins {
    hal_bit_t *user_enable_out;
    hal_bit_t *emc_enable_in;
    hal_bit_t *user_request_enable;
    hal_bit_t *coolant_mist;
    hal_bit_t *coolant_flood;
    hal_bit_t *lube;
    hal_bit_t *lube_level;
    hal_bit_t *tool_prepare;
    hal_s32_t *tool_prep_pocket;
    hal_s32_t *tool_from_pocket;
    hal_s32_t *tool_prep_index;
    hal_s32_t *tool_prep_number;
    hal_s32_t *tool_number;
    hal_bit_t *tool_prepared;
    hal_bit_t *tool_change;
    hal_bit_t *tool_changed;
    hal_bit_t *emc_abort;
    hal_bit_t *emc_abort_ack;
    hal_s32_t *emc_reason;
    hal_bit_t *toolchanger_fault;
    hal_bit_t *toolchanger_fault_ack;
    hal_s32_t *toolchanger_reason;
    hal_bit_t *start_change;
    hal_bit_t *start_change_ack;
    hal_bit_t *toolchanger_faulted;
    hal_bit_t *toolchanger_clear_fault;
    hal_s32_t *state;
};

struct io_rust_status {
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

struct io_rust_runtime {
    int proto;
    int random;
    int support_start_change;
    int tool_nml;
    int toolchanger_reason;
    int db_mode;
    char **ttcomments;
    char *tool_table_file;
    int *emc_debug;
};

struct io_rust_command {
    int cmd_type;
    int reason;
    int tool;
    int pocket;
    int toolno;
    double offset[9];
    double diameter;
    double frontangle;
    double backangle;
    int orientation;
    const char *file;
    int debug;
};

struct io_rust_action {
    int status;
    int serial_delta;
};

struct io_rust_actions {
    int count;
    struct io_rust_action actions[4];
};

void rust_io_hal_init_pins(const struct io_rust_pins *pins,
                           const struct io_rust_runtime *rt);
int rust_io_read_hal_inputs(const struct io_rust_pins *pins,
                            struct io_rust_status *st,
                            struct io_rust_runtime *rt);
int rust_io_read_tool_inputs(const struct io_rust_pins *pins,
                             struct io_rust_status *st,
                             struct io_rust_runtime *rt);
int rust_io_handle_command(const struct io_rust_pins *pins,
                           struct io_rust_status *st,
                           struct io_rust_runtime *rt,
                           const struct io_rust_command *cmd,
                           int input_status);
void rust_io_v2_actions(const struct io_rust_pins *pins,
                        const struct io_rust_runtime *rt,
                        int input_status,
                        int serial,
                        struct io_rust_actions *out);
void rust_io_load_tool(int idx, struct io_rust_status *st,
                       struct io_rust_runtime *rt);
void rust_io_reload_tool_number(int toolno, struct io_rust_status *st,
                                struct io_rust_runtime *rt);
int rust_io_initial_tooldata(struct io_rust_runtime *rt);
int rust_io_init_state(const struct io_rust_pins *pins,
                       struct io_rust_status *st,
                       const struct io_rust_runtime *rt);

#ifdef __cplusplus
}
#endif
#endif
