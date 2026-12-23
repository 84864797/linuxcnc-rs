// SPDX-License-Identifier: GPL-2.0-only
#ifndef EMC_MOTION_SPINDLE_RUST_H
#define EMC_MOTION_SPINDLE_RUST_H

enum RustSpindleAction {
    SPINDLE_CONFIG, SPINDLE_START, SPINDLE_STOP, SPINDLE_ORIENT, SPINDLE_INCREASE,
    SPINDLE_DECREASE, SPINDLE_BRAKE_ON, SPINDLE_BRAKE_OFF, SPINDLE_OVERRIDE,
};
typedef struct {
    double speed, css_factor, xoffset, max_positive, min_positive, max_negative, min_negative;
    double home_search_velocity, increment, scale;
    int action, state, home_sequence;
} RustSpindleCommand;

_Static_assert(EMCMOT_ORIENT_NONE == 0 && EMCMOT_ORIENT_COMPLETE == 1
               && EMCMOT_ORIENT_IN_PROGRESS == 2 && EMCMOT_ORIENT_FAULTED == 3,
               "spindle orientation state ABI");

extern void motion_spindle_command(spindle_status_t *, const RustSpindleCommand *);
extern double motion_spindle_output(const spindle_status_t *, double);
extern int motion_spindle_orient_feedback(spindle_status_t *, int, int, int, int);
extern unsigned int motion_spindle_index(int, int, int, int);

#endif
