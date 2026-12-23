// SPDX-License-Identifier: GPL-2.0-only
// Only for the dedicated XYZ loopback simulation started by test.sh.
#include <assert.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/shm.h>
#include <sys/wait.h>
#include <unistd.h>
#include "motion.h"
#include "motion_struct.h"

static emcmot_struct_t *motion;
static emcmot_status_t state;
static int sequence;

static void snapshot(void) {
    const volatile emcmot_status_t *s = &motion->status;
    for (;;) {
        usleep(250);
        unsigned char head = s->head;
        if (head != s->tail) continue;
        atomic_thread_fence(memory_order_acquire);
        state = *s;
        atomic_thread_fence(memory_order_acquire);
        if (head == state.head && head == state.tail && head == s->head) break;
    }
}

static void sample(void) {
    snapshot();
    if (state.motionFlag & EMCMOT_MOTION_ERROR_BIT) {
        fprintf(stderr, "Motion error at command %d, status %d\n",
                state.commandEcho, state.commandStatus);
        exit(1);
    }
}

static void send_with_status(emcmot_command_t cmd, cmd_status_t expected) {
    cmd.commandNum = ++sequence;
    rtapi_mutex_get(&motion->command_mutex);
    motion->command = cmd;
    rtapi_mutex_give(&motion->command_mutex);
    do snapshot(); while (state.commandNumEcho != sequence);
    assert(state.commandEcho == cmd.command && state.commandStatus == expected);
    assert(!!(state.motionFlag & EMCMOT_MOTION_ERROR_BIT) == (expected != EMCMOT_COMMAND_OK));
}

static void send_command(emcmot_command_t cmd) {
    send_with_status(cmd, EMCMOT_COMMAND_OK);
}

#define SEND(code, ...) send_command((emcmot_command_t){.command=code, __VA_ARGS__})

static void check_position(double x, double y, double z) {
    // tpIsDone precedes the last cubic samples and the one-cycle HAL feedback.
    unsigned tick = state.heartbeat;
    while (state.heartbeat - tick < 5) sample();
    for (int i=0; i<3; ++i) {
        double target = i == 0 ? x : i == 1 ? y : z;
        assert(fabs(state.joint_status[i].pos_cmd-target) < 1e-8);
        assert(fabs(state.joint_status[i].pos_fb-target) < 1e-8);
        assert(fabs(state.joint_status[i].vel_cmd) < 1e-8);
        assert(fabs(state.joint_status[i].acc_cmd) < 1e-7);
    }
    assert(!state.depth && state.motionFlag & EMCMOT_MOTION_INPOS_BIT);
}

static void check_cubic_line(void) {
    const double period = motion->config.servoCycleTime;
    assert(motion->config.interpolationRate == 1);
    assert(fabs(period - .001) < 1e-12);
    double coarse[4] = {0.};
    int samples = 0, accelerating = 0, steady = 0;
    unsigned tick = state.heartbeat;
    while (state.carte_pos_cmd.tran.x < .08) {
        sample();
        if (state.heartbeat == tick) continue;
        if (state.heartbeat - tick != 1) samples = 0;
        tick = state.heartbeat;
        if (state.id != 11) continue;

        coarse[0] = coarse[1];
        coarse[1] = coarse[2];
        coarse[2] = coarse[3];
        coarse[3] = state.carte_pos_cmd.tran.x;
        if (++samples < 4) continue;

        // With one sample per segment, the servo evaluates the spline
        // at the segment start. The latest four planner points determine
        // the two spline waypoints and their derivatives there.
        double start = (coarse[0] + 4. * coarse[1] + coarse[2]) / 6.;
        double end = (coarse[1] + 4. * coarse[2] + coarse[3]) / 6.;
        double v_start = (coarse[2] - coarse[0]) / (2. * period);
        double v_end = (coarse[3] - coarse[1]) / (2. * period);
        double acceleration = 6. * (end - start) / (period * period) -
            (4. * v_start + 2. * v_end) / period;
        const emcmot_joint_status_t *x = &state.joint_status[0];
        assert(fabs(x->pos_cmd - start) < 1e-9);
        assert(fabs(x->vel_cmd - v_start) < 1e-8);
        assert(fabs(x->acc_cmd - acceleration) < 1e-7);
        accelerating |= acceleration > 1.;
        steady |= fabs(v_start - .5) < 1e-8 && fabs(acceleration) < 1e-7;
    }
    assert(accelerating && steady);
    puts("Cubic interpolation: joint position, velocity and acceleration matched planner samples");
}

static void sample_free_z(void) {
    unsigned tick = state.heartbeat;
    emcmot_joint_status_t previous = state.joint_status[2];
    sample();
    const emcmot_joint_status_t *z = &state.joint_status[2];
    double period = motion->config.servoCycleTime;
    unsigned elapsed = state.heartbeat - tick;
    assert(!(z->flag & EMCMOT_JOINT_ERROR_BIT));
    assert(fabs(z->vel_cmd) <= .25 + 1e-9);
    assert(fabs(z->vel_cmd - previous.vel_cmd) <= 20. * period * elapsed + 1e-9);
    if (elapsed == 1) {
        assert(fabs(z->pos_cmd - previous.pos_cmd - z->vel_cmd * period) < 1e-9);
    }
}

static void check_free_jog(double x, double y) {
    const emcmot_joint_status_t *z = &state.joint_status[2];
    SEND(EMCMOT_FREE);
    while (state.motionFlag & (EMCMOT_MOTION_COORD_BIT | EMCMOT_MOTION_TELEOP_BIT)) sample();

    SEND(EMCMOT_JOG_CONT, .joint=2, .vel=.25);
    while (z->pos_cmd < .05) sample_free_z();
    assert(fabs(z->vel_cmd - .25) < 1e-9);
    SEND(EMCMOT_JOG_CONT, .joint=2, .vel=-.25);
    while (z->pos_cmd > .03 || z->vel_cmd > -.24) sample_free_z();
    double abort_z = z->pos_cmd;
    SEND(EMCMOT_JOG_ABORT, .joint=2);
    while (!(z->flag & EMCMOT_JOINT_INPOS_BIT)) sample_free_z();
    double stopped_z = z->pos_cmd;
    assert(z->vel_cmd == 0. && stopped_z > .02 && stopped_z < abort_z);
    unsigned tick = state.heartbeat;
    while (state.heartbeat - tick < 20) {
        sample_free_z();
        assert(z->pos_cmd == stopped_z && fabs(z->pos_fb - stopped_z) < 1e-8);
    }

    SEND(EMCMOT_JOG_ABS, .joint=2, .offset=0., .vel=.25);
    while (!(z->flag & EMCMOT_JOINT_INPOS_BIT)) sample_free_z();
    double period = motion->config.servoCycleTime;
    assert(fabs(z->pos_cmd) <= TINY_DP(20., period) + 1e-12);
    check_position(x, y, z->pos_cmd);
    puts("SimpleTp: joint jog reached speed, reversed, braked on abort and returned to zero");
}

static void set_hal_pin(const char *halcmd, const char *pin, const char *value) {
    pid_t pid = fork();
    assert(pid >= 0);
    if (pid == 0) {
        execl(halcmd, halcmd, "setp", pin, value, (char *)NULL);
        _exit(127);
    }
    int status;
    assert(waitpid(pid, &status, 0) == pid);
    assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}

static void check_joint_wheel(const char *halcmd) {
    const emcmot_joint_status_t *z = &state.joint_status[2];
    double start = z->pos_cmd;
    set_hal_pin(halcmd, "joint.2.jog-scale", "0.001");
    set_hal_pin(halcmd, "joint.2.jog-enable", "1");
    set_hal_pin(halcmd, "joint.2.jog-counts", "20");
    while (fabs(z->pos_cmd - start - .02) > 1e-7 || fabs(z->vel_cmd) > 1e-8) sample();
    set_hal_pin(halcmd, "joint.2.jog-counts", "0");
    while (fabs(z->pos_cmd - start) > 1e-7 || fabs(z->vel_cmd) > 1e-8) sample();
    set_hal_pin(halcmd, "joint.2.jog-enable", "0");
    puts("Joint wheel: 20 counts advanced 0.02 mm and reverse counts returned");
}

static void check_joint_fault(const char *halcmd, const char *pin) {
    set_hal_pin(halcmd, pin, "1");
    while (state.motionFlag & EMCMOT_MOTION_ENABLE_BIT) sample();
    const emcmot_joint_status_t *joint = &state.joint_status[2];
    assert((joint->flag & EMCMOT_JOINT_ERROR_BIT) && !(joint->flag & EMCMOT_JOINT_ENABLE_BIT));
    assert(state.joint_status[2].vel_cmd == 0. && state.depth == 0);
    set_hal_pin(halcmd, pin, "0");
    SEND(EMCMOT_ENABLE);
    while (!(state.motionFlag & EMCMOT_MOTION_ENABLE_BIT)) sample();
    assert(!(joint->flag & EMCMOT_JOINT_ERROR_BIT) && (joint->flag & EMCMOT_JOINT_ENABLE_BIT));
}

static void check_spindle_commands(const char *halcmd) {
    const spindle_status_t *spindle = &state.spindle_status[0];
    SEND(EMCMOT_SET_SPINDLE_PARAMS, .spindle=0, .minLimit=-800., .maxLimit=1000.,
         .min_pos_speed=100., .max_neg_speed=-100., .offset=100.);
    SEND(EMCMOT_SPINDLE_ON, .spindle=-1, .state=1, .vel=-1200., .wait_for_spindle_at_speed=1);
    assert(spindle->state == 1 && spindle->speed == -800. && spindle->direction == -1);
    assert(!spindle->brake && state.atspeed_next_feed);
    SEND(EMCMOT_SPINDLE_DECREASE, .spindle=0);
    assert(spindle->speed == -700.);
    SEND(EMCMOT_SPINDLE_INCREASE, .spindle=0);
    assert(spindle->speed == -800.);
    SEND(EMCMOT_SPINDLE_ORIENT, .spindle=0, .orientation=45., .mode=1);
    assert(spindle->orient_state == EMCMOT_ORIENT_IN_PROGRESS && !spindle->state && !spindle->brake);
    set_hal_pin(halcmd, "spindle.0.is-oriented", "1");
    while (spindle->orient_state == EMCMOT_ORIENT_IN_PROGRESS) sample();
    assert(spindle->orient_state == EMCMOT_ORIENT_COMPLETE && spindle->locked && spindle->brake);
    set_hal_pin(halcmd, "spindle.0.is-oriented", "0");
    SEND(EMCMOT_SPINDLE_BRAKE_RELEASE, .spindle=0);
    assert(!spindle->brake);
    SEND(EMCMOT_SPINDLE_OFF, .spindle=-1);
    assert(!spindle->state && spindle->speed == 0. && spindle->brake);
    SEND(EMCMOT_SPINDLE_ON, .spindle=0);
    SEND(EMCMOT_SPINDLE_OFF, .spindle=0);
    assert(!state.atspeed_next_feed);
    puts("Spindle: reverse speed limits, adjustment, orientation, brake and at-speed wait");
}

static void check_global_fault(const char *halcmd, const char *pin, int active) {
    set_hal_pin(halcmd, pin, active ? "1" : "0");
    while (state.motionFlag & EMCMOT_MOTION_ENABLE_BIT) sample();
    for (int i = 0; i < 3; ++i) {
        assert(!(state.joint_status[i].flag & EMCMOT_JOINT_ENABLE_BIT));
        assert(!(state.joint_status[i].flag & EMCMOT_JOINT_ERROR_BIT));
    }
    set_hal_pin(halcmd, pin, active ? "0" : "1");
    SEND(EMCMOT_ENABLE);
    while (!(state.motionFlag & EMCMOT_MOTION_ENABLE_BIT)) sample();
}

int main(int argc, char **argv) {
    assert(argc == 2);
    alarm(12);
    // Never attach to the normal LinuxCNC motion segment (key 100).
    int id = shmget(0x53494d73, sizeof(*motion), 0600);
    if (id == -1) { perror("simulation motion memory"); return 1; }
    motion = shmat(id, NULL, 0);
    assert(motion != (void *)-1);
    sample();
    assert(!state.commandNumEcho && motion->config.numJoints == 3);
    for (int i=0; i<3; i++) {
        SEND(EMCMOT_JOINT_ACTIVATE, .joint=i);
        SEND(EMCMOT_SET_JOINT_ACC_LIMIT, .joint=i, .acc=20.);
        SEND(EMCMOT_SET_AXIS_POSITION_LIMITS, .axis=i, .minLimit=-1., .maxLimit=1.);
        SEND(EMCMOT_SET_AXIS_VEL_LIMIT, .axis=i, .vel=1.);
        SEND(EMCMOT_SET_AXIS_ACC_LIMIT, .axis=i, .acc=20.);
    }
    SEND(EMCMOT_SET_VEL_LIMIT, .vel=1.);
    SEND(EMCMOT_SET_VEL, .vel=1., .ini_maxvel=1.);
    SEND(EMCMOT_SET_ACC, .acc=20.);
    SEND(EMCMOT_SET_MAX_FEED_OVERRIDE, .maxFeedScale=1.);
    SEND(EMCMOT_ENABLE);
    while (!(state.motionFlag & EMCMOT_MOTION_ENABLE_BIT)) sample();
    SEND(EMCMOT_COORD);
    while (!(state.motionFlag & EMCMOT_MOTION_COORD_BIT)) sample();
    SEND(EMCMOT_SET_TERM_COND, .termCond=TC_TERM_COND_EXACT);
    SEND(EMCMOT_SET_DOUT, .out=0, .start=1);
    SEND(EMCMOT_SET_LINE, .id=11, .motion_type=2, .turn=-1,
         .pos.tran.x=.4, .vel=.5, .ini_maxvel=1., .acc=20.);
    SEND(EMCMOT_SET_CIRCLE, .id=12, .motion_type=3, .turn=0, .normal.z=1.,
         .pos.tran={.5,.1,0}, .center={.4,.1,0}, .vel=.5, .ini_maxvel=1., .acc=20.);
    check_cubic_line();
    assert(state.id == 11 && state.synch_do[0]);
    SEND(EMCMOT_PAUSE);
    while (!state.paused || state.current_vel != 0.) sample();
    double held = state.carte_pos_cmd.tran.x;
    assert(held > 0. && held < .4);
    unsigned tick = state.heartbeat;
    while (state.heartbeat - tick < 30) {
        sample();
        assert(state.carte_pos_cmd.tran.x == held);
    }
    SEND(EMCMOT_RESUME);
    int arc = 0;
    do {
        sample();
        if (state.id == 12) {
            assert(state.carte_pos_cmd.tran.x >= .4-1e-9 && state.carte_pos_cmd.tran.y <= .1+1e-9);
        }
        if (state.id == 12 && state.carte_pos_cmd.tran.y > .01 &&
            state.carte_pos_cmd.tran.y < .09) {
            double radius = hypot(state.carte_pos_cmd.tran.x-.4, state.carte_pos_cmd.tran.y-.1);
            assert(fabs(radius-.1) < 1e-8);
            arc = 1;
        }
    } while (!(state.motionFlag & EMCMOT_MOTION_INPOS_BIT) || state.depth);
    assert(arc);
    check_position(.5,.1,0.);
    puts("XYZ loopback: line, synchronized DOUT, pause/resume, arc -> (0.5, 0.1, 0)");
    SEND(EMCMOT_SET_LINE, .id=13, .motion_type=2, .turn=-1,
         .pos.tran.y=.1, .vel=.5, .ini_maxvel=1., .acc=20.);
    while (state.carte_pos_cmd.tran.x > .4) sample();
    SEND(EMCMOT_ABORT);
    while (!(state.motionFlag & EMCMOT_MOTION_INPOS_BIT) || state.depth) sample();
    double stopped = state.carte_pos_cmd.tran.x;
    assert(stopped > 0. && stopped < .4);
    check_position(stopped,.1,0.);
    puts("Abort: stopped before target and cleared the queue");

    SEND(EMCMOT_TELEOP);
    while (!(state.motionFlag & EMCMOT_MOTION_TELEOP_BIT)) sample();
    SEND(EMCMOT_JOG_INCR, .joint=1, .axis=1, .offset=.06, .vel=.25);
    int moved = 0;
    do {
        sample();
        assert(fabs(state.joint_status[0].pos_cmd - stopped) < 1e-8);
        moved |= state.joint_status[1].vel_cmd > .05;
    } while (fabs(state.carte_pos_cmd.tran.y - .16) > 3e-8 ||
             fabs(state.joint_status[1].vel_cmd) > 1e-8);
    assert(moved);
    double jog_y = state.carte_pos_cmd.tran.y;
    check_position(stopped, jog_y, 0.);

    SEND(EMCMOT_COORD);
    while (!(state.motionFlag & EMCMOT_MOTION_COORD_BIT)) sample();
    SEND(EMCMOT_SET_LINE, .id=14, .motion_type=2, .turn=-1,
         .pos.tran={stopped+.04,jog_y,0}, .vel=.25, .ini_maxvel=1., .acc=20.);
    while (!(state.motionFlag & EMCMOT_MOTION_INPOS_BIT) || state.depth) sample();
    check_position(stopped+.04, jog_y, 0.);
    puts("Cubic interpolation: switched to axis jog and back to coordinated motion");
    check_free_jog(stopped+.04, jog_y);
    check_joint_wheel(argv[1]);
    check_joint_fault(argv[1], "joint.2.pos-lim-sw-in");
    check_joint_fault(argv[1], "joint.2.amp-fault-in");
    puts("Joint faults: hard limit and amplifier fault disabled motion and cleared on re-enable");
    check_global_fault(argv[1], "motion.enable", 0);
    check_global_fault(argv[1], "spindle.0.amp-fault-in", 1);
    puts("Global faults: motion-enable input and spindle amplifier fault disabled motion");
    check_spindle_commands(argv[1]);
    SEND(EMCMOT_COORD);
    while (!(state.motionFlag & EMCMOT_MOTION_COORD_BIT)) sample();
    send_with_status((emcmot_command_t){.command=EMCMOT_SET_LINE, .motion_type=2,
        .pos.tran.x=2., .vel=.25, .ini_maxvel=1., .acc=20., .turn=-1},
        EMCMOT_COMMAND_INVALID_PARAMS);
    assert(!state.depth);
    SEND(EMCMOT_ABORT);
    set_hal_pin(argv[1], "motion.probe-input", "1");
    unsigned probe_tick = state.heartbeat;
    while (state.heartbeat - probe_tick < 3) sample();
    send_with_status((emcmot_command_t){.command=EMCMOT_PROBE, .motion_type=5,
        .pos.tran={stopped+.06,jog_y,0}, .vel=.25, .ini_maxvel=1., .acc=20.},
        EMCMOT_COMMAND_BAD_EXEC);
    assert(!state.depth && !state.probing);
    set_hal_pin(argv[1], "motion.probe-input", "0");
    SEND(EMCMOT_ABORT);
    SEND(EMCMOT_DISABLE);
    while (state.motionFlag & EMCMOT_MOTION_ENABLE_BIT) sample();
    send_with_status((emcmot_command_t){.command=EMCMOT_SET_LINE},
        EMCMOT_COMMAND_INVALID_COMMAND);
    assert(!state.depth);
    puts("Admission: rejected an out-of-range line, a pre-tripped probe and a disabled move");
    return shmdt(motion) != 0;
}
