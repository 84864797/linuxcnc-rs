// SPDX-License-Identifier: GPL-2.0-only
// Exercise the exported tpmod API without loading HAL or talking to hardware.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "rtapi.h"
#include "motion.h"
#include "tp.h"

int hal_init(const char *name) { abort(); }
int hal_ready(int id) { abort(); }
int hal_exit(int id) { abort(); }
void rtapi_print(const char *fmt, ...) { abort(); }
void rtapi_print_msg(msg_level_t level, const char *fmt, ...) {
    if (level == RTAPI_MSG_ERR) {
        fprintf(stderr, "%s\n", fmt);
        abort();
    }
}

static int writes;
static void digital(int pin, char value) {
    assert(pin == 3 && value == 1);
    writes++;
}
static double velocity(int axis) { return axis == 1 ? 1.0 : 2.0; }
static double acceleration(int axis) { return axis == 1 ? 60.0 : 100.0; }

static void check_path(int blend) {
    static emcmot_status_t status = {.net_feed_scale=1.};
    static emcmot_config_t config = {.numDIO=4, .maxFeedScale=1., .arcBlendEnable=1,
        .arcBlendOptDepth=10, .arcBlendGapCycles=4, .arcBlendRampFreq=100.,
        .arcBlendTangentKinkRatio=.1};
    TP_STRUCT tp = {0};
    struct state_tag_t tag = {0};
    EmcPose goal = {0}, pos = {0};
    config.arcBlendEnable = blend;
    writes = 0;
    tpMotData(&status, &config);
    tpMotFunctions(digital, NULL, NULL, NULL, velocity, acceleration);
    assert(!tpCreate(&tp, 256, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, 1., 1.));
    assert(!tpSetVlimit(&tp, 1.));
    assert(!tpSetAmax(&tp, 60.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_PARABOLIC, .002));

    int added = 0, wrapped = 0;
    for (int tick = 0; tick < 50000; tick++) {
        // Keep feeding short alternating X/Y moves across the ring boundary.
        while (added < 320 && tp.queue._len < 20 && !tcqFull(&tp.queue)) {
            int end = tp.queue.end;
            assert(!tpSetId(&tp, added + 1));
            if (added % 40 == 0) assert(!tpSetDout(&tp, 3, 1, 0));
            if (added % 2) goal.tran.y += .02;
            else goal.tran.x += .02;
            assert(!tpAddLine(&tp, goal, 2, 1., 1., 60., 0, 0, -1, tag));
            wrapped |= tp.queue.end < end;
            added++;
        }
        if (added == 320 && tp.queue._len < 20) {
            PmCartesian center = goal.tran, normal = {0, 0, 1};
            center.x -= .1;
            goal.tran.x -= .1;
            goal.tran.y += .1;
            assert(!tpSetId(&tp, 321));
            assert(!tpAddCircle(&tp, goal, center, normal, 1, 3, 1., 1., 60., 0, 0, tag));
            added++;
        }
        if (tick == 100) assert(!tpPause(&tp));
        if (tick == 300) assert(!tpResume(&tp));
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0);
        EmcPose prev = pos;
        assert(!tpGetPos(&tp, &pos));
        double step = hypot(pos.tran.x - prev.tran.x, pos.tran.y - prev.tran.y);
        assert(step <= .001000001);
        if (tick >= 250 && tick < 300) assert(step == 0.);
        printf("%d %d %d %d %d %a %a %a %d\n", tick, rc, tpGetExecId(&tp),
            tpQueueDepth(&tp), tpActiveDepth(&tp), pos.tran.x, pos.tran.y, status.current_vel, writes);
        if (tpIsDone(&tp)) {
            fprintf(stderr, "blend=%d tick=%d added=%d wrapped=%d writes=%d depth=%d\n", blend, tick, added, wrapped, writes, tpQueueDepth(&tp));
            assert(added == 321 && wrapped && writes == 8 && !tpQueueDepth(&tp));
            assert(hypot(pos.tran.x-goal.tran.x, pos.tran.y-goal.tran.y) < 1e-9);
            return;
        }
    }
    abort();
}

// Mirror corners.ngc at the tp API, without wall-clock sampling or interpreter delays.
static int level, edges, analog_writes;
static void staircase_io(int pin, char value) {
    assert(pin == 0 && (value == 0 || value == 1));
    assert(writes < 2 && value == (writes == 0));
    if (value != level) edges++;
    level = value;
    writes++;
}
static void staircase_analog(int pin, double value) {
    assert(pin == 1 && analog_writes < 2);
    assert(value == (analog_writes == 0 ? .25 : .75));
    analog_writes++;
}
static double staircase_vel(int axis) { (void)axis; return 1.; }
static double staircase_acc(int axis) { (void)axis; return 20.; }

static double distance_to_leg(double x, double y) {
    return hypot(x - fmin(.02, fmax(0., x)), y);
}

static void staircase(void) {
    static emcmot_status_t status = {.net_feed_scale=1.};
    static emcmot_config_t config = {.numDIO=4, .numAIO=2, .maxFeedScale=1., .arcBlendEnable=1,
        .arcBlendOptDepth=50, .arcBlendGapCycles=4, .arcBlendRampFreq=100.,
        .arcBlendTangentKinkRatio=.1};
    TP_STRUCT tp = {0};
    EmcPose goal = {.tran={.5,.1,.15}}, pos = goal;
    writes = edges = level = analog_writes = 0;
    tpMotData(&status, &config);
    tpMotFunctions(staircase_io, staircase_analog, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, 1.));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_PARABOLIC, .002));
    assert(!tpSetPos(&tp, &goal));
    for (int i=0; i<32; ++i) {
        assert(!tpSetId(&tp, i+1));
        if (i == 0 || i == 16) {
            assert(!tpSetDout(&tp, 0, i == 0, 0));
            assert(!tpSetAout(&tp, 1, i == 0 ? .25 : .75, 0.));
        }
        int pair = i/2 + 1;
        if (i % 2) goal.tran.y = (10 + 2*pair)/100.;
        else goal.tran.x = (50 + 2*pair)/100.;
        assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
    }
    double peak = 0.;
    int tick = 0;
    do {
        assert(++tick < 10000);
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        double deviation = INFINITY;
        for (int j=0; j<16; ++j) {
            double x = pos.tran.x - (.5 + j*.02), y = pos.tran.y - (.1 + j*.02);
            deviation = fmin(deviation, distance_to_leg(x, y));
            deviation = fmin(deviation, distance_to_leg(y, x-.02));
        }
        assert(deviation <= .0020001 && fabs(pos.tran.z-.15) < 1e-9);
        peak = fmax(peak, deviation);
        printf("G64 %d %d %d %d %a %a %a %d %d %d %d\n", tick, rc, tpGetExecId(&tp),
               tpQueueDepth(&tp), pos.tran.x, pos.tran.y, status.current_vel, writes, edges, level, analog_writes);
    } while (!tpIsDone(&tp));
    fprintf(stderr, "G64 ticks=%d peak=%.9f mm writes=%d edges=%d\n", tick, peak, writes, edges);
    assert(peak > 1e-7 && writes == 2 && analog_writes == 2 && edges == 2 && level == 0 && !tpQueueDepth(&tp));
    assert(hypot(pos.tran.x-.82, pos.tran.y-.42) < 1e-9);
}

// Three non-tangent joins in a single contour, traversed both ways.
static void mixed(int direction) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numDIO=4, .maxFeedScale=1., .arcBlendEnable=1,
        .arcBlendOptDepth=50, .arcBlendGapCycles=4, .arcBlendRampFreq=100.,
        .arcBlendTangentKinkRatio=.1};
    TP_STRUCT tp = {0};
    const PmCartesian path[] = {{.82,.42,.15}, {.62,.42,.15}, {.42,.62,.15},
                                {.22,.82,.15}, {.22,.62,.15}};
    EmcPose pos = {.tran=path[direction > 0 ? 0 : 4]}, goal = pos;
    tpMotData(&status, &config);
    tpMotFunctions(staircase_io, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, 1.));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_PARABOLIC, .002));
    assert(!tpSetPos(&tp, &goal));
    for (int i=0; i<4; i++) {
        int leg = direction > 0 ? i : 3-i;
        goal.tran = path[direction > 0 ? leg+1 : leg];
        assert(!tpSetId(&tp, i+1));
        if (leg==0 || leg==3) {
            assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
        } else {
            PmCartesian center = {path[leg+1].x, path[leg].y, .15};
            // posemath counts extra revolutions: 0 for G3, -1 for G2.
            assert(!tpAddCircle(&tp, goal, center, (PmCartesian){0,0,1}, direction > 0 ? 0 : -1,
                                3, .5, 1., 20., 0, 0, (struct state_tag_t){0}));
        }
        // Require a real inserted arc at every join, not a parabolic fallback.
        assert(tp.queue._len == 2*i+1);
    }
    assert(tp.queue.start == 0);
    for (int i=0; i<7; i++) {
        const TC_STRUCT *t = &tp.queue.queue[i];
        if (i % 2) {
            assert(t->motion_type == TC_SPHERICAL);
            const SphericalArc *a = &t->coords.arc.xyz;
            printf("trim %d %d %a %a %a %a %a %a %a\n", direction, i,
                   a->center.x, a->center.y, a->radius, a->start.x, a->start.y, a->end.x, a->end.y);
        } else if (i==0 || i==6) {
            assert(t->motion_type == TC_LINEAR && t->target > 0. && t->target < .2-1e-7);
        } else {
            assert(t->motion_type == TC_CIRCULAR);
            assert(t->coords.circle.xyz.angle > 0. && t->coords.circle.xyz.angle < M_PI_2-1e-7);
        }
    }
    int tick = 0;
    double peak = 0.;
    do {
        assert(++tick < 10000);
        int rc = tpRunCycle(&tp, 1000000);
        EmcPose prev = pos;
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        assert(hypot(pos.tran.x-prev.tran.x, pos.tran.y-prev.tran.y) <= .000500001);
        assert(fabs(pos.tran.z-.15)<1e-9);
        double x = pos.tran.x, y = pos.tran.y;
        double deviation = fmin(hypot(x-fmin(.82, fmax(.62, x)), y-.42),
                                hypot(x-.22, y-fmin(.82, fmax(.62, y))));
        for (int j=1; j<=2; ++j) {
            double dx = x-path[j+1].x, dy = y-path[j].y;
            if (dx >= 0. && dy >= 0.) deviation = fmin(deviation, fabs(hypot(dx,dy)-.2));
        }
        assert(deviation <= .0020001);
        peak = fmax(peak, deviation);
        printf("mixed %d %d %d %d %a %a %a\n", direction, tick, tpGetExecId(&tp),
               tpQueueDepth(&tp), pos.tran.x, pos.tran.y, status.current_vel);
    } while (!tpIsDone(&tp));
    assert(hypot(pos.tran.x-goal.tran.x, pos.tran.y-goal.tran.y)<1e-9);
    assert(peak > 1e-7 && !tpQueueDepth(&tp));
    fprintf(stderr, "mixed direction=%d ticks=%d peak=%.9f mm\n", direction, tick, peak);
}

// Neither an oblique line/arc junction nor a sub-micron corner has room
// for a spherical blend. Both original moves must still reach the endpoint.
static void fallback(int tiny) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numDIO=4, .maxFeedScale=1., .arcBlendEnable=1,
        .arcBlendOptDepth=50, .arcBlendGapCycles=4, .arcBlendRampFreq=100.,
        .arcBlendTangentKinkRatio=.1};
    TP_STRUCT tp = {0};
    EmcPose pos = {0};
    EmcPose corner = {.tran={.2,0.,tiny ? 0. : .1}};
    double radius = tiny ? 3e-7 : .2;
    PmCartesian center = {.y=0., .x=corner.tran.x-radius, .z=corner.tran.z};
    EmcPose goal = {.tran={center.x,radius,center.z}};
    tpMotData(&status, &config);
    tpMotFunctions(staircase_io, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, 1.));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_PARABOLIC, tiny ? 1e-9 : .002));
    assert(!tpSetId(&tp, 1));
    assert(!tpAddLine(&tp, corner, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
    double line_target = tp.queue.queue[0].target;
    assert(!tpSetId(&tp, 2));
    assert(!tpAddCircle(&tp, goal, center, (PmCartesian){0,0,1}, 0,
                        3, .5, 1., 20., 0, 0, (struct state_tag_t){0}));
    assert(tp.queue._len == 2 && tp.queue.queue[0].motion_type == TC_LINEAR
           && tp.queue.queue[1].motion_type == TC_CIRCULAR);
    assert(tp.queue.queue[0].target == line_target);
    int tick = 0;
    do {
        assert(++tick < 3000);
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        printf("fallback %d %d %d %d %a %a %a %a\n", tiny, tick, tpGetExecId(&tp),
               tpQueueDepth(&tp), pos.tran.x, pos.tran.y, pos.tran.z, status.current_vel);
    } while (!tpIsDone(&tp));
    assert(hypot(hypot(pos.tran.x-goal.tran.x, pos.tran.y-goal.tran.y),
                 pos.tran.z-goal.tran.z) < 1e-9);
    fprintf(stderr, "fallback %s ticks=%d\n", tiny ? "short arc" : "noncoplanar", tick);
}

static void circle_path(int mode) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.maxFeedScale=1.};
    TP_STRUCT tp = {0};
    const double radius = .06;
    const EmcPose start = {.tran={radius,0,0}};
    const EmcPose goals[] = {{.tran={radius,0,0}}, {.tran={0,radius,0}},
                             {.tran={0,.061,.03}}, {.tran={0,-.059,-.03}}};
    const int turns[] = {-1,2,1,-2};
    const double sweeps[] = {-2.*M_PI,4.5*M_PI,2.5*M_PI,-2.5*M_PI};
    EmcPose pos = start, goal = goals[mode];
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, 1.));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    assert(!tpSetPos(&tp, &start));
    assert(!tpSetId(&tp, 1));
    assert(!tpAddCircle(&tp, goal, (PmCartesian){0,0,0}, (PmCartesian){0,0,1},
                        turns[mode], 3, .5, 1., 20., 0, 0, (struct state_tag_t){0}));
    const TC_STRUCT *segment = &tp.queue.queue[0];
    const SpiralArcLengthFit *fit = &segment->coords.circle.fit;
    assert(fit->spiral_in == (mode == 3));
    assert(fit->total_planar_length > 0.);
    assert(fabs(segment->target - hypot(fit->total_planar_length, goal.tran.z)) < 1e-12);
    printf("circle fit %d %d %a %a %a %a\n", mode, fit->spiral_in,
           fit->b0, fit->b1, fit->total_planar_length, segment->target);
    double swept = 0.;
    int tick = 0;
    do {
        assert(++tick < 5000);
        EmcPose prev = pos;
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        double x = pos.tran.x, y = pos.tran.y, z = pos.tran.z;
        double dx = x-prev.tran.x, dy = y-prev.tran.y, dz = z-prev.tran.z;
        // Spiral progress uses a quadratic length fit. Allow a small
        // difference between nominal feed and the chord per servo period.
        assert(hypot(hypot(dx,dy),dz) <= .00051);
        double increment = atan2(prev.tran.x*y-prev.tran.y*x, prev.tran.x*x+prev.tran.y*y);
        assert(increment * sweeps[mode] >= -1e-12);
        swept += increment;
        double fraction = swept / sweeps[mode];
        double end_radius = hypot(goal.tran.x, goal.tran.y);
        assert(fabs(hypot(x,y) - (radius + fraction*(end_radius-radius))) < 1e-9);
        assert(fabs(z - fraction*goal.tran.z) < 1e-9);
        printf("circle %d %d %d %d %a %a %a %a\n", mode, tick, tpGetExecId(&tp),
               tpQueueDepth(&tp), x, y, z, status.current_vel);
    } while (!tpIsDone(&tp));
    assert(fabs(swept-sweeps[mode]) < 1e-9 && !tpQueueDepth(&tp));
    assert(hypot(hypot(pos.tran.x-goal.tran.x, pos.tran.y-goal.tran.y),
                 pos.tran.z-goal.tran.z) < 1e-9);
    fprintf(stderr, "circle case=%d ticks=%d sweep=%.1f deg\n", mode, tick, swept*180./M_PI);
}

static void oblique_circle(void) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.maxFeedScale=1.};
    TP_STRUCT tp = {0};
    const EmcPose start = {.tran={.06,0.,0.}};
    const EmcPose goal = {.tran={0.,.062*.8 + .02*.6,-.062*.6 + .02*.8}};
    const PmCartesian center = {0.,.009,.012};
    const PmCartesian normal = {0.,3.,4.};
    EmcPose pos = start;
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, 1.));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    assert(!tpSetPos(&tp, &start));
    assert(!tpSetId(&tp, 23));
    assert(!tpAddCircle(&tp, goal, center, normal, 0, 3, .5, 1., 20., 0, 0, (struct state_tag_t){0}));
    const PmCircle *circle = &tp.queue.queue[0].coords.circle.xyz;
    assert(hypot(circle->center.y, circle->center.z) < 1e-12);
    assert(fabs(circle->normal.y-.6) < 1e-12 && fabs(circle->normal.z-.8) < 1e-12);
    assert(fabs(circle->rHelix.y-.012) < 1e-12 && fabs(circle->rHelix.z-.016) < 1e-12);
    assert(fabs(circle->angle-M_PI/2.) < 1e-12 && fabs(circle->spiral-.002) < 1e-12);
    printf("oblique geometry %a %a %a %a %a %a\n", circle->center.y, circle->center.z,
           circle->rHelix.y, circle->rHelix.z, circle->angle, circle->spiral);
    int tick = 0;
    while (!tpIsDone(&tp)) {
        assert(++tick < 500);
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        double radial = .8*pos.tran.y - .6*pos.tran.z;
        double axial = .6*pos.tran.y + .8*pos.tran.z;
        double turn = atan2(radial,pos.tran.x) / (M_PI/2.);
        assert(fabs(hypot(radial,pos.tran.x) - (.06 + turn*.002)) < 1e-9);
        assert(fabs(axial - turn*.02) < 1e-9);
        printf("oblique motion %d %d %a %a %a\n", tick, rc, pos.tran.x, pos.tran.y, pos.tran.z);
    }
    assert(fabs(pos.tran.x-goal.tran.x) < 1e-9 && fabs(pos.tran.y-goal.tran.y) < 1e-9 &&
           fabs(pos.tran.z-goal.tran.z) < 1e-9 && !tpQueueDepth(&tp));
}

static void single_segment(int abort_move) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.maxFeedScale=1.};
    TP_STRUCT tp = {0};
    EmcPose pos = {0}, goal = {.tran={.8,0.,0.}};
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .8, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    assert(!tpSetId(&tp, 1));
    assert(!tpAddLine(&tp, goal, 2, .8, 1., 20., 0, 0, -1, (struct state_tag_t){0}));

    double held = 0., abort_pos = 0.;
    int tick = 0;
    do {
        assert(++tick < 3000);
        if (tick == 125) status.net_feed_scale = .25;
        if (tick == 225) assert(!tpPause(&tp));
        if (tick == 351) {
            assert(!tpResume(&tp));
            status.net_feed_scale = 1.;
        }
        if (abort_move && tick == 550) {
            abort_pos = pos.tran.x;
            assert(!tpAbort(&tp));
        }
        double prev_x = pos.tran.x, prev_vel = status.current_vel;
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        assert(pos.tran.x >= prev_x && pos.tran.x - prev_x <= .000500001);
        assert(status.current_vel >= 0. && status.current_vel <= .500000001);
        assert(fabs(status.current_vel - prev_vel) <= .020000001);
        if (tick == 100) assert(fabs(status.current_vel - .5) < 1e-9);
        if (tick == 200) assert(fabs(status.current_vel - .2) < 1e-9);
        if (tick == 300) held = pos.tran.x;
        if (tick >= 300 && tick <= 350) {
            assert(pos.tran.x == held && status.current_vel == 0.);
        }
        if (tick == 450) assert(fabs(status.current_vel - .5) < 1e-9);
        printf("profile %d %d %d %d %a %a %a\n", abort_move, tick, rc,
               tpQueueDepth(&tp), pos.tran.x, status.current_vel, status.current_vel - prev_vel);
    } while (!tpIsDone(&tp));
    assert(!tpQueueDepth(&tp) && status.current_vel == 0.);
    if (abort_move) {
        assert(abort_pos > 0. && pos.tran.x > abort_pos && pos.tran.x < goal.tran.x);
    } else {
        assert(fabs(pos.tran.x - goal.tran.x) < 1e-9);
    }
    fprintf(stderr, "single segment %s ticks=%d\n", abort_move ? "abort" : "completion", tick);
}

static void parabolic_path(void) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numDIO=4, .maxFeedScale=1., .arcBlendEnable=0};
    TP_STRUCT tp = {0};
    EmcPose pos = {0};
    const EmcPose corner = {.tran={.3,0.,0.}}, goal = {.tran={.3,.24,0.}};
    writes = edges = level = 0;
    tpMotData(&status, &config);
    tpMotFunctions(staircase_io, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));

    assert(!tpSetTermCond(&tp, TC_TERM_COND_PARABOLIC, .02));
    assert(!tpSetId(&tp, 1));
    assert(!tpSetDout(&tp, 0, 1, 0));
    assert(!tpAddLine(&tp, corner, 2, .5, 1., 12., 0, 0, -1, (struct state_tag_t){0}));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    assert(!tpSetId(&tp, 2));
    assert(!tpSetDout(&tp, 0, 0, 0));
    assert(!tpAddLine(&tp, goal, 2, .35, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
    assert(tp.queue._len == 2 && tp.queue.queue[0].term_cond == TC_TERM_COND_PARABOLIC);

    int tick = 0, overlap_ticks = 0, pause_tick = 0;
    do {
        assert(++tick < 2500);
        EmcPose prev = pos;
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        double x = pos.tran.x, y = pos.tran.y;
        assert(x >= prev.tran.x-1e-12 && y >= prev.tran.y-1e-12);
        assert(hypot(x-prev.tran.x,y-prev.tran.y) < .000850001);
        if (x < corner.tran.x-1e-8 && y > 1e-8 && tp.queue._len == 2) {
            overlap_ticks++;
            if (!pause_tick) {
                assert(tp.queue.queue[0].blending_next && tp.queue.queue[1].is_blending);
                pause_tick = tick;
                assert(!tpPause(&tp));
            }
        }
        if (pause_tick && tick >= pause_tick+100 && tick < pause_tick+120) {
            assert(x == prev.tran.x && y == prev.tran.y && status.current_vel == 0.);
        }
        if (pause_tick && tick == pause_tick+120) assert(!tpResume(&tp));
        printf("parabolic %d %d %d %d %a %a %a %d %d\n", tick, rc, tpGetExecId(&tp),
               tpQueueDepth(&tp), x, y, status.current_vel, writes, overlap_ticks);
    } while (!tpIsDone(&tp));
    assert(overlap_ticks > 1 && pause_tick > 0 && writes == 2 && edges == 2 && level == 0);
    assert(hypot(pos.tran.x-goal.tran.x,pos.tran.y-goal.tran.y) < 1e-9);
    fprintf(stderr, "parabolic ticks=%d overlap=%d writes=%d\n", tick, overlap_ticks, writes);
}

// Collinear moves with a boundary inside the servo period. Assert both
// sides of the majority-time rule for execution status and synchronized IO.
static void tangent_handoff(int first_majority) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numDIO=4, .maxFeedScale=1., .arcBlendOptDepth=50, .arcBlendRampFreq=100.};
    TP_STRUCT tp = {0};
    EmcPose pos = {0}, corner = {.tran={first_majority ? .1731 : .17338,0.,0.}},
        goal = {.tran={.34,0.,0.}};
    writes = 0;
    tpMotData(&status, &config);
    tpMotFunctions(digital, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_TANGENT, 0.));
    assert(!tpSetId(&tp, 11));
    assert(!tpAddLine(&tp, corner, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    assert(!tpSetId(&tp, 12));
    assert(!tpSetDout(&tp, 3, 1, 0));
    assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));

    int tick = 0, split_seen = 0, output_tick = 0;
    do {
        assert(++tick < 2000);
        TC_STRUCT *head = &tp.queue.queue[tp.queue.start];
        int split = tp.queue._len == 2 && head->splitting;
        double used = head->cycle_time, exit = head->term_vel;
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        if (split) {
            assert(!split_seen && used > 0. && used < .001 && (used > .0005) == first_majority);
            assert(fabs(exit-.5) < 1e-9);
            assert(fabs(pos.tran.x-(corner.tran.x+(.001-used)*exit)) < 1e-9);
            split_seen = tick;
            fprintf(stderr, "tangent split=%.9f s id=%d writes=%d\n", used, tpGetExecId(&tp), writes);
            assert(tpGetExecId(&tp) == (first_majority ? 11 : 12));
            assert(writes == (first_majority ? 0 : 1));
        }
        if (writes && !output_tick) output_tick = tick;
        printf("tangent %d %d %d %d %a %a %d\n", first_majority, tick, rc,
               tpGetExecId(&tp), pos.tran.x, status.current_vel, writes);
    } while (!tpIsDone(&tp));
    assert(split_seen && output_tick == split_seen + first_majority && writes == 1);
    assert(fabs(pos.tran.x - goal.tran.x) < 1e-9);
}

static void lookahead_path(void) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.maxFeedScale=1., .arcBlendOptDepth=3, .arcBlendRampFreq=100.};
    TP_STRUCT tp = {0};
    EmcPose pos = {0}, goal = {0};
    const double ends[] = {.06, .062, .082, .084, .088, .092, .124, .16};
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_TANGENT, 0.));

    double short_tail_exit = 0., active_exit = 0.;
    int tick = 0;
    for (int i=0; i<8; ++i) {
        if (i == 3) {
            // Advance the front past the optimizer's 25% cutoff with the
            // following segments still queued, then append another short leg.
            while (tp.queue.queue[0].progress < .017) {
                assert(++tick < 100);
                assert(tpRunCycle(&tp, 1000000) >= 0 && tp.queue.start == 0);
                assert(!tpGetPos(&tp, &pos));
                printf("lookahead-motion %d %d %a %a\n", tick, tpGetExecId(&tp),
                       pos.tran.x, status.current_vel);
            }
            active_exit = tp.queue.queue[0].finalvel;
        }
        goal.tran.x = ends[i];
        assert(!tpSetId(&tp, i+1));
        assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
        assert(tp.queue.start == 0 && tp.queue._len == i+1);
        if (i == 1) {
            short_tail_exit = tp.queue.queue[0].finalvel;
            assert(fabs(short_tail_exit - .2) < 1e-9);
        }
        if (i == 2) assert(tp.queue.queue[0].finalvel > short_tail_exit);
        if (i >= 3) assert(tp.queue.queue[0].finalvel == active_exit);
        for (int j=0; j<=i; ++j) {
            const TC_STRUCT *seg = &tp.queue.queue[j];
            assert(seg->finalvel >= 0. && seg->finalvel <= 1.);
            printf("lookahead-plan %d %d %d %d %a %a\n", i, j, seg->active_depth,
                   seg->optimization_state, seg->finalvel, seg->maxvel);
        }
    }

    do {
        assert(++tick < 1000);
        double prev = pos.tran.x;
        assert(tpRunCycle(&tp, 1000000) >= 0 && !tpGetPos(&tp, &pos));
        assert(pos.tran.x >= prev-1e-12 && pos.tran.x-prev <= .000500001);
        assert(status.current_vel >= 0. && status.current_vel <= .500000001);
        printf("lookahead-motion %d %d %a %a\n", tick, tpGetExecId(&tp),
               pos.tran.x, status.current_vel);
    } while (!tpIsDone(&tp));
    assert(fabs(pos.tran.x-goal.tran.x) < 1e-9 && !tpQueueDepth(&tp));
    fprintf(stderr, "lookahead ticks=%d short-tail=%f active-exit=%f\n",
            tick, short_tail_exit, active_exit);
}

static void reverse_cycle_path(void) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.maxFeedScale=1.};
    TP_STRUCT tp = {0};
    EmcPose pos = {0}, goal = {0};
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    for (int id=1; id<=4; ++id) {
        assert(!tpSetId(&tp, id));
        goal.tran.x = .04 * id;
        assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
    }

    int phase = 0, tick = 0;
    while (!tpIsDone(&tp)) {
        assert(++tick < 2500);
        if (phase == 0 && pos.tran.x > .094) {
            assert(tp.queue._rlen == 2 && status.current_vel > 0.);
            assert(tpSetRunDir(&tp, TC_DIR_REVERSE) == TP_ERR_FAIL);
            assert(!tpPause(&tp));
            phase = 1;
        } else if (phase == 1 && status.current_vel == 0.) {
            assert(!tpSetRunDir(&tp, TC_DIR_REVERSE));
            assert(!tpResume(&tp));
            phase = 2;
        } else if (phase == 2 && pos.tran.x < .025) {
            assert(tp.queue._rlen == 0 && tpQueueDepth(&tp) == 4 && status.current_vel > 0.);
            assert(tpSetRunDir(&tp, TC_DIR_FORWARD) == TP_ERR_FAIL);
            assert(!tpPause(&tp));
            phase = 3;
        } else if (phase == 3 && status.current_vel == 0.) {
            assert(!tpSetRunDir(&tp, TC_DIR_FORWARD));
            assert(!tpResume(&tp));
            phase = 4;
        }
        double previous = pos.tran.x;
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        double delta = pos.tran.x - previous;
        assert(tp.reverse_run ? delta <= 1e-12 : delta >= -1e-12);
        printf("reverse-cycle %d %d %d %d %d %d %a %a\n", tick, phase, rc,
               tpGetExecId(&tp), tpQueueDepth(&tp), tp.queue._rlen, pos.tran.x, status.current_vel);
    }
    assert(phase == 4 && !tpQueueDepth(&tp) && fabs(pos.tran.x-goal.tran.x) < 1e-9);
    fprintf(stderr, "reverse cycle paused, crossed reverse history and finished forward in %d ticks\n", tick);
}

static void lookahead_wrapped(int use_gaps) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.maxFeedScale=1., .arcBlendOptDepth=0};
    TP_STRUCT tp = {0};
    EmcPose goal = {0};
    const double maximum = use_gaps ? 10. : .5;
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, maximum));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    // Start with an empty ring near its boundary, then enqueue past the end.
    int start = tp.queue.size - 4;
    tp.queue.start = tp.queue.end = tp.queue.rend = start;
    for (int i=0; i<11; ++i) {
        if (i == 10) {
            config.arcBlendOptDepth = 15;
            for (int j=0; j<i; ++j) {
                TC_STRUCT *seg = &tp.queue.queue[(start+j) % tp.queue.size];
                seg->active_depth = 12345;
                seg->optimization_state = TC_OPTIM_UNTOUCHED;
            }
        }
        int gap = use_gaps && (i == 3 || i == 6);
        assert(!tpSetTermCond(&tp, gap ? TC_TERM_COND_EXACT : TC_TERM_COND_TANGENT, 0.));
        assert(!tpSetId(&tp, i+1));
        goal.tran.x = .05 * (i+1);
        assert(!tpAddLine(&tp, goal, 2, .5, maximum, 20., 0, 0, -1, (struct state_tag_t){0}));
    }
    assert(tpQueueDepth(&tp) == 11 && tp.queue.end < tp.queue.start);
    for (int i=0; i<11; ++i) {
        const TC_STRUCT *seg = &tp.queue.queue[(start+i) % tp.queue.size];
        if (i < 10) {
            int visited = use_gaps ? i >= 5 && i != 7 : i >= 4;
            assert((seg->active_depth != 12345) == visited);
        }
        printf("lookahead-wrap %d %d %d %d %a %a\n", use_gaps, i, seg->active_depth,
               seg->optimization_state, seg->finalvel, seg->maxvel);
    }
}

static void spindle_velocity_path(void) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numSpindles=2, .maxFeedScale=1.};
    TP_STRUCT tp = {0};
    EmcPose pos = {0}, goal = {0};
    const double pitch = .04;
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    assert(!tpSetSpindleSync(&tp, 1, pitch, 1));
    for (int i=0; i<3; i++) {
        if (i == 2) assert(!tpSetSpindleSync(&tp, 1, 0., 0));
        goal.tran.x = .12 * (i+1);
        assert(!tpSetId(&tp, i+1));
        assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
    }
    status.spindle_status[0].spindleSpeedIn = 3.;
    status.spindle_status[1].spindleSpeedIn = 10.;
    TC_STRUCT *records = tp.queue.queue;
    assert(records[0].synchronized == TC_SYNC_VELOCITY &&
           records[1].synchronized == TC_SYNC_VELOCITY &&
           records[2].synchronized == TC_SYNC_NONE);
    const double unsynced_target = records[2].target_vel;

    double stopped = 0., paused = 0.;
    int tick = 0;
    do {
        assert(++tick < 2500);
        if (tick == 120) status.spindle_status[1].spindleSpeedIn = 0.;
        if (tick == 230) status.spindle_status[1].spindleSpeedIn = -5.;
        if (tick == 350) assert(!tpPause(&tp));
        if (tick == 460) assert(!tpResume(&tp));
        if (tick == 530) status.net_feed_scale = .5;
        if (tick == 610) {
            status.net_feed_scale = 1.;
            status.spindle_status[1].spindleSpeedIn = 10.;
        }
        int head_index = tp.queue.start;
        double prev = pos.tran.x;
        int rc = tpRunCycle(&tp, 1000000);
        assert(rc >= 0 && !tpGetPos(&tp, &pos));
        assert(pos.tran.x >= prev-1e-12 && pos.tran.x-prev <= .000500001);
        assert(records[2].target_vel == unsynced_target);
        if (head_index < 2) {
            double expected = fabs(status.spindle_status[1].spindleSpeedIn) * pitch;
            assert(records[head_index].target_vel == expected);
            if (head_index == 0) assert(records[1].target_vel == expected);
        }
        if (tick == 100) assert(fabs(status.current_vel-.4) < 1e-9);
        if (tick == 180) stopped = pos.tran.x;
        if (tick >= 180 && tick < 230) assert(pos.tran.x == stopped && status.current_vel == 0.);
        if (tick == 300) assert(fabs(status.current_vel-.2) < 1e-9);
        if (tick == 410) paused = pos.tran.x;
        if (tick >= 410 && tick < 460) assert(pos.tran.x == paused && status.current_vel == 0.);
        if (tick == 580) assert(fabs(status.current_vel-.1) < 1e-9);
        printf("spindle-velocity %d %d %d %a %a %a %a\n", tick, rc, tpGetExecId(&tp),
               pos.tran.x, status.current_vel, records[0].target_vel, records[1].target_vel);
    } while (!tpIsDone(&tp));
    assert(fabs(pos.tran.x-goal.tran.x) < 1e-9 && !tpQueueDepth(&tp));
    fprintf(stderr, "spindle velocity ticks=%d stop=%f pause=%f\n", tick, stopped, paused);
}

static int rotary_request, rotary_unlocked;

static void indexed_axis_request(int axis, int unlock) {
    assert(axis == 3);
    rotary_request = unlock;
}

static int indexed_axis_unlocked(int axis) {
    assert(axis == 3);
    return rotary_unlocked;
}

static void synchronized_rotary_lock(void) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numSpindles=1, .maxFeedScale=1.};
    TP_STRUCT tp = {0};
    EmcPose pos = {0}, goal = {.tran={.05,0.,0.}};
    const double pitch = .04;
    rotary_request = -1;
    rotary_unlocked = 0;
    status.spindle_status[0].spindleSpeedIn = 10.;
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, indexed_axis_request, indexed_axis_unlocked,
            staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    assert(!tpSetSpindleSync(&tp, 0, pitch, 1));
    assert(!tpSetId(&tp, 21));
    assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, 3, (struct state_tag_t){0}));

    for (int i=0; i<4; ++i) {
        assert(tpRunCycle(&tp, 1000000) == TP_ERR_WAITING && rotary_request == 1);
        assert(!tpGetPos(&tp, &pos) && pos.tran.x == 0. && tpQueueDepth(&tp) == 1);
        printf("rotary unlock %d %d %a\n", i, rotary_request, pos.tran.x);
    }
    rotary_unlocked = 1;
    int tick = 0;
    do {
        assert(++tick < 300);
        assert(tpRunCycle(&tp, 1000000) == TP_ERR_OK);
        assert(!tpGetPos(&tp, &pos));
        printf("rotary travel %d %a %a\n", tick, pos.tran.x, status.current_vel);
    } while (rotary_request != 0);
    assert(fabs(pos.tran.x - goal.tran.x) < 1e-9 && tpQueueDepth(&tp) == 1);

    for (int i=0; i<4; ++i) {
        assert(tp.spindle.offset == 0.); // Apply the offset once, when the lock engages.
        assert(tpRunCycle(&tp, 1000000) == TP_ERR_OK && rotary_request == 0);
        assert(!tpGetPos(&tp, &pos) && fabs(pos.tran.x - goal.tran.x) < 1e-9);
        assert(tpQueueDepth(&tp) == 1);
        printf("rotary lock %d %a %a\n", i, pos.tran.x, tp.spindle.offset);
    }
    rotary_unlocked = 0;
    assert(tpRunCycle(&tp, 1000000) == TP_ERR_OK && tp.queue._len == 0);
    assert(tp.spindle.offset == goal.tran.x / pitch);
    printf("rotary completed %a\n", tp.spindle.offset);
    assert(tpRunCycle(&tp, 1000000) == TP_ERR_WAITING && tpIsDone(&tp) && !tpQueueDepth(&tp));
}

static void spindle_position_path(int direction) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numSpindles=2, .maxFeedScale=1.};
    TP_STRUCT tp = {0};
    EmcPose pos = {0}, goal = {.tran={0.,0.,.14}};
    const double pitch = .04;
    spindle_status_t *spindle = &status.spindle_status[0];
    spindle->direction = direction;
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    assert(!tpSetSpindleSync(&tp, 0, pitch, 0));
    assert(!tpSetId(&tp, 11));
    struct state_tag_t tag = {.fields = {[GM_FIELD_MOTION_MODE] = 330}};
    assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 1, -1, tag));
    TC_STRUCT *s = &tp.queue.queue[0];
    assert(s->synchronized == TC_SYNC_POSITION && s->progress == 0.);

    for (int i=0; i<8; ++i) {
        if (i == 1) spindle->at_speed = 1;
        if (i == 3) status.spindle_status[1].at_speed = 1;
        spindle->spindleRevs = direction * (10. + i*.005);
        assert(tpRunCycle(&tp, 1000000) == TP_ERR_WAITING);
        assert(!tpGetPos(&tp, &pos) && pos.tran.z == 0. && !status.spindleSync);
        assert(!!spindle->spindle_index_enable == (i >= 3));
        assert(tpGetExecTag(&tp).fields[GM_FIELD_MOTION_MODE] != 330);
        printf("spindle-index %d %d %d %d\n", direction, i, spindle->at_speed,
               spindle->spindle_index_enable);
    }
    // The simulated encoder acknowledges the index and zeros the count.
    spindle->spindle_index_enable = 0;
    int tick = 0, catch_up_seen = 0, tracking_seen = 0;
    double phase = 0., held = 0., tracking_start = 0.;
    do {
        assert(++tick < 1800);
        if (tick < 240 || tick >= 340) phase += .005;
        spindle->spindleRevs = direction * phase;
        double prev = pos.tran.z;
        int rc = tpRunCycle(&tp, 1000000);
        assert(!tpGetPos(&tp, &pos));
        if (tpIsDone(&tp)) {
            assert(rc == TP_ERR_WAITING && !status.spindleSync);
            break;
        }
        assert(rc == TP_ERR_OK && status.spindleSync);
        assert(tpGetExecTag(&tp).fields[GM_FIELD_MOTION_MODE] == 330);
        assert(pos.tran.z >= prev-1e-12 && pos.tran.z-prev <= .001000001);
        assert(s->target_vel >= 0. && isfinite(s->target_vel));
        catch_up_seen |= s->sync_accel != 0;
        tracking_seen |= (catch_up_seen && s->sync_accel == 0);
        if (tick == 320) held = pos.tran.z;
        if (tick >= 320 && tick < 340) assert(pos.tran.z == held && status.current_vel == 0.);
        if (tick == 180 || tick == 530) tracking_start = pos.tran.z;
        if (tick == 200 || tick == 550) {
            assert(tracking_seen && fabs(pos.tran.z-(phase-tp.spindle.offset)*pitch) < .001);
            // Test mean feed across multiple cycles of the error correction.
            assert(fabs(pos.tran.z-tracking_start-.004) < 1e-4);
        }
        printf("spindle-position %d %d %d %a %a %a %a\n", direction, tick, s->sync_accel,
               pos.tran.z, status.current_vel, s->target_vel, tp.spindle.offset);
    } while (1);
    assert(catch_up_seen && tracking_seen && !tpQueueDepth(&tp));
    assert(fabs(pos.tran.z-goal.tran.z) < 1e-9);
    fprintf(stderr, "spindle position direction=%d ticks=%d\n", direction, tick);
}

static void rigid_tap_path(int direction, double scale) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numSpindles=1, .maxFeedScale=1.};
    TP_STRUCT tp = {0};
    EmcPose pos = {0}, depth = {.tran={0.,0.,-.12}};
    const double pitch = .04;
    spindle_status_t *spindle = &status.spindle_status[0];
    spindle->direction = direction;
    spindle->speed = direction * 300.;
    spindle->at_speed = 1;
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .6, 1.));
    assert(!tpSetVlimit(&tp, .6));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetSpindleSync(&tp, 0, pitch, 0));
    assert(!tpSetId(&tp, 11));
    assert(!tpAddRigidTap(&tp, depth, .6, 1., 20., 0, scale, (struct state_tag_t){0}));
    TC_STRUCT *segment = &tp.queue.queue[0];
    assert(tpRunCycle(&tp, 1000000) == TP_ERR_WAITING);
    assert(spindle->spindle_index_enable && segment->coords.rigidtap.state == RIGIDTAP_START);
    spindle->spindle_index_enable = 0;

    int tick = 0;
    RIGIDTAP_STATE phase = RIGIDTAP_START;
    double spindle_revs = 0., spindle_rps = direction * 5.;
    while (!tpIsDone(&tp)) {
        assert(++tick < 3000);
        // Slew the simulated spindle through zero after each speed command.
        double delta = spindle->speed / 60. - spindle_rps;
        spindle_rps += fmax(-.2, fmin(.2, delta));
        spindle_revs += .001 * spindle_rps;
        spindle->spindleRevs = spindle_revs;
        spindle->spindleSpeedIn = spindle_rps;
        double previous_z = pos.tran.z;
        int rc = tpRunCycle(&tp, 1000000);
        assert(!tpGetPos(&tp, &pos));
        if (tpIsDone(&tp)) {
            assert(rc == TP_ERR_WAITING && !status.spindleSync);
            break;
        }
        assert(rc == TP_ERR_OK && fabs(pos.tran.z-previous_z) < .001000001);
        RIGIDTAP_STATE next = segment->coords.rigidtap.state;
        if (next != phase) {
            assert(next == phase + 1);
            phase = next;
            if (phase == REVERSING) {
                assert(previous_z <= depth.tran.z && spindle->speed == -direction * 300. * scale);
            } else if (phase == RETRACTION) {
                assert(direction * spindle_rps < 0. && pos.tran.z <= depth.tran.z);
            } else if (phase == FINAL_REVERSAL) {
                assert(previous_z >= -1e-9 && fabs(spindle->speed-direction*300.) < 1e-9);
            } else if (phase == FINAL_PLACEMENT) {
                assert(direction * spindle_rps > 0. && !segment->synchronized);
            }
        }
        printf("rigid-tap %d %d %d %d %a %a %a %a %a\n", direction, tick, phase,
               segment->synchronized, pos.tran.z, status.current_vel, spindle->speed,
               segment->target, segment->target_vel);
    }
    assert(phase == FINAL_PLACEMENT && !tpQueueDepth(&tp));
    assert(fabs(pos.tran.z) < 1e-9 && fabs(spindle->speed-direction*300.) < 1e-9);
    fprintf(stderr, "rigid tap direction=%d scale=%.2f ticks=%d\n", direction, scale, tick);
}

static void pose_axes(const EmcPose *pos, double axes[9]) {
    axes[0] = pos->tran.x;
    axes[1] = pos->tran.y;
    axes[2] = pos->tran.z;
    axes[3] = pos->a;
    axes[4] = pos->b;
    axes[5] = pos->c;
    axes[6] = pos->u;
    axes[7] = pos->v;
    axes[8] = pos->w;
}

static void nine_axis_path(void) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.maxFeedScale=1.};
    TP_STRUCT tp = {0};
    EmcPose pos;
    const EmcPose waypoints[] = {
        {.tran={0.,0.,0.}, .a=.12, .b=.07, .c=-.1, .u=.09, .v=.04, .w=-.07},
        {.tran={.2,.1,.05}, .a=.18, .b=.02, .c=-.07, .u=.13, .v=.01, .w=-.09},
        {.tran={.3,.2,.09}, .a=.15, .b=.04, .c=-.13, .u=.11, .v=.05, .w=-.02},
        {.tran={.3,.2,.09}, .a=.23, .b=.01, .c=-.17, .u=.11, .v=.05, .w=-.02},
        {.tran={.3,.2,.09}, .a=.23, .b=.01, .c=-.17, .u=.07, .v=.06, .w=-.08},
    };
    const PmCartesian center = {.2,.2,.05}, normal = {0.,0.,1.};
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetPos(&tp, &waypoints[0]));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    int tick = 0;
    for (int id = 1; id <= 4; id++) {
        assert(!tpSetId(&tp, id));
        if (id == 2) {
            assert(!tpAddCircle(&tp, waypoints[id], center, normal, 0, 3,
                        .4, 1., 20., 0, 0, (struct state_tag_t){0}));
        } else {
            assert(!tpAddLine(&tp, waypoints[id], 2, .4, 1., 20.,
                        0, 0, -1, (struct state_tag_t){0}));
        }
        assert(tpQueueDepth(&tp) == 1);
        double actual[9], start[9], end[9];
        pose_axes(&waypoints[id - 1], start);
        pose_axes(&waypoints[id], end);
        int saw_interior = 0;
        while (!tpIsDone(&tp)) {
            assert(++tick < 5000);
            int rc = tpRunCycle(&tp, 1000000);
            assert(rc >= 0 && !tpGetPos(&tp, &pos));
            pose_axes(&pos, actual);
            double fraction;
            if (id == 2) {
                assert(fabs(hypot(actual[0] - center.x, actual[1] - center.y) - .1) < 1e-9);
                fraction = atan2(actual[0] - center.x, center.y - actual[1]) / (acos(-1.) / 2.);
            } else {
                int axis = id == 1 ? 0 : id == 3 ? 3 : 6;
                fraction = (actual[axis] - start[axis]) / (end[axis] - start[axis]);
            }
            assert(fraction >= -1e-9 && fraction <= 1. + 1e-9);
            for (int axis = id == 2 ? 2 : 0; axis < 9; axis++) {
                assert(fabs(actual[axis] - (start[axis] + fraction * (end[axis] - start[axis]))) < 1e-9);
            }
            saw_interior |= fraction > .25 && fraction < .75;
            printf("nine-axis %d %d %d", tick, id, rc);
            for (int axis = 0; axis < 9; axis++) printf(" %a", actual[axis]);
            putchar('\n');
        }
        assert(saw_interior && !tpQueueDepth(&tp));
        for (int axis = 0; axis < 9; axis++) assert(fabs(actual[axis] - end[axis]) < 1e-9);
    }
    fprintf(stderr, "nine-axis line, helix, ABC and UVW ticks=%d\n", tick);
}

static int wide_digital_writes, wide_analog_writes;

static void wide_digital(int channel, char value) {
    const int channels[] = {0, 32, 63, 63};
    const int values[] = {1, 1, 0, 1};
    assert(wide_digital_writes < 4);
    assert(channel == channels[wide_digital_writes] && value == values[wide_digital_writes]);
    wide_digital_writes++;
    printf("wide digital %d %d\n", channel, value);
}

static void wide_analog(int channel, double value) {
    const int channels[] = {8, 40, 63};
    const double values[] = {-.125, .25, .75};
    assert(wide_analog_writes < 3);
    assert(channel == channels[wide_analog_writes] && value == values[wide_analog_writes]);
    wide_analog_writes++;
    printf("wide analog %d %a\n", channel, value);
}

static void wide_synchronized_io(void) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numDIO=64, .numAIO=64, .maxFeedScale=1.};
    TP_STRUCT tp = {0};
    EmcPose goal = {.tran={.08,0.,0.}};
    wide_digital_writes = wide_analog_writes = 0;
    tpMotData(&status, &config);
    tpMotFunctions(wide_digital, wide_analog, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 512, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_EXACT, 0.));
    assert(!tpSetDout(&tp, 0, 1, 0));
    assert(!tpSetDout(&tp, 32, 1, 0));
    assert(!tpSetDout(&tp, 63, 1, 0));
    assert(!tpSetDout(&tp, 63, 0, 0)); // Last command for this channel wins.
    assert(!tpSetAout(&tp, 8, -.125, 0.));
    assert(!tpSetAout(&tp, 40, .25, 0.));
    assert(!tpSetAout(&tp, 63, .75, 0.));
    assert(tp.syncdio.dio_mask == (1ULL | (1ULL << 32) | (1ULL << 63)));
    assert(tp.syncdio.aio_mask == ((1ULL << 8) | (1ULL << 40) | (1ULL << 63)));
    assert(tpSetDout(&tp, -1, 0, 0) == TP_ERR_FAIL);
    assert(tpSetDout(&tp, 64, 0, 0) == TP_ERR_FAIL);
    assert(tpSetAout(&tp, 64, 0., 0.) == TP_ERR_FAIL);
    assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
    assert(!tp.syncdio.anychanged && !tp.syncdio.dio_mask && !tp.syncdio.aio_mask);

    assert(!tpSetDout(&tp, 63, 1, 0));
    goal.tran.x = .16;
    assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
    goal.tran.x = .24;
    assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, (struct state_tag_t){0}));
    assert(!wide_digital_writes && !wide_analog_writes);
    int tick = 0;
    while (!tpIsDone(&tp)) {
        assert(++tick < 2000);
        assert(tpRunCycle(&tp, 1000000) >= 0);
    }
    assert(!tpQueueDepth(&tp) && wide_digital_writes == 4 && wide_analog_writes == 3);
    fprintf(stderr, "wide synchronized IO: %d digital and %d analog writes\n",
            wide_digital_writes, wide_analog_writes);
}

static void rejected_enqueue_io(void) {
    emcmot_status_t status = {.net_feed_scale=1.};
    emcmot_config_t config = {.numDIO=64, .numAIO=64, .maxFeedScale=1.,
        .arcBlendEnable=1, .arcBlendOptDepth=10, .arcBlendRampFreq=100.,
        .arcBlendTangentKinkRatio=.1};
    TP_STRUCT tp = {0};
    EmcPose goal = {0};
    struct state_tag_t tag = {0};
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(!tpCreate(&tp, 2, 0));
    assert(!tpSetCycleTime(&tp, .001));
    assert(!tpSetVmax(&tp, .5, 1.));
    assert(!tpSetVlimit(&tp, .5));
    assert(!tpSetAmax(&tp, 20.));
    assert(!tpSetTermCond(&tp, TC_TERM_COND_PARABOLIC, .002));
    assert(!tpSetId(&tp, 11));
    assert(!tpSetDout(&tp, 63, 1, 0));
    assert(!tpSetAout(&tp, 40, .5, 0.));
    assert(tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, tag) == TP_ERR_ZERO_LENGTH);
    assert(tp.nextId == 11 && tpQueueDepth(&tp) == 0);
    assert(tp.syncdio.anychanged && tp.syncdio.dio_mask == (1ULL << 63) &&
           tp.syncdio.aio_mask == (1ULL << 40));
    goal.tran.x = .02;
    assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, tag));
    const TC_STRUCT *first = &tp.queue.queue[0];
    assert(first->id == 11 && first->syncdio.dio_mask == (1ULL << 63) &&
           first->syncdio.aio_mask == (1ULL << 40) && first->syncdio.aios[40] == .5);
    assert(!tp.syncdio.anychanged);
    // With one free slot, a full corner must leave room for the move.
    goal.tran.y = .02;
    assert(!tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, tag));
    assert(tpQueueDepth(&tp) == 2);
    assert(first->motion_type == TC_LINEAR && fabs(first->target - .02) < 1e-12);
    assert(tp.queue.queue[1].motion_type == TC_LINEAR && tp.queue.queue[1].id == 12);
    assert(!tpSetDout(&tp, 32, 1, 0));
    goal.tran.x = .04;
    assert(tpAddLine(&tp, goal, 2, .5, 1., 20., 0, 0, -1, tag) == TP_ERR_FAIL);
    assert(tp.nextId == 13 && tpQueueDepth(&tp) == 2 && tp.syncdio.dio_mask == (1ULL << 32));
    assert(fabs(tp.goalPos.tran.x - .02) < 1e-12 && fabs(tp.goalPos.tran.y - .02) < 1e-12);
    printf("enqueue reject %d %d %a %a\n", tp.nextId, tpQueueDepth(&tp), tp.goalPos.tran.x, tp.goalPos.tran.y);
}

static void planner_controls(void) {
    emcmot_status_t status = {0};
    emcmot_config_t config = {.numDIO=64, .numAIO=64};
    TP_STRUCT tp = {0};
    EmcPose start = {.tran={.2, .1, .15}};
    tpMotData(&status, &config);
    tpMotFunctions(NULL, NULL, NULL, NULL, staircase_vel, staircase_acc);
    assert(tpCreate(&tp, 16, 0) == TP_ERR_OK);
    assert(tp.done && tp.termCond == TC_TERM_COND_PARABOLIC);
    assert(tp.spindle.waiting_for_index == MOTION_INVALID_ID);
    assert(tp.spindle.waiting_for_atspeed == MOTION_INVALID_ID);
    assert(tpSetCycleTime(&tp, .001) == TP_ERR_OK);
    assert(tpSetPos(&tp, &start) == TP_ERR_OK);
    assert(tpSetId(&tp, 43) == TP_ERR_OK);
    assert(tpSetTermCond(&tp, TC_TERM_COND_EXACT, .02) == TP_ERR_OK);
    assert(tpSetTermCond(&tp, 4, .03) == TP_ERR_FAIL);
    assert(tp.termCond == TC_TERM_COND_EXACT && tp.tolerance == .02);
    assert(tpSetSpindleSync(&tp, 1, .04, 1) == TP_ERR_OK);
    assert(tp.synchronized == TC_SYNC_VELOCITY && tp.spindle.spindle_num == 1);
    assert(tpSetSpindleSync(&tp, 0, .05, 0) == TP_ERR_OK);
    assert(tp.synchronized == TC_SYNC_POSITION && tp.uu_per_rev == .05);
    status.current_vel = .2;
    assert(tpSetRunDir(&tp, TC_DIR_REVERSE) == TP_ERR_FAIL);
    status.current_vel = 0.;
    tp.spindle.waiting_for_index = 43;
    assert(tpSetRunDir(&tp, TC_DIR_REVERSE) == TP_ERR_FAIL);
    tp.spindle.waiting_for_index = MOTION_INVALID_ID;
    assert(tpSetRunDir(&tp, TC_DIR_REVERSE) == TP_ERR_OK);
    assert(tpPause(&tp) == TP_ERR_OK && tp.pausing);
    assert(tpResume(&tp) == TP_ERR_OK && !tp.pausing);
    assert(tpSetDout(&tp, 63, 1, 0) == TP_ERR_OK && tp.syncdio.anychanged);
    assert(tpAbort(&tp) == TP_ERR_OK && tp.aborting && tp.pausing && !tp.syncdio.anychanged);
    status.current_vel = .2;
    status.requested_vel = .3;
    status.distance_to_go = .4;
    assert(tpClear(&tp) == TP_ERR_OK);
    assert(tpIsDone(&tp) && !tpQueueDepth(&tp) && !tpActiveDepth(&tp));
    assert(!tp.aborting && !tp.pausing && !tp.nextId && !tpGetExecId(&tp));
    assert(tp.reverse_run == TC_DIR_FORWARD && tp.synchronized == TC_SYNC_NONE && !tp.uu_per_rev);
    assert(tp.cycleTime == .001 && tp.termCond == TC_TERM_COND_EXACT && tp.tolerance == .02);
    assert(tp.goalPos.tran.x == start.tran.x && tp.goalPos.tran.y == start.tran.y);
    assert(!status.current_vel && !status.requested_vel && !status.distance_to_go);
    assert(status.motionFlag & EMCMOT_MOTION_INPOS_BIT);
    printf("controls %d %d %a %a %a\n", tpIsDone(&tp), tpQueueDepth(&tp),
           tp.cycleTime, tp.tolerance, tp.goalPos.tran.x);
}

int main(void) {
    planner_controls();
    check_path(1);
    check_path(0);
    staircase();
    mixed(1);
    mixed(-1);
    fallback(0);
    fallback(1);
    for (int mode=0; mode<4; ++mode) circle_path(mode);
    oblique_circle();
    single_segment(0);
    single_segment(1);
    parabolic_path();
    tangent_handoff(0);
    tangent_handoff(1);
    lookahead_path();
    lookahead_wrapped(0);
    lookahead_wrapped(1);
    reverse_cycle_path();
    spindle_velocity_path();
    synchronized_rotary_lock();
    spindle_position_path(1);
    spindle_position_path(-1);
    rigid_tap_path(1, 1.5);
    rigid_tap_path(-1, .75);
    nine_axis_path();
    wide_synchronized_io();
    rejected_enqueue_io();
    return 0;
}
