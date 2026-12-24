// SPDX-License-Identifier: GPL-2.0-only
// Offline USPACE plugin comparison for 5axiskins (switchkins bridge mill).
// Each process tests one coordinates/sparm combination. The plugins are
// loaded RTLD_LOCAL so their statics stay separate.
#include "motion.h"
#include "hal.h"
#include <assert.h>
#include <ctype.h>
#include <dlfcn.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static hal_float_t *pivot_pin;
static int pivot_pins, fail_pin;
void rtapi_print(const char *fmt, ...) {}
void rtapi_print_msg(msg_level_t level, const char *fmt, ...) {}
int hal_init(const char *name) { return 1; }
int hal_ready(int id) { return 0; }
int hal_exit(int id) { return 0; }
void *hal_malloc(long n) { return calloc(1, n); }
int hal_pin_bit_new(const char *name, hal_pin_dir_t dir, hal_bit_t **p, int id)
{
    *p = calloc(1, sizeof **p);
    return 0;
}
int hal_pin_s32_new(const char *name, hal_pin_dir_t dir, hal_s32_t **p, int id)
{
    *p = calloc(1, sizeof **p);
    return 0;
}
int hal_pin_float_newf(hal_pin_dir_t dir, hal_float_t **p, int id, const char *fmt, ...)
{
    // switchkins gui pins are only created when gui_kinstype >= 0.
    assert(dir == HAL_IN && !strcmp(fmt, "%s.pivot-length"));
    if (fail_pin) return -1;
    *p = calloc(1, sizeof **p);
    pivot_pin = *p;
    pivot_pins++;
    return 0;
}

typedef struct {
    __typeof__(&kinematicsForward) forward;
    __typeof__(&kinematicsInverse) inverse;
    __typeof__(&kinematicsSwitch) switch_type;
    __typeof__(&kinematicsType) type;
    hal_float_t *pivot;
} Plugin;

static Plugin load(const char *path, char *coords, char *sparm)
{
    void *lib = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (!lib) { fprintf(stderr, "%s\n", dlerror()); exit(1); }
    void **coords_addr = dlsym(lib, "rtapi_info_address_coordinates");
    void **sparm_addr = dlsym(lib, "rtapi_info_address_sparm");
    int (*start)(void) = dlsym(lib, "rtapi_app_main");
    Plugin p = {dlsym(lib, "kinematicsForward"), dlsym(lib, "kinematicsInverse"),
                dlsym(lib, "kinematicsSwitch"), dlsym(lib, "kinematicsType"), 0};
    assert(coords_addr && sparm_addr && start && p.forward && p.inverse &&
           p.switch_type && p.type);
    assert(*coords_addr && *sparm_addr);
    *(char **)*coords_addr = coords;
    *(char **)*sparm_addr = sparm;
    pivot_pins = 0;
    pivot_pin = 0;
    int status = start();
    if (fail_pin) {
        assert(pivot_pins == 0);
        if (status == 0) {
            double joints[EMCMOT_MAX_JOINTS] = {0};
            EmcPose pose = {0};
            unsigned long f = 0, v = 0;
            assert(p.switch_type(0) == 0);
            assert(p.forward(joints, &pose, &f, &v) < 0);
            assert(p.inverse(&pose, joints, &v, &f) < 0);
        }
        return p;
    }
    assert(status == 0 && pivot_pins == 1 && *pivot_pin == 250.0);
    p.pivot = pivot_pin;
    return p;
}

static unsigned long long seed = 12345;
static double sample(void)
{
    seed = seed * 6364136223846793005ULL + 1;
    return (seed / 0x1p64 - 0.5) * 2000;
}

static double max_abs, max_rel;
static const char *label;

static void compare(int i, const char *what, double a, double b)
{
    double error = fabs(a - b);
    double scale = fabs(a);
    if (!isfinite(error) || error > 1e-9 + scale * 1e-12) {
        fprintf(stderr, "%s case %d %s: %.17g vs %.17g\n", label, i, what, a, b);
        exit(1);
    }
    max_abs = fmax(max_abs, error);
    if (scale) max_rel = fmax(max_rel, error/scale);
}

int main(int argc, char **argv)
{
    if (argc == 3 && !strcmp(argv[2], "--fail-pin")) {
        fail_pin = 1;
        load(argv[1], "xyzbcw", "");
        puts("pivot pin failure handled");
        return 0;
    }
    assert(argc == 5);
    label = argv[3];
    char *coords = argv[3];
    char *sparm = argv[4];
    int bridge_type = strstr(sparm, "identityfirst") ? 1 : 0;
    Plugin modules[] = {load(argv[1], coords, sparm), load(argv[2], coords, sparm)};
    assert(modules[0].forward != modules[1].forward);
    assert(modules[0].inverse != modules[1].inverse);
    assert(modules[0].type() == modules[1].type());

    // Scenario E also checks the switchkins mode switching and its return
    // values for all valid types plus an invalid one.
    for (int t = 0; t < 3; ++t) {
        assert(modules[0].switch_type(t) == 0);
        assert(modules[1].switch_type(t) == 0);
    }
    assert(modules[0].switch_type(3) == -1);
    assert(modules[1].switch_type(3) == -1);
    // After the invalid switch, forward must report the same failure.
    {
        double joints[EMCMOT_MAX_JOINTS];
        EmcPose pose[2];
        unsigned long f = 0, v = 0;
        for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) joints[j] = sample();
        for (int n = 0; n < 2; ++n) {
            memset(&pose[n], 0, sizeof pose[n]);
            assert(modules[n].forward(joints, &pose[n], &f, &v) < 0);
        }
    }
    double max_roundtrip = 0;
    for (int t = 0; t < 3; ++t) {
        assert(modules[0].switch_type(t) == 0);
        assert(modules[1].switch_type(t) == 0);
        // Confirm the sparm actually selects the startup kinematics type:
        // with identityfirst type 0 is identity, otherwise it is the bridge.
        {
            double joints[EMCMOT_MAX_JOINTS];
            EmcPose pose;
            unsigned long f = 0, v = 0;
            int jx = -1, jy = -1;
            for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) joints[j] = 100. + j;
            for (int j = 0; coords[j] && j < EMCMOT_MAX_JOINTS; ++j) {
                if (coords[j] == 'x' || coords[j] == 'X') { if (jx < 0) jx = j; }
                if (coords[j] == 'y' || coords[j] == 'Y') { if (jy < 0) jy = j; }
            }
            assert(jx >= 0 && jy >= 0);
            memset(&pose, 0, sizeof pose);
            assert(modules[0].forward(joints, &pose, &f, &v) == 0);
            if (t == bridge_type) {
                assert(pose.tran.x != joints[jx] || pose.tran.y != joints[jy]);
            } else {
                assert(pose.tran.x == joints[jx] && pose.tran.y == joints[jy]);
            }
        }
        for (int i = 0; i < 10000; ++i) {
            double joints[EMCMOT_MAX_JOINTS];
            double out[2][9 + EMCMOT_MAX_JOINTS];
            EmcPose pose;
            unsigned long flags[2][4];
            double pivot = sample();
            _Static_assert(sizeof pose == 9 * sizeof(double), "pose layout");
            for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) joints[j] = sample();
            memcpy(&pose, joints, sizeof pose);
            *modules[0].pivot = pivot;
            *modules[1].pivot = pivot;
            for (int n = 0; n < 2; ++n) {
                EmcPose result = {0};
                unsigned long f = 0xbeef, v = 0xdead;
                for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) out[n][9+j] = -9999;
                assert(modules[n].forward(joints, &result, &f, &v) == 0);
                flags[n][0] = f; flags[n][1] = v;
                memcpy(out[n], &result, sizeof result);
                assert(modules[n].inverse(&pose, out[n]+9, &v, &f) == 0);
                flags[n][2] = f; flags[n][3] = v;
            }
            for (int j = 0; j < 9 + EMCMOT_MAX_JOINTS; ++j)
                compare(i, "axis", out[0][j], out[1][j]);
            for (int j = 0; j < 4; ++j)
                assert(flags[0][j] == flags[1][j]);
        }
        // Round-trip the forward result back through inverse for the
        // bridge transform only; identity and userk are plain pass-through.
        if (t != bridge_type) continue;
        for (int i = 0; i < 10000; ++i) {
            double joints[EMCMOT_MAX_JOINTS];
            EmcPose pose[2];
            double back[2][EMCMOT_MAX_JOINTS];
            unsigned long f = 0, v = 0;
            for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) joints[j] = sample();
            *modules[0].pivot = sample();
            *modules[1].pivot = *modules[0].pivot;
            for (int n = 0; n < 2; ++n) {
                memset(&pose[n], 0, sizeof pose[n]);
                memset(back[n], 0, sizeof back[n]);
                assert(modules[n].forward(joints, &pose[n], &f, &v) == 0);
                assert(modules[n].inverse(&pose[n], back[n], &v, &f) == 0);
                // Duplicate letters must return the first joint's value.
                for (int j = 0; coords[j]; ++j) {
                    int first = 0;
                    while (toupper((unsigned char)coords[first]) !=
                           toupper((unsigned char)coords[j])) ++first;
                    double error = fabs(joints[first] - back[n][j]);
                    assert(error <= 1e-9 + 1e-12 * fabs(joints[first]));
                    max_roundtrip = fmax(max_roundtrip, error);
                }
            }
            for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j)
                compare(i, "roundtrip", back[0][j], back[1][j]);
        }
    }
    printf("%s/%s 10000 samples/type x 3 types max_abs=%g max_rel=%g roundtrip_abs=%g\n",
           label, sparm[0] ? sparm : "-", max_abs, max_rel, max_roundtrip);
}
