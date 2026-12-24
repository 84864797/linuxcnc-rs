// SPDX-License-Identifier: GPL-2.0-only
// Offline USPACE plugin comparison for CoreXY and Rotatekins.
// Neither plugin has HAL pins: the stub only supplies lifecycle symbols.
#include "motion.h"
#include "hal.h"
#include <assert.h>
#include <dlfcn.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int started;
void rtapi_print(const char *fmt, ...) {}
void rtapi_print_msg(msg_level_t level, const char *fmt, ...) {}
int hal_init(const char *name) { return ++started; }
int hal_ready(int id) { return 0; }
int hal_exit(int id) { return 0; }
void *hal_malloc(long n) { return calloc(1, n); }

typedef struct {
    __typeof__(&kinematicsForward) forward;
    __typeof__(&kinematicsInverse) inverse;
    __typeof__(&kinematicsHome) home;
    __typeof__(&kinematicsType) type;
} Plugin;

static Plugin load(const char *path)
{
    void *lib = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (!lib) { fprintf(stderr, "%s\n", dlerror()); exit(1); }
    Plugin p = {dlsym(lib, "kinematicsForward"), dlsym(lib, "kinematicsInverse"),
                dlsym(lib, "kinematicsHome"), dlsym(lib, "kinematicsType")};
    int (*start)(void) = dlsym(lib, "rtapi_app_main");
    // kinematicsHome is not in the plugin export table in LinuxCNC 2.9.
    assert(start && p.forward && p.inverse && p.type && !p.home);
    started = 0;
    assert(start() == 0 && started == 1);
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

static void compare(int i, int slot, double a, double b)
{
    double error = fabs(a - b);
    double scale = fabs(a);
    if (!isfinite(error) || error > 1e-9 + scale * 1e-12) {
        fprintf(stderr, "%s case %d slot %d: %.17g vs %.17g\n",
                label, i, slot, a, b);
        exit(1);
    }
    max_abs = fmax(max_abs, error);
    if (scale) max_rel = fmax(max_rel, error/scale);
}

int main(int argc, char **argv)
{
    assert(argc == 3);
    label = argv[2];
    Plugin modules[] = {load(argv[1]), load(argv[2])};
    assert(modules[0].forward != modules[1].forward);
    assert(modules[0].inverse != modules[1].inverse);
    assert(modules[0].type() == modules[1].type());
    for (int i = 0; i < 10000; ++i) {
        double joints[EMCMOT_MAX_JOINTS];
        double out[2][9 + EMCMOT_MAX_JOINTS];
        EmcPose pose;
        unsigned long flags[2][4];
        _Static_assert(sizeof pose == 9 * sizeof(double), "pose layout");
        for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) joints[j] = sample();
        memcpy(&pose, joints, sizeof pose);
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
            compare(i, j, out[0][j], out[1][j]);
        for (int j = 0; j < 4; ++j)
            assert(flags[0][j] == flags[1][j]);
    }
    // kinematicsHome is not exported by 2.9 plugins. Its body delegates to
    // kinematicsForward after clearing the flags, so the forward comparison
    // above covers the shared calculation and C keeps the flag clearing.
    printf("%s 10000 pairs max_abs=%g max_rel=%g\n", label, max_abs, max_rel);
}
