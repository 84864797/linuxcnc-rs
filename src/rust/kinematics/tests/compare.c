// SPDX-License-Identifier: GPL-2.0-only
// Offline USPACE plugin comparison. Each process tests one mapping.
#include "motion.h"
#include "hal.h"
#include <assert.h>
#include <dlfcn.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static double pins[7];
static int count;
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
    static const char *names[] = {"%s.x-rot-point", "%s.y-rot-point", "%s.z-rot-point",
        "%s.x-offset", "%s.y-offset", "%s.z-offset", "%s.tool-offset"};
    assert(count < 7 && !strcmp(fmt, names[count]) && dir == HAL_IN);
    *p = &pins[count++];
    return 0;
}

typedef struct {
    __typeof__(&kinematicsForward) forward;
    __typeof__(&kinematicsInverse) inverse;
} Plugin;

static Plugin load(const char *path, char *coords)
{
    void *lib = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (!lib) { fprintf(stderr, "%s\n", dlerror()); exit(1); }
    void **addr = dlsym(lib, "rtapi_info_address_coordinates");
    int (*start)(void) = dlsym(lib, "rtapi_app_main");
    int (*select_type)(int) = dlsym(lib, "kinematicsSwitch");
    Plugin p = {dlsym(lib, "kinematicsForward"), dlsym(lib, "kinematicsInverse")};
    assert(addr && start && select_type && p.forward && p.inverse);
    assert(*addr);
    *(char **)*addr = coords;
    count = 0;
    assert(start() == 0 && count == 7);
    assert(select_type(1) == 0 && select_type(0) == 0);
    return p;
}

static unsigned long long seed = 12345;
static double sample(void)
{
    seed = seed * 6364136223846793005ULL + 1;
    return (seed / 0x1p64 - 0.5) * 2000;
}

int main(int argc, char **argv)
{
    assert(argc == 4);
    Plugin modules[] = {load(argv[1], argv[3]), load(argv[2], argv[3])};
    assert(modules[0].forward != modules[1].forward);
    double max_abs = 0, max_rel = 0;
    for (int i = 0; i < 10000; ++i) {
        double joints[EMCMOT_MAX_JOINTS], out[2][9 + EMCMOT_MAX_JOINTS];
        EmcPose pose;
        _Static_assert(sizeof pose == 9 * sizeof(double), "pose layout");
        for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) joints[j] = sample();
        memcpy(&pose, joints, sizeof pose);
        for (int j = 0; j < 7; ++j) pins[j] = sample();
        for (int n = 0; n < 2; ++n) {
            EmcPose result = {0};
            unsigned long f = 0, v = 0;
            for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) out[n][9+j] = -9999;
            assert(modules[n].forward(joints, &result, &f, &v) == 0);
            memcpy(out[n], &result, sizeof result);
            assert(modules[n].inverse(&pose, out[n]+9, &v, &f) == 0);
        }
        for (int j = 0; j < 9 + EMCMOT_MAX_JOINTS; ++j) {
            double error = fabs(out[0][j] - out[1][j]);
            double scale = fabs(out[0][j]);
            if (!isfinite(error) || error > 1e-9 + scale * 1e-12) {
                fprintf(stderr, "%s case %d slot %d: %.17g vs %.17g\n",
                        argv[3], i, j, out[0][j], out[1][j]);
                return 1;
            }
            max_abs = fmax(max_abs, error);
            if (scale) max_rel = fmax(max_rel, error/scale);
        }
    }
    printf("%s %s 10000 pairs max_abs=%g max_rel=%g\n", argv[2], argv[3], max_abs, max_rel);
}
