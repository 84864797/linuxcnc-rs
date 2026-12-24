// SPDX-License-Identifier: GPL-2.0-only
// Offline USPACE comparison for trivkins and the shared joint mapping.
// Each process tests one coordinates/kinstype combination. The baseline and
// the Rust version are loaded RTLD_LOCAL so their statics stay separate.
//
// A zero-tolerance comparison is expected: the transform is pure data
// movement, so the outputs must be bit-identical for finite inputs.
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
    __typeof__(&kinematicsType) type;
} Plugin;

static Plugin load(const char *path, char *coordinates, char *kinstype)
{
    void *lib = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (!lib) { fprintf(stderr, "%s\n", dlerror()); exit(1); }
    void **coords_addr = dlsym(lib, "rtapi_info_address_coordinates");
    void **kinstype_addr = dlsym(lib, "rtapi_info_address_kinstype");
    int (*start)(void) = dlsym(lib, "rtapi_app_main");
    Plugin p = {dlsym(lib, "kinematicsForward"), dlsym(lib, "kinematicsInverse"),
                dlsym(lib, "kinematicsType")};
    assert(coords_addr && kinstype_addr && start && p.forward && p.inverse && p.type);
    assert(*coords_addr && *kinstype_addr);
    // "-" keeps the plugin default for that module parameter.
    if (coordinates[0] != '-' || coordinates[1]) {
        *(char **)*coords_addr = coordinates;
    }
    if (kinstype[0] != '-' || kinstype[1]) {
        *(char **)*kinstype_addr = kinstype;
    }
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

/// Independent expectation: each letter claims the next joint index; the
/// first joint for a letter is the principal joint for forward kinematics.
/// Returns -1 for each joint that has no letter.
static int expected_axes(const char *coordinates, int axes[EMCMOT_MAX_JOINTS])
{
    int jno = 0;
    for (const char *p = coordinates; *p; ++p) {
        int axis;
        switch (*p) {
        case 'x': case 'X': axis = 0; break;
        case 'y': case 'Y': axis = 1; break;
        case 'z': case 'Z': axis = 2; break;
        case 'a': case 'A': axis = 3; break;
        case 'b': case 'B': axis = 4; break;
        case 'c': case 'C': axis = 5; break;
        case 'u': case 'U': axis = 6; break;
        case 'v': case 'V': axis = 7; break;
        case 'w': case 'W': axis = 8; break;
        case ' ': case '\t': continue;
        default: fprintf(stderr, "bad coordinates %s\n", coordinates); exit(1);
        }
        if (jno >= EMCMOT_MAX_JOINTS) {
            fprintf(stderr, "too many coordinates %s\n", coordinates);
            exit(1);
        }
        axes[jno++] = axis;
    }
    while (jno < EMCMOT_MAX_JOINTS) axes[jno++] = -1;
    return 0;
}

static int same_bits(double a, double b)
{
    return memcmp(&a, &b, sizeof a) == 0;
}

static void fail(const char *label, int i, const char *what)
{
    fprintf(stderr, "%s sample %d %s mismatch\n", label, i, what);
    exit(1);
}

int main(int argc, char **argv)
{
    assert(argc == 5);
    char *label = argv[3];
    char *coordinates = argv[3];
    char *kinstype = argv[4];
    char default_coordinates[] = "XYZABCUVW";
    if (coordinates[0] == '-' && !coordinates[1]) coordinates = default_coordinates;

    Plugin modules[] = {load(argv[1], argv[3], kinstype),
                        load(argv[2], argv[3], kinstype)};
    assert(modules[0].forward != modules[1].forward);
    assert(modules[0].inverse != modules[1].inverse);
    assert(modules[0].type() == modules[1].type());

    // trivkins: first kinstype letter selects the reported type; any other
    // value (including the default "1") is KINEMATICS_IDENTITY.
    {
        KINEMATICS_TYPE expected = KINEMATICS_IDENTITY;
        char arg = (kinstype[0] == '-' && !kinstype[1]) ? '1' : kinstype[0];
        switch (arg) {
        case 'b': case 'B': expected = KINEMATICS_BOTH; break;
        case 'f': case 'F': expected = KINEMATICS_FORWARD_ONLY; break;
        case 'i': case 'I': expected = KINEMATICS_INVERSE_ONLY; break;
        default: expected = KINEMATICS_IDENTITY; break;
        }
        assert(modules[0].type() == expected);
    }

    int axes[EMCMOT_MAX_JOINTS];
    expected_axes(coordinates, axes);
    // Upper bound on pose/joint writes: strlen(coordinates), as used by
    // identityKinematicsSetup() for identity_max_joints.
    int limit = (int)strlen(coordinates);
    assert(limit <= EMCMOT_MAX_JOINTS);

    // 10000 forward pairs and 10000 inverse pairs with fresh random inputs.
    for (int i = 0; i < 10000; ++i) {
        double joints[EMCMOT_MAX_JOINTS];
        EmcPose out[2];
        unsigned long flags[2][4];
        _Static_assert(sizeof(EmcPose) == 9 * sizeof(double), "pose layout");
        for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) joints[j] = sample();
        for (int n = 0; n < 2; ++n) {
            // Every field starts at a distinct sentinel so an unwanted write
            // is detected; mapped fields must equal the principal joint.
            double *pose = (double *)&out[n];
            for (int f = 0; f < 9; ++f) pose[f] = 1000.0 + f * 7.0;
            unsigned long f = 0xbeef, v = 0xdead;
            assert(modules[n].forward(joints, &out[n], &f, &v) == 0);
            flags[n][0] = f; flags[n][1] = v;
            int principal[9];
            for (int a = 0; a < 9; ++a) principal[a] = -1;
            for (int j = 0; j < limit; ++j)
                if (axes[j] >= 0 && principal[axes[j]] < 0) principal[axes[j]] = j;
            for (int a = 0; a < 9; ++a) {
                double expected = (principal[a] >= 0 && principal[a] < limit)
                                      ? joints[principal[a]]
                                      : 1000.0 + a * 7.0;
                if (!same_bits(pose[a], expected)) fail(label, i, "forward pose");
            }
        }
        for (int f = 0; f < 9; ++f)
            if (!same_bits(((double *)&out[0])[f], ((double *)&out[1])[f]))
                fail(label, i, "forward vs baseline");
        for (int f = 0; f < 2; ++f)
            if (flags[0][f] != flags[1][f]) fail(label, i, "forward flags");
    }
    for (int i = 0; i < 10000; ++i) {
        double pose[9];
        double out[2][EMCMOT_MAX_JOINTS];
        unsigned long flags[2][4];
        for (int f = 0; f < 9; ++f) pose[f] = sample();
        for (int n = 0; n < 2; ++n) {
            for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) out[n][j] = -9999.0 - j;
            unsigned long v = 0xbeef, f = 0xdead;
            assert(modules[n].inverse((const EmcPose *)pose, out[n], &v, &f) == 0);
            flags[n][0] = f; flags[n][1] = v;
            for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) {
                double expected = (j < limit && axes[j] >= 0)
                                      ? pose[axes[j]]
                                      : -9999.0 - j;
                if (!same_bits(out[n][j], expected)) fail(label, i, "inverse joints");
            }
        }
        for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j)
            if (!same_bits(out[0][j], out[1][j]))
                fail(label, i, "inverse vs baseline");
        for (int f = 0; f < 2; ++f)
            if (flags[0][f] != flags[1][f]) fail(label, i, "inverse flags");
    }
    printf("%s/%s 10000 forward + 10000 inverse max_abs=0 max_rel=0\n",
           label, kinstype);
    return 0;
}
