/* SPDX-License-Identifier: GPL-2.0-only */
/* HAL registry and existing kins_util mapping. No rotation or translation math. */
#include "motion.h"
#include "hal.h"
#include "rtapi.h"
#include "trt_kins.h"

_Static_assert(sizeof(EmcPose) == 9 * sizeof(double), "EmcPose layout");
_Static_assert(offsetof(EmcPose, tran) == 0 && offsetof(EmcPose, a) == 3 * sizeof(double), "XYZ pose order");
_Static_assert(offsetof(EmcPose, c) == 5 * sizeof(double) && offsetof(EmcPose, w) == 8 * sizeof(double), "TRT pose order");
_Static_assert(EMCMOT_MAX_JOINTS == 16, "TRT map capacity");
_Static_assert(sizeof(KINEMATICS_FORWARD_FLAGS) == sizeof(unsigned long), "flags ABI");

static trt_module module;
static struct {
    double rot[3], offset[3], tool;
    hal_float_t *x_rot, *y_rot, *z_rot;
    hal_float_t *x_off, *y_off, *z_off;
    hal_float_t *tool_off;
} *pins;

/* Only setup and exclusive initialization read these addresses through Rust. */
void linuxcnc_rs_trt_abi(void)
{
    if (!pins) {
        pins = hal_malloc(sizeof(*pins));
        if (!pins) return;
        /* The zeroed data gives a defined value for the may-be-initialized boots. */
        pins->rot[0] = pins->rot[1] = pins->rot[2] = 0.0;
        pins->offset[0] = pins->offset[1] = pins->offset[2] = 0.0;
        pins->tool = 0.0;
    }
    module.initialized = 0;
    module.rot = pins->rot;
    module.offset = pins->offset;
    module.tool = &pins->tool;
}

int trtKinematicsSetup(const int comp_id, const char *coordinates, kparms *kp)
{
    if (!kp->kinsname || !kp->halprefix || !kp->required_coordinates || !coordinates) return -1;
    int32_t mapped[EMCMOT_MAX_JOINTS] = {-1};
    const int rqd = strlen(kp->required_coordinates);
    if (rqd <= 0 || rqd > kp->max_joints
        || linuxcnc_rs_trt_map(coordinates, kp->max_joints, kp->allow_duplicates, mapped))
        return -1;
    unsigned required = 0;
    for (int j = 0; j < kp->max_joints; ++j) {
        if (mapped[j] < -1 || mapped[j] >= 9) return -1;
        if (mapped[j] >= 0) required |= 1u << mapped[j];
    }
    unsigned missing = 0;
    for (int i = 0; i < rqd; ++i) {
        unsigned char c = (unsigned char)kp->required_coordinates[i];
        if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
        if (c < 'a' || c > 'i') return -1;
        unsigned bit = 1u << (c - 'a');
        if (!(required & bit)) missing |= bit;
    }
    if (missing) {
        rtapi_print_msg(RTAPI_MSG_ERR, "ERROR %s: required %s, specified %s\n",
                        kp->kinsname, kp->required_coordinates, coordinates);
        return -1;
    }
    if (!kp->max_joints || kp->max_joints > EMCMOT_MAX_JOINTS) return -1;
    if (linuxcnc_rs_trt_layout(sizeof(module),
                              offsetof(trt_module, mapping), offsetof(trt_module, max_joints),
                              offsetof(trt_module, rot), sizeof(EmcPose), sizeof(double),
                              sizeof(EmcPose), sizeof(KINEMATICS_FORWARD_FLAGS))) return -1;
    linuxcnc_rs_trt_abi();
    if (!pins) return -1;
    module.initialized = 0;
    for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j)
        module.mapping[j] = j < kp->max_joints ? mapped[j] : -1;
    module.max_joints = kp->max_joints;

    int res = hal_pin_float_newf(HAL_IN, &pins->x_rot, comp_id, "%s.x-rot-point", kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &pins->y_rot, comp_id, "%s.y-rot-point", kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &pins->z_rot, comp_id, "%s.z-rot-point", kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &pins->x_off, comp_id, "%s.x-offset", kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &pins->y_off, comp_id, "%s.y-offset", kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &pins->z_off, comp_id, "%s.z-offset", kp->halprefix);
    res += hal_pin_float_newf(HAL_IN, &pins->tool_off, comp_id, "%s.tool-offset", kp->halprefix);
    if (res || !pins->x_rot || !pins->y_rot || !pins->z_rot
        || !pins->x_off || !pins->y_off || !pins->z_off || !pins->tool_off) {
        rtapi_print_msg(RTAPI_MSG_ERR, "trtKinematicsSetup() FAIL\n");
        return -1;
    }
    /* First activation initializes the HAL pins and this cache is read by the
       realtime owner from then on. Re-activating is a no-op until the owner
       clears the mapping. Do not overwrite another activation's pin values. */
    if (!module.initialized) {
        pins->rot[0] = *pins->x_rot; pins->rot[1] = *pins->y_rot; pins->rot[2] = *pins->z_rot;
        pins->offset[0] = *pins->x_off; pins->offset[1] = *pins->y_off; pins->offset[2] = *pins->z_off;
        pins->tool = *pins->tool_off;
    }
    module.initialized = 1;
    rtapi_print("%s coordinates=%s assigns:\n", kp->kinsname, coordinates);
    for (int j = 0; j < kp->max_joints && mapped[j] >= 0; ++j)
        rtapi_print("   Joint %d ==> Axis %c\n", j, "XYZABCUVW"[mapped[j]]);
    return 0;
}
