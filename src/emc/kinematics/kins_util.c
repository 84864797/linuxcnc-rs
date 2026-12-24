/* Utility routines for kinematics modules
** License GPL Version 2
**
** utilities for use with switchkins.c
**---------------------------------------------------------------------
** identityKinematicsSetup()
** identityKinematicsForward()
** identityKinematicsInverse()
**
** Routines for identity kinematics using mapping created by
** map_coordinates_to_jnumbers()
**
**---------------------------------------------------------------------
** map_coordinates_to_jnumbers()
**
** Map a string of coordinate letters to joint numbers sequentially.
** If allow_duplicates==1, a coordinate letter may be specified more
** than once to assign it to multiple joint numbers (the kinematics
** module must support such usage).
**
**   Default mapping when the coordinates parameter is omitted is
**   supplied by the plugin (trivkins uses XYZABCUVW, switchkins uses its
**   required_coordinates). A NULL coordinates pointer is rejected: the
**   original C dereferenced it in strlen() before reaching its own NULL
**   fallback.
**
**   Example coordinates-to-joints mappings:
**      coordinates=XYZ      X:0   Y:1   Z:2
**      coordinates=ZYX      Z:0   Y:1   X:2
**      coordinates=XYZZZZ   x:0   Y:1   Z:2,3,4,5
**      coordinates=XXYZ     X:0,1 Y:2   Z:3
**---------------------------------------------------------------------
**
** mapped_joints_to_position()
**
** Update position based mapping created by map_coordinates_to_jnumbers()
** (used for identity-based forward kinematics)
**---------------------------------------------------------------------
**
** position_to_mapped_joints()
**
** Update joints (including joints for duplicate letters)
** based on mapping created by map_coordinates_to_jnumbers()
** (used for identity-based inverse kinematics)
**
**---------------------------------------------------------------------
**
** The letter parsing and joint expansion live in rust/kinematics/src/mapping.rs.
** C keeps the ABI, the module state below and the error messages.
*/

#include "rtapi.h"
#include "motion.h"
#include "rtapi_string.h"
#include <stddef.h>
#include <stdint.h>

/* Capacity of the stored coordinates string, as in the original C. */
#define MAX_COORDINATES_CHARS 32

/* State shared with rust/kinematics/src/mapping.rs (struct AxisMap).
** Keep the field order and sizes in sync; the asserts below and the Rust
** layout test both check the view. One copy exists per loaded plugin. */
struct kins_map {
    int32_t principal[EMCMOT_MAX_AXIS];    /* X Y Z A B C U V W */
    int32_t joint_axis[EMCMOT_MAX_JOINTS]; /* axis letter per joint, -1 unmapped */
    uint32_t configured;                   /* axes with at least one joint */
    int32_t njoints;                       /* joints parsed from coordinates */
    int32_t initialized;                   /* 1 after a successful map */
    int32_t used_len;                      /* length of used, 0 while unset */
    uint8_t used[MAX_COORDINATES_CHARS + 1]; /* canonical coordinates */
};

/* Constants from src/rust/kinematics/src/mapping.rs.
** Values must agree with MAP_ERR_* there. */
#define KINS_MAP_OK              0
#define KINS_MAP_ERR_TOO_LONG   (-1)
#define KINS_MAP_ERR_ALTERED    (-2)
#define KINS_MAP_ERR_BAD_JOINTS (-3)
#define KINS_MAP_ERR_BAD_CHAR   (-4)
#define KINS_MAP_ERR_TOO_MANY   (-5)
#define KINS_MAP_ERR_MISSING    (-6)
#define KINS_MAP_ERR_DUPLICATES (-7)
#define KINS_MAP_ERR_ARGUMENT   (-8)

/* Return codes from the Rust entry points; see mapping.rs. */
extern int rust_kins_map_parse(const unsigned char *coordinates,
                               int coordinates_len,
                               int max_joints,
                               int allow_duplicates,
                               int *axis_for_joint,
                               struct kins_map *map,
                               int *detail);
extern int rust_kins_joints_to_pose(const struct kins_map *map,
                                    int max_joints,
                                    const double *joints,
                                    double *pose);
extern int rust_kins_pose_to_joints(const struct kins_map *map,
                                    int max_joints,
                                    const double *pose,
                                    double *joints);
extern unsigned int rust_kins_axis_mask(const struct kins_map *map,
                                        int max_joints);

/* Bridge the fixed-capacity layout to the Rust view. */
_Static_assert(offsetof(struct kins_map, principal) == 0, "principal offset");
_Static_assert(offsetof(struct kins_map, joint_axis) == 4 * EMCMOT_MAX_AXIS, "joint_axis offset");
_Static_assert(offsetof(struct kins_map, configured) ==
               4 * EMCMOT_MAX_AXIS + 4 * EMCMOT_MAX_JOINTS, "configured offset");
_Static_assert(offsetof(struct kins_map, used) == 4 * EMCMOT_MAX_AXIS +
               4 * EMCMOT_MAX_JOINTS + 16, "used offset");
_Static_assert(sizeof(struct kins_map) ==
               4 * EMCMOT_MAX_AXIS + 4 * EMCMOT_MAX_JOINTS + 16 +
               MAX_COORDINATES_CHARS + 1 + 3, "map size");
_Static_assert(EMCMOT_MAX_AXIS == 9 && EMCMOT_MAX_JOINTS == 16, "fixed capacity");

_Static_assert(_Alignof(struct kins_map) == 4, "map alignment");

/* Empty map: principal and joint_axis are -1 until a parse succeeds. */
static struct kins_map map = {
    .principal = { -1, -1, -1, -1, -1, -1, -1, -1, -1 },
    .joint_axis = { -1, -1, -1, -1, -1, -1, -1, -1,
                    -1, -1, -1, -1, -1, -1, -1, -1 },
};

int map_coordinates_to_jnumbers(const char *coordinates,
                                const int  max_joints,
                                const int  allow_duplicates,
                                int   axis_idx_for_jno[] ) //result
{
    int detail = 0;
    int result;

    if (!coordinates || !axis_idx_for_jno) {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "map_coordinates_to_jnumbers: ERROR:\n  null coordinates or output\n");
        return -1;
    }
    result = rust_kins_map_parse((const unsigned char *)coordinates,
                                 (int)strnlen(coordinates, MAX_COORDINATES_CHARS + 1),
                                 max_joints,
                                 allow_duplicates,
                                 axis_idx_for_jno,
                                 &map,
                                 &detail);
    switch (result) {
    case KINS_MAP_OK:
        return 0;
    case KINS_MAP_ERR_TOO_LONG:
        rtapi_print_msg(RTAPI_MSG_ERR,
             "%s: map_coordinates_to_jnumbers too many chars:%s\n",
             __FILE__, coordinates);
        break;
    case KINS_MAP_ERR_ALTERED:
        rtapi_print_msg(RTAPI_MSG_ERR,
             "%s: map_coordinates_to_jnumbers altered:%s %s\n",
             __FILE__, (const char *)map.used, coordinates);
        break;
    case KINS_MAP_ERR_BAD_JOINTS:
        rtapi_print_msg(RTAPI_MSG_ERR,
             "%s bogus max_joints=%d\n",
             "map_coordinates_to_jnumbers: ERROR:\n  ", max_joints);
        break;
    case KINS_MAP_ERR_BAD_CHAR:
        rtapi_print_msg(RTAPI_MSG_ERR,
             "%s Invalid character '%c' in coordinates '%s'\n",
             "map_coordinates_to_jnumbers: ERROR:\n  ", detail, coordinates);
        break;
    case KINS_MAP_ERR_TOO_MANY:
        rtapi_print_msg(RTAPI_MSG_ERR,
             "%s too many coordinates <%s> for max_joints=%d\n",
             "map_coordinates_to_jnumbers: ERROR:\n  ", coordinates, max_joints);
        break;
    case KINS_MAP_ERR_MISSING:
        rtapi_print_msg(RTAPI_MSG_ERR,
             "%s missing coordinates '%s'\n",
             "map_coordinates_to_jnumbers: ERROR:\n  ", coordinates);
        break;
    case KINS_MAP_ERR_DUPLICATES:
        rtapi_print_msg(RTAPI_MSG_ERR,
             "%s duplicates not allowed in coordinates=%s, letter=%c\n",
             "map_coordinates_to_jnumbers: ERROR:\n  ", coordinates,
             "XYZABCUVW"[detail]);
        break;
    default:
        rtapi_print_msg(RTAPI_MSG_ERR,
             "%s: map_coordinates_to_jnumbers failed\n", __FILE__);
        break;
    }
    return -1;
} //map_coordinates_to_jnumbers()

int mapped_joints_to_position(const int max_joints,
                              const double * joints,
                              EmcPose * pos)
{
    double axes[EMCMOT_MAX_AXIS];
    int mask;

    if (!joints || !pos) {
        rtapi_print_msg(RTAPI_MSG_ERR,
             "mapped_joints_to_position() null argument\n");
        return -1;
    }
    mask = rust_kins_joints_to_pose(&map, max_joints, joints, axes);
    if (mask < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR,
             "mapped_joints_to_position() before map_initialized\n");
        return -1;
    }
    /* Only axes that the mapping covers are written; the rest of the pose
    ** keeps whatever the caller had. */
    if (mask & (1u << 0)) pos->tran.x = axes[0];
    if (mask & (1u << 1)) pos->tran.y = axes[1];
    if (mask & (1u << 2)) pos->tran.z = axes[2];
    if (mask & (1u << 3)) pos->a      = axes[3];
    if (mask & (1u << 4)) pos->b      = axes[4];
    if (mask & (1u << 5)) pos->c      = axes[5];
    if (mask & (1u << 6)) pos->u      = axes[6];
    if (mask & (1u << 7)) pos->v      = axes[7];
    if (mask & (1u << 8)) pos->w      = axes[8];
    return 0;
} // mapped_joints_to_position()

int position_to_mapped_joints(const int max_joints,
                              const EmcPose * pos,
                              double* joints)
{
    double axes[EMCMOT_MAX_AXIS];
    unsigned int mask;

    if (!pos || !joints) {
        rtapi_print_msg(RTAPI_MSG_ERR,
             "position_to_mapped_joints null argument\n");
        return -1;
    }
    mask = rust_kins_axis_mask(&map, max_joints);
    /* Read only the pose fields the mapping uses; others may be unset. */
    if (mask & (1u << 0)) axes[0] = pos->tran.x;
    if (mask & (1u << 1)) axes[1] = pos->tran.y;
    if (mask & (1u << 2)) axes[2] = pos->tran.z;
    if (mask & (1u << 3)) axes[3] = pos->a;
    if (mask & (1u << 4)) axes[4] = pos->b;
    if (mask & (1u << 5)) axes[5] = pos->c;
    if (mask & (1u << 6)) axes[6] = pos->u;
    if (mask & (1u << 7)) axes[7] = pos->v;
    if (mask & (1u << 8)) axes[8] = pos->w;
    if (rust_kins_pose_to_joints(&map, max_joints, axes, joints)) {
        rtapi_print_msg(RTAPI_MSG_ERR,
             "position_to_mapped_joints before map_initialized\n");
        return -1;
    }
    return 0;
} // position_to_mapped_joints()

static int identity_kinematics_initialized = 0;
static int identity_max_joints;

int identityKinematicsSetup(const int   comp_id,
                            const char* coordinates,
                            kparms*     kp)
{
    int axis_idx_for_jno[EMCMOT_MAX_JOINTS];
    int jno;
    int show=0;
    bool islathe;

    if (!coordinates || !kp) return -1;

    if (map_coordinates_to_jnumbers(coordinates,
                                    kp->max_joints,
                                    kp->allow_duplicates,
                                    axis_idx_for_jno)) {
       return -1; //mapping failed
    }

    identity_max_joints = map.njoints;

    /* print message for unconventional ordering;
    **   a) duplicate coordinate letters
    **   b) letters not ordered by "XYZABCUVW" sequence
    **      (use kinstype=both works best for these)
    */
    for (jno=0; jno<identity_max_joints; jno++) {
        if (axis_idx_for_jno[jno] == -1) break; //fini
        if (axis_idx_for_jno[jno] != jno) { show++; } //not default order
    }
    islathe = !strcasecmp(coordinates,"xz"); // no show if simple lathe
    if (show && !islathe) {
        rtapi_print("\nidentityKinematicsSetup: coordinates:%s\n", coordinates);
        char *p="XYZABCUVW";
        for (jno=0; jno<identity_max_joints; jno++) {
            if (axis_idx_for_jno[jno] == -1) break; //fini
            rtapi_print("   Joint %d ==> Axis %c\n",
                       jno,*(p+axis_idx_for_jno[jno]));
        }
        if (kinematicsType() != KINEMATICS_BOTH) {
            rtapi_print("identityKinematicsSetup: Recommend: kinstype=both\n");
        }
        rtapi_print("\n");
    }

    identity_kinematics_initialized = 1;
    return 0;
} // identityKinematicsSetup()

int identityKinematicsForward(const double *joints,
                              EmcPose * pos,
                              const KINEMATICS_FORWARD_FLAGS * fflags,
                              KINEMATICS_INVERSE_FLAGS * iflags)
{
    if (!identity_kinematics_initialized) {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "identityKinematicsForward: not initialized\n");
        return -1;
    }

    // support multiple-joint-per-coordinate-letter assignments:
    return mapped_joints_to_position(identity_max_joints,joints,pos);
} // identityKinematicsForward()

int identityKinematicsInverse(const EmcPose * pos,
                              double *joints,
                              const KINEMATICS_INVERSE_FLAGS * iflags,
                              KINEMATICS_FORWARD_FLAGS * fflags)
{
    if (!identity_kinematics_initialized) {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "identityKinematicsInverse: not initialized\n");
        return -1;
    }

    // support multiple-joint-per-coordinate-letter assignments:
    return position_to_mapped_joints(identity_max_joints,pos,joints);
} // identityKinematicsInverse()
