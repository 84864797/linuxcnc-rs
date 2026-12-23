// SPDX-License-Identifier: GPL-2.0-only
// Offline joint feedback and correction trace shared by the C and Rust paths.
#include <float.h>
#include <math.h>
#include <stdio.h>
#include "joint_io.h"

#ifdef STOCK
#define SET_JOINT_FERROR_FLAG(joint, set) do { \
    if (set) (joint)->flag |= EMCMOT_JOINT_FERROR_BIT; \
    else (joint)->flag &= ~EMCMOT_JOINT_FERROR_BIT; \
} while (0)
#include "joint_stock.inc"
#endif

static void configure_table(emcmot_comp_t *comp)
{
    comp->entries = 4;
    comp->array[0] = (emcmot_comp_entry_t){-DBL_MAX, .01f, -.02f, 0.f, 0.f};
    comp->array[1] = (emcmot_comp_entry_t){-2., .01f, -.02f, .003f, -.002f};
    comp->array[2] = (emcmot_comp_entry_t){-.25, .01525f, -.0235f, -.006f, .011f};
    comp->array[3] = (emcmot_comp_entry_t){.75, .00925f, -.0125f, .004f, -.003f};
    comp->array[4] = (emcmot_comp_entry_t){2., .01425f, -.01625f, 0.f, 0.f};
    comp->array[5] = (emcmot_comp_entry_t){.nominal = DBL_MAX};
    comp->entry = comp->array;
}

int main(void)
{
    for (int scenario = 0; scenario < 8; ++scenario) {
        emcmot_joint_t joint = {
            .motor_offset=.25, .min_ferror=.005, .max_ferror=.05, .acc_limit=10.,
            .vel_limit=scenario == 7 ? 0. : 2., .backlash=.08, .flag=EMCMOT_JOINT_ACTIVE_BIT,
        };
        if (scenario % 2) {
            configure_table(&joint.comp);
        } else {
            joint.comp.entry = joint.comp.array;
        }
        for (int tick = 0; tick < 1000; ++tick) {
            double phase = (tick % 400) / 100.;
            joint.pos_cmd = phase < 2. ? 3. - 3. * phase : -3. + 3. * (phase - 2.);
            joint.vel_cmd = tick % 41 < 3 ? 0. : (phase < 2. ? -1.25 : 1.25);
            double error = (tick % 9 - 4) * .013;
            double motor = joint.pos_cmd + (joint.backlash_filt + joint.motor_offset) + error;
            int index_seen = tick % 17 == 0;
            int homed_extra_joint = scenario == 6;
            double period = scenario < 4 ? .001 : .002;
            double scale = (tick / 73) % 3 == 1 ? .45 : 1.;
#ifdef STOCK
            joint_feedback_c(&joint, motor, index_seen, homed_extra_joint);
            joint_compensate_c(&joint, period, scale);
#else
            motion_joint_feedback(&joint, motor, index_seen, homed_extra_joint, &rust_joint_io);
            motion_joint_compensate(&joint, &joint.comp, period, scale, &rust_joint_io);
#endif
            printf("%d %d %x %td %a %a %a %a %a %a %a %a\n",
                    scenario, tick, joint.flag, joint.comp.entry - joint.comp.array,
                    joint.motor_pos_fb, joint.pos_fb, joint.ferror, joint.ferror_limit,
                    joint.ferror_high_mark, joint.backlash_corr, joint.backlash_filt, joint.backlash_vel);
        }
    }
    return 0;
}
