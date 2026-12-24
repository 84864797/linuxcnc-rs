// SPDX-License-Identifier: GPL-2.0-only
// Differential driver for the task mode/state determination (P2-04 B).
#include <cstdio>
#include "emc.hh"
#include "emc_nml.hh"
#include "task_rust.h"

#if !defined(BASELINE)
#include "diag_task_bridge_stubs.inc"
#endif

EMC_STAT *emcStatus = 0;

#if defined(BASELINE)
#include IO_BASELINE_TASK_CTL
#endif

int main()
{
#if defined(BASELINE)
    emcStatus = new EMC_STAT;
#endif
    for (int traj = 0; traj <= 4; traj++) {
        for (int mdi = 1; mdi <= 3; mdi++) {
#if defined(BASELINE)
            emcStatus->motion.traj.mode = (EMC_TRAJ_MODE_ENUM)traj;
            mdiOrAuto = mdi;
            int m = determineMode();
#else
            int m = rust_task_determine_mode(traj, mdi);
#endif
            printf("MODE traj=%d mdi=%d -> %d\n", traj, mdi, m);
        }
    }
    for (int estop = 0; estop <= 1; estop++) {
        for (int en = 0; en <= 1; en++) {
#if defined(BASELINE)
            emcStatus->io.aux.estop = estop;
            emcStatus->motion.traj.enabled = en ? true : false;
            int s = determineState();
#else
            int s = rust_task_determine_state(estop, en);
#endif
            printf("STATE estop=%d enabled=%d -> %d\n", estop, en, s);
        }
    }
    return 0;
}
