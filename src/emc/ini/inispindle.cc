/********************************************************************
* Description: inispindle.cc
*   INI file initialization routines for spindle NML
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author: Andy Pugh
* License: GPL Version 2+
* System: Linux
*
* Copyright (c) 2021 All rights reserved.
*
* Last change: created 30/12/21
********************************************************************/

#include <unistd.h>
#include <stdio.h>		// NULL
#include <stdlib.h>		// atol(), _itoa()
#include <string.h>		// strcmp()
#include <ctype.h>		// isdigit()
#include <sys/types.h>
#include <sys/stat.h>

#include "emc.hh"
#include "rcs_print.hh"
#include "emcIniFile.hh"
#include "inispindle.hh"		// these decls
#include "emcglb.h"		// EMC_DEBUG
#include "emccfg.h"		// default values for globals

#include "inihal.hh"
#include "ini_config.hh"

extern value_inihal_data old_inihal_data;

/*
  loadSpindls(int spindle)

  Loads INI file params for the specified spindle
  spindle max and min velocities
  */

static int loadSpindle(int spindle, EmcIniFile *spindleIniFile)
{
    int count = 1;
    char section[24];
    spindleIniFile->EnableExceptions(EmcIniFile::ERR_CONVERSION);
    try {
        spindleIniFile->Find(&count, "SPINDLES", "TRAJ");
    } catch (EmcIniFile::Exception &e) {
        e.Print();
        return -1;
    }
    if (spindle < 0 || spindle >= count || spindle >= EMCMOT_MAX_SPINDLES) return -1;
    snprintf(section, sizeof section, "SPINDLE_%d", spindle);
    SpindleConfig cfg;
    if (rust_ini_spindle(spindleIniFile, section, read_ini_field, &cfg)) return -1;
    return emcSpindleSetParams(spindle, cfg.fastest_pos, cfg.slowest_pos, cfg.slowest_neg,
        cfg.fastest_neg, cfg.search_vel, 0, cfg.home_sequence, cfg.increment) ? -1 : 0;
}

/*
  iniAxis(int axis, const char *filename)

  Loads INI file parameters for specified axis, [0 .. AXES - 1]

 */
int iniSpindle(int spindle, const char *filename)
{
    EmcIniFile spindleIniFile(EmcIniFile::ERR_TAG_NOT_FOUND |
                           EmcIniFile::ERR_SECTION_NOT_FOUND |
                           EmcIniFile::ERR_CONVERSION);

    if (spindleIniFile.Open(filename) == false) {
	return -1;
    }

    // load its values
    if (0 != loadSpindle(spindle, &spindleIniFile)) {
        return -1;
    }
    return 0;
}
