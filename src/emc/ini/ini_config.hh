// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include "emcIniFile.hh"

// Keep C++ exceptions inside the callback. Missing keys retain Rust defaults.
using IniRead = int (*)(void *, const char *, const char *, int, double *);
inline int read_ini_field(void *context, const char *section, const char *key,
                          int kind, double *out) noexcept
{
    auto &ini = *static_cast<EmcIniFile *>(context);
    try {
        IniFile::ErrorCode rc;
        int integer = 0;
        bool flag = false;
        double number = 0;
        switch (kind) {
        case 0: rc = ini.Find(&number, key, section); break;
        case 1: rc = ini.Find(&integer, key, section); number = integer; break;
        case 2: rc = ini.Find(&flag, key, section); number = flag; break;
        default: return -1;
        }
        if (rc == IniFile::ERR_NONE) { *out = number; return 0; }
        return (rc == IniFile::ERR_SECTION_NOT_FOUND || rc == IniFile::ERR_TAG_NOT_FOUND) ? 0 : -1;
    } catch (EmcIniFile::Exception &e) {
        e.Print();
        return -1;
    } catch (...) {
        return -1;
    }
}

extern "C" {
int rust_ini_axis_mask(const char *);
int rust_ini_home(const char *, double *);
int rust_ini_changed(double, double);
struct AxisConfig {
    double min_limit;
    double max_limit;
    double ratio;
    double requested_ratio;
    double velocity;
    double acceleration;
    int locking_joint;
};
int rust_ini_axis(void *, const char *, IniRead, AxisConfig *);
struct JointConfig {
    double backlash;
    double min_limit;
    double max_limit;
    double ferror;
    double min_ferror;
    double home;
    double offset;
    double search_vel;
    double latch_vel;
    double final_vel;
    int is_shared;
    int use_index;
    int encoder_does_not_reset;
    int ignore_limits;
    int sequence;
    int volatile_home;
    int locking_indexer;
    int absolute_encoder;
    double velocity;
    double acceleration;
    int comp_file_type;
};
int rust_ini_joint(void *, const char *, IniRead, JointConfig *);
struct SpindleConfig {
    double fastest_pos;
    double slowest_pos;
    double slowest_neg;
    double fastest_neg;
    int home_sequence;
    double search_vel;
    double increment;
};
int rust_ini_spindle(void *, const char *, IniRead, SpindleConfig *);
struct TrajConfig {
    int spindles;
    double velocity;
    double max_velocity;
    double acceleration;
    double max_acceleration;
    int enable;
    int fallback;
    int depth;
    int cycles;
    double frequency;
    double kink;
    int j_inhibit;
    int h_inhibit;
};
int rust_ini_traj(void *, const char *, IniRead, TrajConfig *);
}
