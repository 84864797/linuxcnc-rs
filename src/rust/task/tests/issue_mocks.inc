// Auto-generated recording bridge mocks for cargo tests of the task crate.

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_operator_error(id: i32, msg: *const c_char) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    nums.push(id as f64);
    strs.push(msg as *const c_char);
    issue_log("task_rust_emc_operator_error", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_operator_text(id: i32, msg: *const c_char) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    nums.push(id as f64);
    strs.push(msg as *const c_char);
    issue_log("task_rust_emc_operator_text", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_operator_display(id: i32, msg: *const c_char) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    nums.push(id as f64);
    strs.push(msg as *const c_char);
    issue_log("task_rust_emc_operator_display", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_operator_error_kind(kind: i32, msg: *const c_char) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    nums.push(kind as f64);
    strs.push(msg as *const c_char);
    issue_log("task_rust_emc_operator_error_kind", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_system_cmd(s: *const c_char) -> i32 {
    let nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    strs.push(s as *const c_char);
    issue_log("task_rust_emc_system_cmd", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_disable(joint: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    issue_log("task_rust_emc_joint_disable", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_enable(joint: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    issue_log("task_rust_emc_joint_enable", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_home(joint: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    issue_log("task_rust_emc_joint_home", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_unhome(joint: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    issue_log("task_rust_emc_joint_unhome", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_set_backlash(joint: i32, backlash: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    nums.push(backlash);
    issue_log("task_rust_emc_joint_set_backlash", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_set_homing_params(joint: i32, home: f64, offset: f64, home_vel: f64, search_vel: f64, latch_vel: f64, use_index: i32, encoder_does_not_reset: i32, ignore_limits: i32, is_shared: i32, home_sequence: i32, volatile_home: i32, locking_indexer: i32, absolute_encoder: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    nums.push(home);
    nums.push(offset);
    nums.push(home_vel);
    nums.push(search_vel);
    nums.push(latch_vel);
    nums.push(use_index as f64);
    nums.push(encoder_does_not_reset as f64);
    nums.push(ignore_limits as f64);
    nums.push(is_shared as f64);
    nums.push(home_sequence as f64);
    nums.push(volatile_home as f64);
    nums.push(locking_indexer as f64);
    nums.push(absolute_encoder as f64);
    issue_log("task_rust_emc_joint_set_homing_params", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_set_ferror(joint: i32, ferror: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    nums.push(ferror);
    issue_log("task_rust_emc_joint_set_ferror", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_set_min_ferror(joint: i32, ferror: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    nums.push(ferror);
    issue_log("task_rust_emc_joint_set_min_ferror", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_set_max_position_limit(joint: i32, limit: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    nums.push(limit);
    issue_log("task_rust_emc_joint_set_max_position_limit", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_set_min_position_limit(joint: i32, limit: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    nums.push(limit);
    issue_log("task_rust_emc_joint_set_min_position_limit", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_halt(joint: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    issue_log("task_rust_emc_joint_halt", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_override_limits(joint: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    issue_log("task_rust_emc_joint_override_limits", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_joint_load_comp(joint: i32, file: *const c_char, kind: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    nums.push(joint as f64);
    strs.push(file as *const c_char);
    nums.push(kind as f64);
    issue_log("task_rust_emc_joint_load_comp", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_jog_cont(nr: i32, vel: f64, jjogmode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(nr as f64);
    nums.push(vel);
    nums.push(jjogmode as f64);
    issue_log("task_rust_emc_jog_cont", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_jog_stop(nr: i32, jjogmode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(nr as f64);
    nums.push(jjogmode as f64);
    issue_log("task_rust_emc_jog_stop", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_jog_incr(nr: i32, incr: f64, vel: f64, jjogmode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(nr as f64);
    nums.push(incr);
    nums.push(vel);
    nums.push(jjogmode as f64);
    issue_log("task_rust_emc_jog_incr", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_jog_abs(nr: i32, pos: f64, vel: f64, jjogmode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(nr as f64);
    nums.push(pos);
    nums.push(vel);
    nums.push(jjogmode as f64);
    issue_log("task_rust_emc_jog_abs", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_scale(scale: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(scale);
    issue_log("task_rust_emc_traj_set_scale", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_rapid_scale(scale: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(scale);
    issue_log("task_rust_emc_traj_set_rapid_scale", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_max_velocity(vel: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(vel);
    issue_log("task_rust_emc_traj_set_max_velocity", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_spindle_scale(spindle: i32, scale: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    nums.push(scale);
    issue_log("task_rust_emc_traj_set_spindle_scale", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_fo_enable(mode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(mode as f64);
    issue_log("task_rust_emc_traj_set_fo_enable", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_fh_enable(mode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(mode as f64);
    issue_log("task_rust_emc_traj_set_fh_enable", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_so_enable(mode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(mode as f64);
    issue_log("task_rust_emc_traj_set_so_enable", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_velocity(vel: f64, ini_maxvel: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(vel);
    nums.push(ini_maxvel);
    issue_log("task_rust_emc_traj_set_velocity", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_acceleration(acc: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(acc);
    issue_log("task_rust_emc_traj_set_acceleration", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_update_tag(_cmd: *mut std::ffi::c_void) -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_traj_update_tag", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_linear_move(end9: *const f64, kind: i32, vel: f64, ini_maxvel: f64, acc: f64, indexer_jnum: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    if !end9.is_null() { for i in 0..9 { nums.push(*end9.add(i)); } } else { nums.push(f64::NAN); }
    nums.push(kind as f64);
    nums.push(vel);
    nums.push(ini_maxvel);
    nums.push(acc);
    nums.push(indexer_jnum as f64);
    issue_log("task_rust_emc_traj_linear_move", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_circular_move(end9: *const f64, center3: *const f64, normal3: *const f64, turn: i32, kind: i32, vel: f64, ini_maxvel: f64, acc: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    if !end9.is_null() { for i in 0..9 { nums.push(*end9.add(i)); } } else { nums.push(f64::NAN); }
    if !center3.is_null() { for i in 0..3 { nums.push(*center3.add(i)); } } else { nums.push(f64::NAN); }
    if !normal3.is_null() { for i in 0..3 { nums.push(*normal3.add(i)); } } else { nums.push(f64::NAN); }
    nums.push(turn as f64);
    nums.push(kind as f64);
    nums.push(vel);
    nums.push(ini_maxvel);
    nums.push(acc);
    issue_log("task_rust_emc_traj_circular_move", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_pause() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_traj_pause", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_resume() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_traj_resume", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_abort() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_traj_abort", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_reverse() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_traj_reverse", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_forward() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_traj_forward", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_term_cond(cond: i32, tolerance: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(cond as f64);
    nums.push(tolerance);
    issue_log("task_rust_emc_traj_set_term_cond", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_spindlesync(spindle: i32, feed_per_revolution: f64, wait_for_index: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    nums.push(feed_per_revolution);
    nums.push(wait_for_index as f64);
    issue_log("task_rust_emc_traj_set_spindlesync", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_offset(offset9: *const f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    if !offset9.is_null() { for i in 0..9 { nums.push(*offset9.add(i)); } } else { nums.push(f64::NAN); }
    issue_log("task_rust_emc_traj_set_offset", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_clear_probe_tripped_flag() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_traj_clear_probe_tripped_flag", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_probe(pos9: *const f64, kind: i32, vel: f64, ini_maxvel: f64, acc: f64, probe_type: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    if !pos9.is_null() { for i in 0..9 { nums.push(*pos9.add(i)); } } else { nums.push(f64::NAN); }
    nums.push(kind as f64);
    nums.push(vel);
    nums.push(ini_maxvel);
    nums.push(acc);
    nums.push(probe_type as f64);
    issue_log("task_rust_emc_traj_probe", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_rigid_tap(pos9: *const f64, vel: f64, ini_maxvel: f64, acc: f64, scale: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    if !pos9.is_null() { for i in 0..9 { nums.push(*pos9.add(i)); } } else { nums.push(f64::NAN); }
    nums.push(vel);
    nums.push(ini_maxvel);
    nums.push(acc);
    nums.push(scale);
    issue_log("task_rust_emc_traj_rigid_tap", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_mode(mode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(mode as f64);
    issue_log("task_rust_emc_traj_set_mode", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_motion_set_aout(index: i32, start: f64, end: f64, now: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(index as f64);
    nums.push(start);
    nums.push(end);
    nums.push(now as f64);
    issue_log("task_rust_emc_motion_set_aout", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_motion_set_dout(index: i32, start: i32, end: i32, now: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(index as f64);
    nums.push(start as f64);
    nums.push(end as f64);
    nums.push(now as f64);
    issue_log("task_rust_emc_motion_set_dout", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_traj_set_af_enable(enable: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(enable as f64);
    issue_log("task_rust_emc_traj_set_af_enable", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_io_set_debug(debug: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(debug as f64);
    issue_log("task_rust_emc_io_set_debug", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_motion_set_debug(debug: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(debug as f64);
    issue_log("task_rust_emc_motion_set_debug", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_speed(spindle: i32, speed: f64, factor: f64, xoffset: f64) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    nums.push(speed);
    nums.push(factor);
    nums.push(xoffset);
    issue_log("task_rust_emc_spindle_speed", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_orient(spindle: i32, angle: f64, mode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    nums.push(angle);
    nums.push(mode as f64);
    issue_log("task_rust_emc_spindle_orient", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_on(spindle: i32, speed: f64, factor: f64, xoffset: f64, wait_for: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    nums.push(speed);
    nums.push(factor);
    nums.push(xoffset);
    nums.push(wait_for as f64);
    issue_log("task_rust_emc_spindle_on", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_off(spindle: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    issue_log("task_rust_emc_spindle_off", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_brake_release(spindle: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    issue_log("task_rust_emc_spindle_brake_release", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_brake_engage(spindle: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    issue_log("task_rust_emc_spindle_brake_engage", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_increase(spindle: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    issue_log("task_rust_emc_spindle_increase", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_decrease(spindle: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    issue_log("task_rust_emc_spindle_decrease", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_constant(spindle: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    issue_log("task_rust_emc_spindle_constant", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_coolant_mist_on() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_coolant_mist_on", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_coolant_mist_off() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_coolant_mist_off", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_coolant_flood_on() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_coolant_flood_on", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_coolant_flood_off() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_coolant_flood_off", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_lube_on() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_lube_on", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_lube_off() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_lube_off", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_tool_prepare(tool: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(tool as f64);
    issue_log("task_rust_emc_tool_prepare", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_tool_start_change() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_tool_start_change", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_tool_load() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_tool_load", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_tool_unload() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_tool_unload", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_tool_load_tool_table(file: *const c_char) -> i32 {
    let nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    strs.push(file as *const c_char);
    issue_log("task_rust_emc_tool_load_tool_table", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_tool_set_offset(pocket: i32, toolno: i32, offset9: *const f64, diameter: f64, frontangle: f64, backangle: f64, orientation: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(pocket as f64);
    nums.push(toolno as f64);
    if !offset9.is_null() { for i in 0..9 { nums.push(*offset9.add(i)); } } else { nums.push(f64::NAN); }
    nums.push(diameter);
    nums.push(frontangle);
    nums.push(backangle);
    nums.push(orientation as f64);
    issue_log("task_rust_emc_tool_set_offset", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_tool_set_number(number: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(number as f64);
    issue_log("task_rust_emc_tool_set_number", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_task_init() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_task_init", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_task_abort() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_task_abort", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_motion_abort() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_motion_abort", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_task_state_restore() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_task_state_restore", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_io_abort(reason: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(reason as f64);
    issue_log("task_rust_emc_io_abort", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_spindle_abort(spindle: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(spindle as f64);
    issue_log("task_rust_emc_spindle_abort", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_abort_cleanup(reason: i32, msg: *const c_char) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    nums.push(reason as f64);
    strs.push(msg as *const c_char);
    issue_log("task_rust_emc_abort_cleanup", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_task_set_mode(mode: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(mode as f64);
    issue_log("task_rust_emc_task_set_mode", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_task_set_state(state: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(state as f64);
    issue_log("task_rust_emc_task_set_state", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plan_close() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_plan_close", &nums, &strs);
    ISSUE_PLAN_CLOSE_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plan_open(file: *const c_char) -> i32 {
    let nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    strs.push(file as *const c_char);
    issue_log("task_rust_emc_plan_open", &nums, &strs);
    ISSUE_PLAN_OPEN_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plan_execute(command: *const c_char, line: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    strs.push(command as *const c_char);
    nums.push(line as f64);
    issue_log("task_rust_emc_plan_execute", &nums, &strs);
    ISSUE_PLAN_EXECUTE_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plan_level() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_plan_level", &nums, &strs);
    ISSUE_PLAN_LEVEL.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plan_init() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_plan_init", &nums, &strs);
    ISSUE_PLAN_INIT_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plan_synch() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_plan_synch", &nums, &strs);
    ISSUE_PLAN_SYNCH_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plan_set_optional_stop(state: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(state as f64);
    issue_log("task_rust_emc_plan_set_optional_stop", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plan_set_block_delete(state: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(state as f64);
    issue_log("task_rust_emc_plan_set_block_delete", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plan_set_wait() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_plan_set_wait", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_plugin_call(_cmd: *mut std::ffi::c_void) -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_plugin_call", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_io_plugin_call(_cmd: *mut std::ffi::c_void) -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_io_plugin_call", &nums, &strs);
    0
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_all_homed() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_all_homed", &nums, &strs);
    ISSUE_ALL_HOMED.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_optional_stop() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_optional_stop", &nums, &strs);
    ISSUE_OPTIONAL_STOP.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_now() -> f64 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_now", &nums, &strs);
    issue_now()
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_emc_interp_list_clear() {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_emc_interp_list_clear", &nums, &strs);
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_open(filename: *const c_char) -> i32 {
    let nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    strs.push(filename as *const c_char);
    issue_log("task_rust_interp_open", &nums, &strs);
    ISSUE_INTERP_OPEN_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_read() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_interp_read", &nums, &strs);
    ISSUE_INTERP_READ_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_execute(command: *const c_char) -> i32 {
    let nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    strs.push(command as *const c_char);
    issue_log("task_rust_interp_execute", &nums, &strs);
    ISSUE_INTERP_EXECUTE_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_execute_line(command: *const c_char, line: i32) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    strs.push(command as *const c_char);
    nums.push(line as f64);
    issue_log("task_rust_interp_execute_line", &nums, &strs);
    ISSUE_INTERP_EXECUTE_LINE_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_synch() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_interp_synch", &nums, &strs);
    ISSUE_INTERP_SYNCH_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_close() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_interp_close", &nums, &strs);
    ISSUE_INTERP_CLOSE_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_reset() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_interp_reset", &nums, &strs);
    ISSUE_INTERP_RESET_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_line() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_interp_line", &nums, &strs);
    ISSUE_INTERP_LINE.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_call_level() -> i32 {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_interp_call_level", &nums, &strs);
    ISSUE_INTERP_CALL_LEVEL.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_command(dst: *mut c_char) {
    if !dst.is_null() {
        let s = b"mock-cmd\0";
        std::ptr::copy_nonoverlapping(s.as_ptr(), dst as *mut u8, s.len());
    }
    issue_log("task_rust_interp_command", &[], &[]);
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_on_abort(reason: i32, message: *const c_char) -> i32 {
    let mut nums: Vec<f64> = Vec::new();
    let mut strs: Vec<*const c_char> = Vec::new();
    nums.push(reason as f64);
    strs.push(message as *const c_char);
    issue_log("task_rust_interp_on_abort", &nums, &strs);
    ISSUE_INTERP_ON_ABORT_RC.load(Ordering::SeqCst)
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_interp_exit() {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_interp_exit", &nums, &strs);
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_canon_finish() {
    let nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    issue_log("task_rust_canon_finish", &nums, &strs);
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_canon_set_optional_stop(state: i32) {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(state as f64);
    issue_log("task_rust_canon_set_optional_stop", &nums, &strs);
}

#[no_mangle]
pub unsafe extern "C" fn task_rust_canon_set_block_delete(state: i32) {
    let mut nums: Vec<f64> = Vec::new();
    let strs: Vec<*const c_char> = Vec::new();
    nums.push(state as f64);
    issue_log("task_rust_canon_set_block_delete", &nums, &strs);
}
