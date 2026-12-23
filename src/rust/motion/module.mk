# SPDX-License-Identifier: GPL-2.0-only
# USPACE motmod uses the Rust cubic interpolator and SimpleTp and servo joint command updates.
RUST_MOTION_DIR ?= rust/motion

objects/motmod_rust_core.o: $(wildcard $(RUST_MOTION_DIR)/src/*.rs) \
    $(RUST_MOTION_DIR)/../toolchain.sh rust/motion/module.mk ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . "$(RUST_MOTION_DIR)/../toolchain.sh" && \
	    rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort \
	        -Crelocation-model=pic -O "$(RUST_MOTION_DIR)/src/lib.rs" -o objects/motmod_rust.o
	$(Q)ld -r --gc-sections -u cubicInit -u cubicDrain -u cubicSetSegmentTime \
	    -u cubicSetInterpolationRate -u cubicNeedNextPoint -u cubicAddPoint \
	    -u cubicInterpolate -u simple_tp_update \
	    -u motion_startup -u motion_periods -u motion_io_count -u motion_config_changed -u motion_interpolation \
	    -u motion_jog_active -u motion_stop_joints -u motion_start_teleop -u motion_axis_sync \
	    -u motion_joint_free -u motion_joint_queue_point -u motion_joint_interpolate \
	    -u motion_joint_hold_feedback -u motion_joint_soft_limit \
	    -u motion_joint_feedback -u motion_joint_compensate -u motion_joint_fault \
	    -u motion_update_mode -u motion_probe_cycle -u motion_joint_wheel \
	    -u motion_axis_jog -u motion_axis_abort -u motion_axis_wheel \
	    -u motion_axis_offset_request -u motion_axis_coord_offset -u motion_axis_constraint \
	    -u motion_axis_teleop -u motion_feed_scale -u motion_spindle_scale \
	    -u motion_check_faults -u motion_servo_cycle -u motion_dispatch -u motion_command_cycle \
	    -u motion_request_mode -u motion_run_command -u motion_admit_move \
	    -u motion_endpoint -u motion_limits_ok -u motion_input_flags \
	    -u motion_jog_limits -u motion_joint_jog -u motion_joint_jog_abort \
	    -u motion_spindle_command -u motion_spindle_output -u motion_spindle_orient_feedback \
	    -u motion_spindle_index -u motion_comp_append \
	    -u motion_config_count -u motion_config_override -u motion_config_enable \
	    -u motion_config_ferror -u motion_config_limit_override \
	    -u motion_feed_output -u motion_motor_command -u motion_free_velocity \
	    -u motion_publish_joint -u motion_publish_step \
	    -u motion_cartesian_feedback -u motion_position_cycle objects/motmod_rust.o -o $@

../rtlib/motmod.so: $(call TORTOBJS,motmod.o) objects/motmod_rust_core.o
