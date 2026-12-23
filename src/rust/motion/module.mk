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
	    -u motion_joint_free -u motion_joint_queue_point -u motion_joint_interpolate \
	    -u motion_joint_hold_feedback -u motion_joint_soft_limit \
	    -u motion_joint_feedback -u motion_joint_compensate -u motion_joint_fault \
	    -u motion_update_mode -u motion_probe_cycle -u motion_joint_wheel \
	    -u motion_axis_jog -u motion_axis_abort -u motion_axis_wheel \
	    -u motion_axis_offset_request -u motion_axis_coord_offset -u motion_axis_constraint \
	    -u motion_axis_teleop -u motion_feed_scale -u motion_spindle_scale \
	    -u motion_check_faults -u motion_servo_cycle -u motion_command_cycle \
	    -u motion_request_mode -u motion_run_command objects/motmod_rust.o -o $@

# Use the stock object's dependency file for the shared motion headers.
objects/motmod_rust_control.o: emc/motion/control.c emc/motion/joint_io.h objects/rtemc/motion/control.o rust/motion/module.mk
	$(Q)$(CC) -c $(OPT) $(DEBUG) $(EXTRA_DEBUG) -DRTAPI $(EXTRA_CFLAGS) -DMOTMOD_RUST_JOINTS $< -o $@

objects/motmod_rust_axis.o: emc/motion/axis.c objects/rtemc/motion/axis.o rust/motion/module.mk
	$(Q)$(CC) -c $(OPT) $(DEBUG) $(EXTRA_DEBUG) -DRTAPI $(EXTRA_CFLAGS) -DMOTMOD_RUST_JOINTS $< -o $@

objects/motmod_rust_command.o: emc/motion/command.c objects/rtemc/motion/command.o rust/motion/module.mk
	$(Q)$(CC) -c $(OPT) $(DEBUG) $(EXTRA_DEBUG) -DRTAPI $(EXTRA_CFLAGS) -DMOTMOD_RUST_JOINTS $< -o $@

motmod_inputs := $(filter-out objects/rtemc/kinematics/cubic.o objects/rtemc/motion/simple_tp.o objects/rtemc/motion/control.o objects/rtemc/motion/axis.o objects/rtemc/motion/command.o,$(call TORTOBJS,motmod.o))
../rtlib/motmod.so: $(motmod_inputs) objects/motmod_rust_command.o objects/motmod_rust_axis.o objects/motmod_rust_control.o objects/motmod_rust_core.o
