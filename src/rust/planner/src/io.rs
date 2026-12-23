// SPDX-License-Identifier: GPL-2.0-only
//! Outputs associated with a queued trajectory segment.
use core::ffi::c_char;

/// Mirrors syncdio_t. Output values are written only when their mask bit is set.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Io {
    pub(crate) pending: i8,
    pub(crate) digital_mask: u64,
    pub(crate) analog_mask: u64,
    pub(crate) digital: [i8; 64],
    pub(crate) analog: [f64; 64],
}

impl Io {
    pub(crate) fn emit(
        &mut self,
        digital_count: i32,
        analog_count: i32,
        mut digital: impl FnMut(i32, i32),
        mut analog: impl FnMut(i32, f64),
    ) {
        if self.pending == 0 {
            return;
        }
        for (i, &v) in self.digital.iter().enumerate().take(digital_count.max(0) as usize) {
            if self.digital_mask & (1u64 << i) != 0 && v != 0 {
                digital(i as i32, (v > 0) as i32);
            }
        }
        for (i, &v) in self.analog.iter().enumerate().take(analog_count.max(0) as usize) {
            if self.analog_mask & (1u64 << i) != 0 {
                analog(i as i32, v);
            }
        }
        self.pending = 0;
    }
}

/// # Safety
/// io is the initialized, exclusively owned set of pending outputs.
#[no_mangle]
pub unsafe extern "C" fn planner_io_clear(io: &mut Io) {
    *io = Io {
        pending: 0,
        digital_mask: 0,
        analog_mask: 0,
        digital: [0; 64],
        analog: [0.; 64],
    };
}

/// # Safety
/// io is the initialized, exclusively owned set of pending outputs.
#[no_mangle]
pub unsafe extern "C" fn planner_io_set_digital(io: &mut Io, index: i32, on: u8) -> i32 {
    let Some(output) = io.digital.get_mut(index as usize) else {
        return -1;
    };
    *output = if on == 0 { -1 } else { 1 };
    io.digital_mask |= 1u64 << index;
    io.pending = 1;
    0
}

/// # Safety
/// io is the initialized, exclusively owned set of pending outputs.
#[no_mangle]
pub unsafe extern "C" fn planner_io_set_analog(io: &mut Io, index: i32, value: f64) -> i32 {
    let Some(output) = io.analog.get_mut(index as usize) else {
        return -1;
    };
    *output = value;
    io.analog_mask |= 1u64 << index;
    io.pending = 1;
    0
}

/// # Safety
/// io is initialized and exclusive. Callbacks must not reenter the planner.
#[no_mangle]
pub unsafe extern "C" fn planner_io_emit(
    io: &mut Io,
    digital_count: i32,
    analog_count: i32,
    digital: Option<extern "C" fn(i32, c_char)>,
    analog: Option<extern "C" fn(i32, f64)>,
) {
    io.emit(
        digital_count,
        analog_count,
        |index, value| {
            if let Some(write) = digital {
                write(index, value as c_char);
            }
        },
        |index, value| {
            if let Some(write) = analog {
                write(index, value);
            }
        },
    );
}
