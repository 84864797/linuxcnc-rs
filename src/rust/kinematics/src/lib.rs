// SPDX-License-Identifier: GPL-2.0-only
//! Fixed-table XYZAC and XYZBC tilting-rotary-table transforms.
//! The update path uses no allocator, locks, I/O or panicking operations.
#![cfg_attr(not(test), no_std)]
#[cfg(target_pointer_width = "64")]
pub mod ffi;
pub mod trt;
mod math;
