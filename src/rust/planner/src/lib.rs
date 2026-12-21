// SPDX-License-Identifier: GPL-2.0-only
//! Offline trajectory planner. No allocations, locks or live HAL state.
#![cfg_attr(not(test), no_std)]
#![allow(non_snake_case)]
pub mod blend;
pub mod geometry;
pub mod path;
pub mod profile;
pub mod queue;
pub mod runtime;
pub mod spindle;
