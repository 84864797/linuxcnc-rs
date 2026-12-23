// SPDX-License-Identifier: GPL-2.0-only
//! Trajectory planner with offline and LinuxCNC rtmod adapters.
//! No allocations, locks or direct HAL access in the planner.
#![cfg_attr(not(test), no_std)]
#![allow(non_snake_case)]
pub mod blend;
pub mod geometry;
mod io;
mod live;
pub mod path;
pub mod profile;
pub mod queue;
pub mod runtime;
pub mod spindle;
