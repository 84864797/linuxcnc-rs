// SPDX-License-Identifier: GPL-2.0-only
//! Updating runtime motion configuration.

#[no_mangle]
pub extern "C" fn motion_config_count(request: i32, capacity: i32, fallback: i32) -> i32 {
    if request > 0 && request <= capacity { request } else { fallback }
}

#[no_mangle]
pub extern "C" fn motion_config_override(scale: f64) -> f64 {
    if scale < 0. { 0. } else { scale }
}

#[no_mangle]
pub extern "C" fn motion_config_enable(flags: u8, mask: u8, enabled: i32) -> u8 {
    if enabled != 0 { flags | mask } else { flags & !mask }
}

#[no_mangle]
pub extern "C" fn motion_config_ferror(limit: &mut f64, requested: f64) {
    if requested.is_finite() && requested >= 0. {
        *limit = requested;
    }
}

#[no_mangle]
pub extern "C" fn motion_config_limit_override(flags: &mut u16, joint: u32, enabled: i32) -> u32 {
    *flags &= !8;
    if enabled == 0 {
        return 0;
    }
    let negative = (*flags & 0x20 != 0) as u32;
    let positive = (*flags & 0x10 != 0) as u32;
    (negative | positive << 1).wrapping_shl(joint * 2)
}
