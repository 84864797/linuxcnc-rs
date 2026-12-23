// SPDX-License-Identifier: GPL-2.0-only
//! Feed and spindle override policy for each servo cycle.
const SPINDLE_OVERRIDE: u8 = 1;
const FEED_OVERRIDE: u8 = 2;
const ADAPTIVE_FEED: u8 = 4;
const FEED_HOLD: u8 = 8;

#[repr(C)]
pub struct FeedInputs {
    feed: f64,
    rapid: f64,
    adaptive: f64,
    coordinated: i32,
    free: i32,
    traverse: i32,
    reverse: i32,
    feed_hold: u8,
    feed_inhibit: u8,
    queued_enables: u8,
    current_enables: u8,
}

#[repr(C)]
pub struct FeedResult {
    scale: f64,
    enables: u8,
}

#[no_mangle]
pub extern "C" fn motion_feed_scale(
    inputs: &FeedInputs, set_direction: unsafe extern "C" fn(i32) -> i32, output: &mut FeedResult,
) {
    let enables = if inputs.coordinated != 0 { inputs.queued_enables } else { inputs.current_enables };
    let mut scale = 1.;
    if inputs.free == 0 && enables & FEED_OVERRIDE != 0 {
        scale *= if inputs.traverse != 0 { inputs.rapid } else { inputs.feed };
    }
    if enables & ADAPTIVE_FEED != 0 {
        let adaptive = inputs.adaptive.clamp(-1., 1.);
        let mut factor = adaptive.abs();
        let changed = (adaptive < 0. && inputs.reverse == 0)
            || (adaptive > 0. && inputs.reverse == 1);
        if changed && unsafe { set_direction((adaptive < 0.) as i32) } != 0 {
            factor = 0.;
        }
        scale *= factor;
    }
    if (enables & FEED_HOLD != 0 && inputs.feed_hold != 0) || enables & inputs.feed_inhibit != 0 {
        scale = 0.;
    }
    *output = FeedResult { scale, enables };
}

#[no_mangle]
pub extern "C" fn motion_spindle_scale(enables: u8, requested: f64, inhibit: u8) -> f64 {
    let mut scale = 1.;
    if enables & SPINDLE_OVERRIDE != 0 {
        scale *= requested;
    }
    if enables & inhibit != 0 {
        scale = 0.;
    }
    scale
}

#[test]
fn coordinated_override_and_direction_gate() {
    unsafe extern "C" fn moving(_: i32) -> i32 { -1 }
    unsafe extern "C" fn stopped(direction: i32) -> i32 {
        if direction == 1 { 0 } else { -1 }
    }
    let mut inputs = FeedInputs {
        feed: 0.8_f64, rapid: 0.4_f64, adaptive: -0.5_f64, coordinated: 1,
        free: 0, traverse: 1, reverse: 0, feed_hold: 0, feed_inhibit: 0,
        queued_enables: FEED_OVERRIDE | ADAPTIVE_FEED | FEED_HOLD | SPINDLE_OVERRIDE,
        current_enables: 0,
    };
    let mut result = FeedResult { scale: 1., enables: 0 };
    motion_feed_scale(&inputs, moving, &mut result);
    assert_eq!(result.scale, 0.);
    motion_feed_scale(&inputs, stopped, &mut result);
    assert_eq!(result.scale, 0.2_f64);
    assert_eq!(motion_spindle_scale(result.enables, 0.75_f64, 0), 0.75_f64);
    inputs.feed_hold = 1;
    motion_feed_scale(&inputs, stopped, &mut result);
    assert_eq!(result.scale, 0.);
    assert_eq!(motion_spindle_scale(result.enables, 0.75_f64, 1), 0.);
}
