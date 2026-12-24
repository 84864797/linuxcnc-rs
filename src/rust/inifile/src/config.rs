// SPDX-License-Identifier: GPL-2.0-or-later
//! Machine configuration. Read every numeric field before issuing setters.
use core::ffi::{c_char, c_void, CStr};

type Read = unsafe extern "C" fn(*mut c_void, *const c_char, *const c_char, i32, *mut f64) -> i32;
struct Section {
    file: *mut c_void,
    name: *const c_char,
    read: Read,
}
impl Section {
    fn get(&self, key: &CStr, kind: i32, default: f64) -> Result<f64, ()> {
        let mut value = default;
        // SAFETY: the caller keeps the file, section name and callback alive
        // for the duration of this synchronous read. No pointers are retained.
        let rc = unsafe { (self.read)(self.file, self.name, key.as_ptr(), kind, &mut value) };
        if rc != 0 || !value.is_finite() {
            return Err(());
        }
        Ok(value)
    }
    fn number(&self, key: &CStr, default: f64) -> Result<f64, ()> {
        self.get(key, 0, default)
    }
    fn integer(&self, key: &CStr, default: i32) -> Result<i32, ()> {
        checked_int(self.get(key, 1, default as f64)?)
    }
    fn flag(&self, key: &CStr) -> Result<i32, ()> {
        Ok((self.get(key, 2, 0.0)? != 0.0) as i32)
    }
}

fn checked_int(n: f64) -> Result<i32, ()> {
    if n >= i32::MIN as f64 && n <= i32::MAX as f64 {
        Ok(n as i32)
    } else {
        Err(())
    }
}

#[no_mangle]
pub extern "C" fn rust_ini_changed(old: f64, new: f64) -> i32 {
    (new.is_finite() && (old - new).abs() > 0.00001) as i32
}

#[no_mangle]
pub unsafe extern "C" fn rust_ini_axis_mask(coord: *const c_char) -> i32 {
    if coord.is_null() {
        return 7;
    }
    let mut mask = 0;
    for ch in CStr::from_ptr(coord).to_bytes() {
        if let Some(i) = b"XYZABCUVW"
            .iter()
            .position(|c| *c == ch.to_ascii_uppercase())
        {
            mask |= 1 << i;
        }
    }
    mask
}

#[no_mangle]
pub unsafe extern "C" fn rust_ini_home(mut text: *const c_char, out: *mut [f64; 3]) -> i32 {
    if out.is_null() {
        return -1;
    }
    let mut xyz = [0.0; 3];
    if !text.is_null() {
        for value in &mut xyz {
            let mut end = core::ptr::null_mut();
            *value = super::strtod(text, &mut end);
            if end == text.cast_mut() || !value.is_finite() {
                return -1;
            }
            text = end;
            // Match the historical whitespace-separated XYZ tokens.
            while *text != 0 && !(*text as u8).is_ascii_whitespace() {
                text = text.add(1);
            }
        }
    }
    out.write(xyz);
    0
}

#[repr(C)]
pub struct AxisConfig {
    min_limit: f64,
    max_limit: f64,
    ratio: f64,
    requested_ratio: f64,
    velocity: f64,
    acceleration: f64,
    locking_joint: i32,
}
fn read_axis(s: &Section) -> Result<AxisConfig, ()> {
    let requested = s.number(c"OFFSET_AV_RATIO", 0.0)?;
    Ok(AxisConfig {
        min_limit: s.number(c"MIN_LIMIT", -1e99)?,
        max_limit: s.number(c"MAX_LIMIT", 1e99)?,
        ratio: if (0.0..=0.9).contains(&requested) {
            requested
        } else {
            0.1
        },
        requested_ratio: requested,
        velocity: s.number(c"MAX_VELOCITY", 1.0)?,
        acceleration: s.number(c"MAX_ACCELERATION", 1.0)?,
        locking_joint: s.integer(c"LOCKING_INDEXER_JOINT", -1)?,
    })
}
#[no_mangle]
pub unsafe extern "C" fn rust_ini_axis(
    file: *mut c_void,
    name: *const c_char,
    read: Option<Read>,
    out: *mut AxisConfig,
) -> i32 {
    let Some(read) = read else {
        return -1;
    };
    if file.is_null() || name.is_null() || out.is_null() {
        return -1;
    }
    match read_axis(&Section { file, name, read }) {
        Ok(config) => {
            out.write(config);
            0
        }
        Err(()) => -1,
    }
}

#[repr(C)]
pub struct JointConfig {
    backlash: f64,
    min_limit: f64,
    max_limit: f64,
    ferror: f64,
    min_ferror: f64,
    home: f64,
    offset: f64,
    search_vel: f64,
    latch_vel: f64,
    final_vel: f64,
    is_shared: i32,
    use_index: i32,
    encoder_does_not_reset: i32,
    ignore_limits: i32,
    sequence: i32,
    volatile_home: i32,
    locking_indexer: i32,
    absolute_encoder: i32,
    velocity: f64,
    acceleration: f64,
    comp_file_type: i32,
}
fn read_joint(s: &Section) -> Result<JointConfig, ()> {
    let ferror = s.number(c"FERROR", 1.0)?;
    Ok(JointConfig {
        backlash: s.number(c"BACKLASH", 0.0)?,
        min_limit: s.number(c"MIN_LIMIT", -1e99)?,
        max_limit: s.number(c"MAX_LIMIT", 1e99)?,
        ferror: ferror,
        min_ferror: s.number(c"MIN_FERROR", ferror)?,
        home: s.number(c"HOME", 0.0)?,
        offset: s.number(c"HOME_OFFSET", 0.0)?,
        search_vel: s.number(c"HOME_SEARCH_VEL", 0.0)?,
        latch_vel: s.number(c"HOME_LATCH_VEL", 0.0)?,
        final_vel: s.number(c"HOME_FINAL_VEL", -1.0)?,
        is_shared: s.flag(c"HOME_IS_SHARED")?,
        use_index: s.flag(c"HOME_USE_INDEX")?,
        encoder_does_not_reset: s.flag(c"HOME_INDEX_NO_ENCODER_RESET")?,
        ignore_limits: s.flag(c"HOME_IGNORE_LIMITS")?,
        sequence: s.integer(c"HOME_SEQUENCE", 999)?,
        volatile_home: s.integer(c"VOLATILE_HOME", 0)?,
        locking_indexer: s.integer(c"LOCKING_INDEXER", 0)?,
        absolute_encoder: s.integer(c"HOME_ABSOLUTE_ENCODER", 0)?,
        velocity: s.number(c"MAX_VELOCITY", 1.0)?,
        acceleration: s.number(c"MAX_ACCELERATION", 1.0)?,
        comp_file_type: s.integer(c"COMP_FILE_TYPE", 0)?,
    })
}
#[no_mangle]
pub unsafe extern "C" fn rust_ini_joint(
    file: *mut c_void,
    name: *const c_char,
    read: Option<Read>,
    out: *mut JointConfig,
) -> i32 {
    let Some(read) = read else {
        return -1;
    };
    if file.is_null() || name.is_null() || out.is_null() {
        return -1;
    }
    match read_joint(&Section { file, name, read }) {
        Ok(config) => {
            out.write(config);
            0
        }
        Err(()) => -1,
    }
}

#[repr(C)]
pub struct SpindleConfig {
    fastest_pos: f64,
    slowest_pos: f64,
    slowest_neg: f64,
    fastest_neg: f64,
    home_sequence: i32,
    search_vel: f64,
    increment: f64,
}
fn read_spindle(s: &Section) -> Result<SpindleConfig, ()> {
    let fast = s.number(c"MAX_FORWARD_VELOCITY", 1e99)?;
    let slow = s.number(c"MIN_FORWARD_VELOCITY", 0.0)?;
    Ok(SpindleConfig {
        fastest_pos: fast,
        slowest_pos: slow,
        slowest_neg: -s.number(c"MIN_REVERSE_VELOCITY", slow)?.abs(),
        fastest_neg: -s.number(c"MAX_REVERSE_VELOCITY", fast)?.abs(),
        home_sequence: checked_int(s.number(c"HOME_SEQUENCE", 0.0)?)?,
        search_vel: checked_int(s.number(c"HOME_SEARCH_VELOCITY", 0.0)?)? as f64,
        increment: s.number(c"INCREMENT", 100.0)?,
    })
}
#[no_mangle]
pub unsafe extern "C" fn rust_ini_spindle(
    file: *mut c_void,
    name: *const c_char,
    read: Option<Read>,
    out: *mut SpindleConfig,
) -> i32 {
    let Some(read) = read else {
        return -1;
    };
    if file.is_null() || name.is_null() || out.is_null() {
        return -1;
    }
    match read_spindle(&Section { file, name, read }) {
        Ok(config) => {
            out.write(config);
            0
        }
        Err(()) => -1,
    }
}

#[repr(C)]
pub struct TrajConfig {
    spindles: i32,
    velocity: f64,
    max_velocity: f64,
    acceleration: f64,
    max_acceleration: f64,
    enable: i32,
    fallback: i32,
    depth: i32,
    cycles: i32,
    frequency: f64,
    kink: f64,
    j_inhibit: i32,
    h_inhibit: i32,
}
fn read_traj(s: &Section) -> Result<TrajConfig, ()> {
    Ok(TrajConfig {
        spindles: s.integer(c"SPINDLES", 1)?,
        velocity: s.number(c"DEFAULT_LINEAR_VELOCITY", 1.0)?,
        max_velocity: s.number(c"MAX_LINEAR_VELOCITY", 1e99)?,
        acceleration: s.number(c"DEFAULT_LINEAR_ACCELERATION", 1e99)?,
        max_acceleration: s.number(c"MAX_LINEAR_ACCELERATION", 1e99)?,
        enable: s.integer(c"ARC_BLEND_ENABLE", 1)?,
        fallback: s.integer(c"ARC_BLEND_FALLBACK_ENABLE", 0)?,
        depth: s.integer(c"ARC_BLEND_OPTIMIZATION_DEPTH", 50)?,
        cycles: s.integer(c"ARC_BLEND_GAP_CYCLES", 4)?,
        frequency: s.number(c"ARC_BLEND_RAMP_FREQ", 100.0)?,
        kink: s.number(c"ARC_BLEND_KINK_RATIO", 0.1)?,
        j_inhibit: s.integer(c"NO_PROBE_JOG_ERROR", 0)?,
        h_inhibit: s.integer(c"NO_PROBE_HOME_ERROR", 0)?,
    })
}
#[no_mangle]
pub unsafe extern "C" fn rust_ini_traj(
    file: *mut c_void,
    name: *const c_char,
    read: Option<Read>,
    out: *mut TrajConfig,
) -> i32 {
    let Some(read) = read else {
        return -1;
    };
    if file.is_null() || name.is_null() || out.is_null() {
        return -1;
    }
    match read_traj(&Section { file, name, read }) {
        Ok(config) => {
            out.write(config);
            0
        }
        Err(()) => -1,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    unsafe extern "C" fn fixture(
        _: *mut c_void,
        _: *const c_char,
        key: *const c_char,
        _: i32,
        value: *mut f64,
    ) -> i32 {
        match CStr::from_ptr(key).to_bytes() {
            b"FERROR" => *value = 2.5,
            b"OFFSET_AV_RATIO" => *value = 0.95,
            b"MAX_FORWARD_VELOCITY" => *value = 1800.0,
            b"MIN_REVERSE_VELOCITY" => *value = -90.0,
            b"HOME_SEQUENCE" => *value = -2.0,
            _ => {}
        }
        0
    }
    #[test]
    fn machine_defaults_and_overrides() {
        let s = Section {
            file: core::ptr::null_mut(),
            name: c"test".as_ptr(),
            read: fixture,
        };
        let j = read_joint(&s).unwrap();
        assert_eq!((j.min_ferror, j.sequence, j.final_vel), (2.5, -2, -1.0));
        let a = read_axis(&s).unwrap();
        assert_eq!((a.ratio, a.locking_joint), (0.1, -1));
        let t = read_traj(&s).unwrap();
        assert_eq!(
            (t.spindles, t.depth, t.cycles, t.frequency),
            (1, 50, 4, 100.0)
        );
        let p = read_spindle(&s).unwrap();
        assert_eq!(
            (p.fastest_neg, p.slowest_neg, p.increment),
            (-1800.0, -90.0, 100.0)
        );
    }
    #[test]
    fn coordinates_and_home() {
        let mut xyz = [1.0; 3];
        unsafe {
            assert_eq!(rust_ini_axis_mask(core::ptr::null()), 7);
            assert_eq!(rust_ini_axis_mask(c"xYy z aBC U Vw".as_ptr()), 511);
            assert_eq!(rust_ini_home(c"1 -2\t3.5".as_ptr(), &mut xyz), 0);
            assert_eq!(xyz, [1.0, -2.0, 3.5]);
            for text in [c"0 1", c"0 NaN 2", c"0 1 1e999"] {
                assert_eq!(rust_ini_home(text.as_ptr(), &mut xyz), -1);
                assert_eq!(xyz, [1.0, -2.0, 3.5]);
            }
        }
        assert_eq!(rust_ini_changed(0.0, 0.00001), 0);
        assert_eq!(rust_ini_changed(0.0, -0.00002), 1);
        assert_eq!(rust_ini_changed(0.0, f64::INFINITY), 0);
    }
}
