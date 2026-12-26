//! Exact Rust port of GMOCCAPY's deterministic UI layout / helper logic from
//! `gmoccapy.py` and `icon_theme_helper.py`.
//!
//! GDK color parsing uses the real `gdk_rgba_parse` via dlopen so that CSS
//! color quirks match PyGObject bit-for-bit. GObject widget ownership stays in
//! PyGObject; Rust returns the exact placement/color/icon-theme results.

use std::ffi::{c_char, CString};
use std::fs;
use std::path::Path;

use crate::dynlib::Lib;
use crate::json::Json;

fn arg<'a>(obj: &'a Json, key: &str) -> &'a Json {
    match obj {
        Json::Obj(items) => items.iter().find(|(k, _)| k == key).map(|(_, v)| v)
            .unwrap_or(&Json::Null),
        _ => &Json::Null,
    }
}

fn str_list(j: &Json) -> Vec<String> {
    match j {
        Json::Arr(items) => items.iter().filter_map(|x| x.as_str().map(|s| s.to_owned())).collect(),
        _ => Vec::new(),
    }
}

fn num(j: &Json) -> i64 {
    match j { Json::Num(v) => *v as i64, Json::Bool(b) => *b as i64, _ => 0 }
}

fn call(name: &str, args: Vec<Json>) -> Json {
    let mut v = vec![Json::Str(name.to_owned())];
    v.extend(args);
    Json::Arr(v)
}

/// Port of `gmoccapy._get_joint_from_joint_axis_dic`.
pub fn get_joint_from_joint_axis_dic(
    dic: &[(String, String)], double_axis_letter: &[String], value: &str,
) -> Option<String> {
    let mut v = value.to_owned();
    if double_axis_letter.contains(&v) {
        v.push('0');
    }
    dic.iter()
        .find(|(_, axis)| *axis == v)
        .map(|(joint, _)| joint.clone())
}

/// Port of `gmoccapy._get_jog_mode`.
pub fn get_jog_mode(motion_mode: i64) -> i64 {
    if motion_mode == 1 { 1 } else { 0 }
}

/// Port of `gmoccapy._get_joint_no_or_axis_index`.
pub fn get_joint_no_or_axis_index(
    dic: &[(String, String)], double_axis_letter: &[String],
    all_homed: bool, motion_mode: i64, button_name: &str,
) -> Option<Json> {
    let _ = motion_mode;
    let first = button_name.chars().next()?;
    let mut joint_btn = false;
    if !"xyzabcuvw".contains(first) {
        if "012345678".contains(first) {
            joint_btn = true;
        } else {
            return None;
        }
    }
    let _ = motion_mode;
    if joint_btn {
        first.to_digit(10).map(|d| Json::Num(d as f64))
    } else if all_homed {
        "xyzabcuvw".chars().position(|c| c == first).map(|p| Json::Num(p as f64))
    } else {
        get_joint_from_joint_axis_dic(dic, double_axis_letter, &first.to_string())
            .map(Json::Str)
    }
}

/// Port of `gmoccapy._get_DRO_order`.
pub fn get_dro_order(dro_keys: &[String]) -> Vec<String> {
    if dro_keys.iter().any(|k| k == "Combi_DRO_9") {
        const ORDER: [&str; 10] = [
            "Combi_DRO_0", "Combi_DRO_9", "Combi_DRO_1", "Combi_DRO_2", "Combi_DRO_3",
            "Combi_DRO_4", "Combi_DRO_5", "Combi_DRO_6", "Combi_DRO_7", "Combi_DRO_8",
        ];
        ORDER.iter().filter(|name| dro_keys.iter().any(|k| k == *name))
            .map(|s| (*s).to_owned()).collect()
    } else {
        let mut out = dro_keys.to_vec();
        out.sort();
        out
    }
}

/// Port of `gmoccapy._arrange_jog_button_by_axis`: returns the exact
/// `grid.attach` / `show_all` call sequence.
pub fn arrange_jog_button_by_axis(dro_count: i64, button_names: &[String]) -> Vec<Json> {
    let mut out = Vec::new();
    let rows = if dro_count % 2 == 0 { dro_count / 2 } else { (dro_count + 1) / 2 } as f64;
    let mut col = 0i64;
    let mut row = 0i64;
    for ch in "xyzabcuvw".chars() {
        let minus = format!("{}-", ch);
        if !button_names.contains(&minus) { continue; }
        let plus = format!("{}+", ch);
        out.push(call("attach", vec![Json::Str(minus), Json::Num(col as f64), Json::Num(row as f64), Json::Num(1.0), Json::Num(1.0)]));
        out.push(call("attach", vec![Json::Str(plus), Json::Num((col + 1) as f64), Json::Num(row as f64), Json::Num(1.0), Json::Num(1.0)]));
        row += 1;
        if (row as f64) >= rows {
            col = 2;
            row = 0;
        }
    }
    out.push(call("show_all", vec![]));
    out
}

/// Port of `gmoccapy._arrange_jog_button`.
pub fn arrange_jog_button(
    axis_list: &[String], lathe_mode: bool, dro_count: i64, button_names: &[String],
) -> Vec<Json> {
    if lathe_mode { return Vec::new(); }
    if axis_list.len() > 5
        || !axis_list.iter().any(|a| a == "x")
        || !axis_list.iter().any(|a| a == "y")
        || !axis_list.iter().any(|a| a == "z")
    {
        return arrange_jog_button_by_axis(dro_count, button_names);
    }
    let mut out = Vec::new();
    let mut count = 0i64;
    for btn_name in button_names {
        let (col, row) = match btn_name.as_str() {
            "x+" => (2, 1),
            "x-" => (0, 1),
            "y+" => (1, 0),
            "y-" => (1, 2),
            "z+" => (3, 0),
            "z-" => (3, 2),
            _ => {
                let col = if count < 2 { 2 } else { 0 };
                let row = if btn_name.contains('+') { 0 } else { 2 };
                count += 1;
                (col, row)
            }
        };
        out.push(call("attach", vec![Json::Str(btn_name.clone()), Json::Num(col as f64), Json::Num(row as f64), Json::Num(1.0), Json::Num(1.0)]));
    }
    out.push(call("show_all", vec![]));
    out
}

/// Port of `gmoccapy._arrange_joint_button`.
pub fn arrange_joint_button(joints: i64) -> Vec<Json> {
    let mut out = Vec::new();
    let rows = if joints % 2 == 0 { joints / 2 } else { (joints + 1) / 2 } as f64;
    let mut col = 0i64;
    let mut row = 0i64;
    for joint in 0..joints {
        let minus = format!("{}-", joint);
        let plus = format!("{}+", joint);
        out.push(call("attach", vec![Json::Str(minus), Json::Num(col as f64), Json::Num(row as f64), Json::Num(1.0), Json::Num(1.0)]));
        out.push(call("attach", vec![Json::Str(plus), Json::Num((col + 1) as f64), Json::Num(row as f64), Json::Num(1.0), Json::Num(1.0)]));
        row += 1;
        if (row as f64) >= rows {
            col = 2;
            row = 0;
        }
    }
    out.push(call("show_all", vec![]));
    out
}

/// Port of `icon_theme_helper.find_valid_icon_themes`.
pub fn find_valid_icon_themes(search_paths: &[String]) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for base_dir in search_paths {
        if !Path::new(base_dir).exists() { continue; }
        let mut names: Vec<String> = match fs::read_dir(base_dir) {
            Ok(rd) => rd.filter_map(|e| e.ok())
                .filter_map(|e| e.file_name().into_string().ok())
                .collect(),
            Err(_) => continue,
        };
        names.sort();
        for theme_name in names {
            let theme_dir = if base_dir.ends_with('/') {
                format!("{}{}", base_dir, theme_name)
            } else {
                format!("{}/{}", base_dir, theme_name)
            };
            let index = if theme_dir.ends_with('/') {
                format!("{}index.theme", theme_dir)
            } else {
                format!("{}/index.theme", theme_dir)
            };
            if Path::new(&index).exists() {
                out.push((theme_dir, theme_name));
            }
        }
    }
    out
}

/// Port of `gmoccapy._get_RGBA_color`: calls the real `gdk_rgba_parse`.
/// Returns `[red, green, blue, alpha]` matching Gdk.RGBA() default (1,1,1,1)
/// when parsing fails, as PyGObject does.
pub fn rgba_parse(color_str: &str) -> [f64; 4] {
    let mut rgba = [1.0f64, 1.0, 1.0, 1.0];
    if let Some(gdk) = unsafe { Lib::open(&["libgdk-3.so.0", "libgdk-3.so"]) } {
        if let Some(c) = CString::new(color_str).ok() {
            type FnParse = unsafe extern "C" fn(*mut [f64; 4], *const c_char) -> i32;
            if let Some(parse) = unsafe { gdk.sym::<FnParse>("gdk_rgba_parse") } {
                unsafe { parse(&mut rgba, c.as_ptr()); }
            }
        }
    }
    rgba
}

/// JSON dispatcher for the C ABI.
pub fn call_layout(method: &str, args: &Json) -> Json {
    match method {
        "get_joint_from_joint_axis_dic" => {
            let dic = parse_dic(arg(args, "dic"));
            let double = str_list(arg(args, "double"));
            match get_joint_from_joint_axis_dic(&dic, &double, arg(args, "value").as_str().unwrap_or("")) {
                Some(v) => Json::Str(v),
                None => Json::Null,
            }
        }
        "get_jog_mode" => Json::Num(get_jog_mode(num(arg(args, "motion_mode"))) as f64),
        "get_joint_no_or_axis_index" => {
            let dic = parse_dic(arg(args, "dic"));
            let double = str_list(arg(args, "double"));
            let all_homed = matches!(arg(args, "all_homed"), Json::Bool(true));
            let mode = num(arg(args, "motion_mode"));
            match get_joint_no_or_axis_index(&dic, &double, all_homed, mode,
                                             arg(args, "button_name").as_str().unwrap_or("")) {
                Some(v) => v,
                None => Json::Null,
            }
        }
        "get_dro_order" => {
            Json::from_string_list(&get_dro_order(&str_list(arg(args, "keys"))))
        }
        "arrange_jog_button" => Json::Arr(arrange_jog_button(
            &str_list(arg(args, "axis_list")),
            matches!(arg(args, "lathe_mode"), Json::Bool(true)),
            num(arg(args, "dro_count")),
            &str_list(arg(args, "button_names")),
        )),
        "arrange_jog_button_by_axis" => Json::Arr(arrange_jog_button_by_axis(
            num(arg(args, "dro_count")), &str_list(arg(args, "button_names")),
        )),
        "arrange_joint_button" => Json::Arr(arrange_joint_button(num(arg(args, "joints")))),
        "rgba_color" => {
            let c = rgba_parse(arg(args, "color").as_str().unwrap_or(""));
            Json::Arr(c.iter().map(|v| Json::Num(*v)).collect())
        }
        "find_valid_icon_themes" => {
            let paths = str_list(arg(args, "paths"));
            Json::Arr(find_valid_icon_themes(&paths).into_iter()
                .map(|(d, n)| Json::Arr(vec![Json::Str(d), Json::Str(n)]))
                .collect())
        }
        _ => Json::Null,
    }
}

fn parse_dic(j: &Json) -> Vec<(String, String)> {
    match j {
        Json::Obj(items) => items.iter()
            .filter_map(|(k, v)| v.as_str().map(|s| (k.clone(), s.to_owned())))
            .collect(),
        _ => Vec::new(),
    }
}
