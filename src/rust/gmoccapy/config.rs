//! Exact Rust port of `src/emc/usr_intf/gmoccapy/getiniinfo.py::GetIniInfo`.
//! Results are returned as JSON so heterogeneous Python return types
//! (bool / int / float / list / dict / tuple / None / False) are preserved.
#![allow(non_snake_case)]

use std::env;
use std::fs;

use crate::ini::Ini;
use crate::json::Json;

#[derive(Clone, Debug, PartialEq)]
pub enum ConfigError {
    Exit,
    ValueError,
    AttributeError,
    IndexError,
    TypeError,
}

impl ConfigError {
    pub fn tag(&self) -> &'static str {
        match self {
            ConfigError::Exit => "EXIT",
            ConfigError::ValueError => "ERR:ValueError",
            ConfigError::AttributeError => "ERR:AttributeError",
            ConfigError::IndexError => "ERR:IndexError",
            ConfigError::TypeError => "ERR:TypeError",
        }
    }
}

pub type CResult = Result<Json, ConfigError>;

fn jstr(s: &str) -> Json { Json::Str(s.to_owned()) }
fn jlist(v: &[String]) -> Json { Json::from_string_list(v) }
fn jbool(v: bool) -> Json { Json::Bool(v) }
fn jnum(v: f64) -> Json { Json::Num(v) }

pub(crate) fn py_int(s: &str) -> Option<i64> {
    let t = s.trim();
    let (neg, rest) = if let Some(r) = t.strip_prefix('-') { (true, r) }
        else if let Some(r) = t.strip_prefix('+') { (false, r) } else { (false, t) };
    let digits: String = rest.chars().filter(|c| *c != '_').collect();
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) { return None; }
    let n: i64 = digits.parse().ok()?;
    Some(if neg { -n } else { n })
}

pub(crate) fn py_float(s: &str) -> Option<f64> {
    let t = s.trim();
    if t.eq_ignore_ascii_case("inf") || t.eq_ignore_ascii_case("+inf") { return Some(f64::INFINITY); }
    if t.eq_ignore_ascii_case("-inf") { return Some(f64::NEG_INFINITY); }
    if t.eq_ignore_ascii_case("nan") { return Some(f64::NAN); }
    let clean: String = t.chars().filter(|c| *c != '_').collect();
    clean.parse::<f64>().ok()
}

fn expanduser(path: &str) -> String {
    if path == "~" || path.starts_with("~/") {
        match env::var("HOME") {
            Ok(home) => format!("{}{}", home, &path[1..]),
            Err(_) => path.to_owned(),
        }
    } else {
        path.to_owned()
    }
}

fn path_join(a: &str, b: &str) -> String {
    if a.is_empty() { return b.to_owned(); }
    if a.ends_with('/') { format!("{}{}", a, b) } else { format!("{}/{}", a, b) }
}

fn exists(path: &str) -> bool { fs::metadata(path).is_ok() }
fn is_file(path: &str) -> bool { fs::metadata(path).map(|m| m.is_file()).unwrap_or(false) }

pub struct GetIniInfo {
    ini: Ini,
    configpath: String,
}

impl GetIniInfo {
    pub fn new(ini_path: &str, config_dir: &str) -> Option<Self> {
        let ini = Ini::open(ini_path)?;
        Some(GetIniInfo { ini, configpath: config_dir.to_owned() })
    }

    fn find(&self, section: &str, tag: &str) -> Result<String, ConfigError> {
        self.ini.find(section, tag).ok_or(ConfigError::AttributeError)
    }

    fn find_or_empty(&self, section: &str, tag: &str) -> String {
        self.ini.find(section, tag).unwrap_or_default()
    }

    fn truthy(&self, section: &str, tag: &str) -> bool {
        let temp = self.find_or_empty(section, tag);
        !temp.is_empty() && temp != "0"
    }

    fn get_float_default(&self, section: &str, tag: &str, default: f64) -> CResult {
        let temp = self.find_or_empty(section, tag);
        if temp.is_empty() { return Ok(jnum(default)); }
        match py_float(&temp) {
            Some(v) => Ok(jnum(v)),
            None => Err(ConfigError::ValueError),
        }
    }

    pub fn call(&self, method: &str) -> CResult {
        match method {
            "get_cycle_time" => self.get_cycle_time(),
            "get_postgui_halfile" => self.get_postgui_halfile(),
            "get_preference_file_path" => self.get_preference_file_path(),
            "get_coordinates" => self.get_coordinates(),
            "get_joints" => self.get_joints(),
            "get_axis_list" => self.get_axis_list(),
            "get_joint_axis_relation" => self.get_joint_axis_relation(),
            "get_trivial_kinematics" => self.get_trivial_kinematics(),
            "get_no_force_homing" => self.get_no_force_homing(),
            "get_position_feedback_actual" => self.get_position_feedback_actual(),
            "get_lathe" => self.get_lathe(),
            "get_backtool_lathe" => self.get_backtool_lathe(),
            "get_lathe_wear_offsets" => self.get_lathe_wear_offsets(),
            "get_jog_vel" => self.get_jog_vel(),
            "get_max_jog_vel" => self.get_max_jog_vel(),
            "get_default_ang_jog_vel" => self.get_default_ang_jog_vel(),
            "get_max_ang_jog_vel" => self.get_max_ang_jog_vel(),
            "get_min_ang_jog_vel" => self.get_min_ang_jog_vel(),
            "get_default_spindle_speed" => self.get_default_spindle_speed(),
            "get_max_spindle_override" => self.get_max_spindle_override(),
            "get_min_spindle_override" => self.get_min_spindle_override(),
            "get_max_feed_override" => self.get_max_feed_override(),
            "get_embedded_tabs" => self.get_embedded_tabs(),
            "get_parameter_file" => self.get_parameter_file(),
            "get_program_prefix" => self.get_program_prefix(),
            "get_file_ext" => self.get_file_ext(),
            "get_increments" => self.get_increments(),
            "get_toolfile" => self.get_toolfile(),
            "get_tool_sensor_data" => self.get_tool_sensor_data(),
            "get_macros" => self.get_macros(),
            "get_subroutine_paths" => self.get_subroutine_paths(),
            "get_axis_2_min_limit" => self.get_axis_2_min_limit(),
            "get_RS274_start_code" => self.get_RS274_start_code(),
            "get_user_messages" => self.get_user_messages(),
            "get_machine_units" => self.get_machine_units(),
            "get_user_command_file" => self.get_user_command_file(),
            "get_user_css_file" => self.get_user_css_file(),
            _ => Err(ConfigError::AttributeError),
        }
    }

    fn get_cycle_time(&self) -> CResult {
        let temp = self.find_or_empty("DISPLAY", "CYCLE_TIME");
        match py_int(&temp) {
            Some(v) => Ok(jnum(v as f64)),
            None => Ok(jnum(150.0)),
        }
    }

    fn get_postgui_halfile(&self) -> CResult {
        let v = self.ini.findall("HAL", "POSTGUI_HALFILE");
        if v.is_empty() { Ok(Json::Null) } else { Ok(jlist(&v)) }
    }

    fn get_preference_file_path(&self) -> CResult {
        let mut temp = self.find_or_empty("DISPLAY", "PREFERENCE_FILE_PATH");
        if temp.is_empty() {
            let machinename = self.find_or_empty("EMC", "MACHINE");
            if machinename.is_empty() {
                temp = path_join(&self.configpath, "gmoccapy.pref");
            } else {
                temp = path_join(&self.configpath, &format!("{}.pref", machinename.replace(' ', "_")));
            }
        }
        Ok(jstr(&temp))
    }

    fn get_coordinates(&self) -> CResult {
        let temp = self.find("TRAJ", "COORDINATES")?.replace(' ', "");
        if temp.is_empty() { Ok(jstr("xyz")) } else { Ok(jstr(&temp.to_lowercase())) }
    }

    fn get_joints(&self) -> CResult {
        let temp = self.find_or_empty("KINS", "JOINTS");
        if temp.is_empty() { return Ok(jnum(3.0)); }
        match py_int(&temp) {
            Some(v) => Ok(jnum(v as f64)),
            None => Err(ConfigError::ValueError),
        }
    }

    fn get_axis_list(&self) -> CResult {
        let coordinates = match self.get_coordinates()? {
            Json::Str(s) => s,
            _ => return Err(ConfigError::TypeError),
        };
        let mut axis_list: Vec<String> = Vec::new();
        for ch in coordinates.chars() {
            let s = ch.to_string();
            if !axis_list.contains(&s) { axis_list.push(s); }
        }
        if axis_list.len() > 9 { return Err(ConfigError::Exit); }
        Ok(jlist(&axis_list))
    }

    fn get_joint_axis_relation(&self) -> CResult {
        let temp: Vec<String> = self.find("KINS", "KINEMATICS")?
            .split_whitespace().map(|s| s.to_owned()).collect();
        let mut coordinates: Option<String> = None;
        for entry in &temp {
            if entry.to_lowercase().contains("coordinates") {
                coordinates = Some(entry.split('=').nth(1).unwrap_or("").to_lowercase());
            }
        }
        let coordinates = match coordinates {
            Some(c) => c,
            None => {
                // Python uses [TRAJ] COORDINATES lowercased with spaces removed.
                match self.get_coordinates()? {
                    Json::Str(s) => s,
                    _ => return Err(ConfigError::TypeError),
                }
            }
        };
        let mut double_axis_letter: Vec<String> = Vec::new();
        for ch in ['x', 'y', 'z', 'a', 'b', 'c', 'u', 'v', 'w'] {
            if coordinates.chars().filter(|&c| c == ch).count() > 1 {
                double_axis_letter.push(ch.to_string());
            }
        }
        let joints = match self.get_joints()? { Json::Num(v) => v as i64, _ => 0 };
        let mut dic: Vec<(String, String)> = Vec::new();
        if joints == coordinates.chars().count() as i64 {
            let mut prev = String::new();
            let mut count = 0i64;
            for (joint, axisletter) in coordinates.chars().enumerate() {
                let mut name = axisletter.to_string();
                if double_axis_letter.contains(&name) {
                    if name != prev {
                        count = 0;
                        prev = name.clone();
                    }
                    name = format!("{}{}", name, count);
                    count += 1;
                }
                dic.push((joint.to_string(), name));
            }
        } else {
            for (joint, axisletter) in ['x', 'y', 'z', 'a', 'b', 'c', 'u', 'v', 'w'].iter().enumerate() {
                if coordinates.contains(*axisletter) {
                    dic.push((joint.to_string(), axisletter.to_string()));
                }
            }
        }
        let obj = Json::Obj(dic.into_iter().map(|(k, v)| (k, jstr(&v))).collect());
        Ok(Json::Arr(vec![obj, jlist(&double_axis_letter)]))
    }

    fn get_trivial_kinematics(&self) -> CResult {
        let temp: Vec<String> = self.find("KINS", "KINEMATICS")?
            .split_whitespace().map(|s| s.to_owned()).collect();
        if temp.is_empty() { return Err(ConfigError::IndexError); }
        if temp[0].to_lowercase() == "trivkins" {
            for element in &temp {
                if element.to_uppercase().contains("BOTH") { return Ok(jbool(false)); }
            }
            Ok(jbool(true))
        } else {
            Ok(jbool(false))
        }
    }

    fn get_no_force_homing(&self) -> CResult { Ok(jbool(self.truthy("TRAJ", "NO_FORCE_HOMING"))) }
    fn get_position_feedback_actual(&self) -> CResult {
        let temp = self.find_or_empty("DISPLAY", "POSITION_FEEDBACK");
        if temp.is_empty() || temp == "0" { return Ok(jbool(true)); }
        Ok(jbool(temp.to_lowercase() == "actual"))
    }
    fn get_lathe(&self) -> CResult { Ok(jbool(self.truthy("DISPLAY", "LATHE"))) }
    fn get_backtool_lathe(&self) -> CResult { Ok(jbool(self.truthy("DISPLAY", "BACK_TOOL_LATHE"))) }
    fn get_lathe_wear_offsets(&self) -> CResult { Ok(jbool(self.truthy("DISPLAY", "LATHE_WEAR_OFFSETS"))) }

    fn get_jog_vel(&self) -> CResult {
        let mut temp = self.find_or_empty("TRAJ", "DEFAULT_LINEAR_VELOCITY");
        if temp.is_empty() {
            let mx = self.find_or_empty("TRAJ", "MAX_LINEAR_VELOCITY");
            if !mx.is_empty() {
                let v = py_float(&mx).ok_or(ConfigError::ValueError)?;
                temp = format!("{}", v / 2.0);
            } else {
                temp = "3.0".to_owned();
            }
        }
        let v = py_float(&temp).ok_or(ConfigError::ValueError)?;
        Ok(jnum(v * 60.0))
    }

    fn get_max_jog_vel(&self) -> CResult {
        let temp = self.find_or_empty("TRAJ", "MAX_LINEAR_VELOCITY");
        let v = if temp.is_empty() { 10.0 } else { py_float(&temp).ok_or(ConfigError::ValueError)? };
        Ok(jnum(v * 60.0))
    }

    fn get_default_ang_jog_vel(&self) -> CResult { self.get_float_default("DISPLAY", "DEFAULT_ANGULAR_VELOCITY", 360.0) }
    fn get_max_ang_jog_vel(&self) -> CResult { self.get_float_default("DISPLAY", "MAX_ANGULAR_VELOCITY", 3600.0) }
    fn get_min_ang_jog_vel(&self) -> CResult { self.get_float_default("DISPLAY", "MIN_ANGULAR_VELOCITY", 0.1) }
    fn get_default_spindle_speed(&self) -> CResult { self.get_float_default("DISPLAY", "DEFAULT_SPINDLE_SPEED", 300.0) }
    fn get_max_spindle_override(&self) -> CResult { self.get_float_default("DISPLAY", "MAX_SPINDLE_OVERRIDE", 1.0) }
    fn get_min_spindle_override(&self) -> CResult { self.get_float_default("DISPLAY", "MIN_SPINDLE_OVERRIDE", 0.1) }
    fn get_max_feed_override(&self) -> CResult { self.get_float_default("DISPLAY", "MAX_FEED_OVERRIDE", 1.0) }

    fn get_embedded_tabs(&self) -> CResult {
        let tab_names = self.ini.findall("DISPLAY", "EMBED_TAB_NAME");
        let mut tab_location = self.ini.findall("DISPLAY", "EMBED_TAB_LOCATION");
        let tab_cmd = self.ini.findall("DISPLAY", "EMBED_TAB_COMMAND");
        if tab_names.len() != tab_cmd.len() {
            return Ok(Json::Arr(vec![jbool(false), jbool(false), jbool(false)]));
        }
        if tab_location.len() != tab_names.len() {
            for num in 0..tab_names.len() {
                match tab_location.get(num) {
                    Some(s) => { if !s.is_empty() { continue; } }
                    None => tab_location.push("notebook_mode".to_owned()),
                }
            }
        }
        Ok(Json::Arr(vec![jlist(&tab_names), jlist(&tab_location), jlist(&tab_cmd)]))
    }

    fn get_parameter_file(&self) -> CResult {
        let temp = self.find_or_empty("RS274NGC", "PARAMETER_FILE");
        if temp.is_empty() { Ok(jbool(false)) } else { Ok(jstr(&temp)) }
    }

    fn get_program_prefix(&self) -> CResult {
        let mut default_path = self.find_or_empty("DISPLAY", "PROGRAM_PREFIX");
        if default_path.is_empty() {
            default_path = "~/linuxcnc/nc_files/".to_owned();
            let expanded = expanduser(&default_path);
            if !exists(&expanded) {
                default_path = expanduser("~/");
            }
        }
        Ok(jstr(&default_path))
    }

    fn get_file_ext(&self) -> CResult {
        let file_ext = self.ini.findall("FILTER", "PROGRAM_EXTENSION");
        if file_ext.is_empty() { return Ok(jlist(&["*.ngc".to_owned()])); }
        let mut ext_list = vec!["*.ngc".to_owned()];
        for data in file_ext {
            for extension in data.split(',') {
                let ext: Vec<&str> = extension.split_whitespace().collect();
                if let Some(first) = ext.first() {
                    ext_list.push(first.replace('.', "*."));
                }
            }
        }
        Ok(jlist(&ext_list))
    }

    fn get_increments(&self) -> CResult {
        let increments = self.find_or_empty("DISPLAY", "INCREMENTS");
        let mut list: Vec<String> = Vec::new();
        if !increments.is_empty() {
            if increments.contains(',') {
                for i in increments.split(',') { list.push(i.trim().to_owned()); }
            } else {
                list = increments.split_whitespace().map(|s| s.to_owned()).collect();
            }
            let mut out = vec![Json::Num(0.0)];
            out.extend(list.into_iter().map(Json::Str));
            return Ok(Json::Arr(out));
        } else {
            let mut out = vec![Json::Num(0.0)];
            out.extend(["1.000", "0.100", "0.010", "0.001"].iter().map(|s| Json::Str((*s).to_owned())));
            return Ok(Json::Arr(out));
        }
    }

    fn get_toolfile(&self) -> CResult {
        let temp = self.find_or_empty("EMCIO", "TOOL_TABLE");
        if temp.is_empty() { Ok(jbool(false)) } else { Ok(jstr(&temp)) }
    }

    fn get_tool_sensor_data(&self) -> CResult {
        let x = self.ini.find("TOOLSENSOR", "X");
        let y = self.ini.find("TOOLSENSOR", "Y");
        let z = self.ini.find("TOOLSENSOR", "Z");
        let m = self.ini.find("TOOLSENSOR", "MAXPROBE");
        Ok(Json::Arr(vec![opt_str(&x), opt_str(&y), opt_str(&z), opt_str(&m)]))
    }

    fn get_macros(&self) -> CResult {
        let macros = self.ini.findall("MACROS", "MACRO");
        if macros.is_empty() { return Ok(jbool(false)); }
        let paths = match self.get_subroutine_paths()? {
            Json::Str(s) => s,
            _ => return Ok(jbool(false)),
        };
        let mut checked = Vec::new();
        for mac in macros {
            let name = mac.split_whitespace().next().unwrap_or("");
            let mut found = false;
            for path in paths.split(':') {
                let file = format!("{}/{}.ngc", path, name);
                if is_file(&file) {
                    checked.push(mac.clone());
                    found = true;
                    break;
                }
            }
            let _ = found;
        }
        Ok(jlist(&checked))
    }

    fn get_subroutine_paths(&self) -> CResult {
        let mut subroutines_paths = self.find_or_empty("RS274NGC", "SUBROUTINE_PATH");
        if subroutines_paths.is_empty() {
            subroutines_paths = match self.get_program_prefix()? {
                Json::Str(s) => s,
                _ => String::new(),
            };
        }
        if subroutines_paths.is_empty() { Ok(jbool(false)) } else { Ok(jstr(&subroutines_paths)) }
    }

    fn get_axis_2_min_limit(&self) -> CResult {
        let temp = self.find_or_empty("AXIS_2", "MIN_LIMIT");
        if temp.is_empty() { return Ok(jbool(false)); }
        match py_float(&temp) {
            Some(v) => Ok(jnum(v)),
            None => Err(ConfigError::ValueError),
        }
    }

    fn get_RS274_start_code(&self) -> CResult {
        Ok(jstr(&self.find_or_empty("RS274NGC", "RS274NGC_STARTUP_CODE")))
    }

    fn get_user_messages(&self) -> CResult {
        let text = self.ini.findall("DISPLAY", "MESSAGE_TEXT");
        let typ = self.ini.findall("DISPLAY", "MESSAGE_TYPE");
        let pin = self.ini.findall("DISPLAY", "MESSAGE_PINNAME");
        if text.len() != typ.len() || text.len() != pin.len() { return Ok(Json::Null); }
        for p in &pin {
            if p.contains(' ') { return Ok(Json::Null); }
        }
        let rows: Vec<Json> = text.iter().zip(typ.iter()).zip(pin.iter())
            .map(|((t, y), p)| Json::Arr(vec![jstr(t), jstr(y), jstr(p)]))
            .collect();
        Ok(Json::Arr(rows))
    }

    fn get_machine_units(&self) -> CResult {
        let units = self.find_or_empty("TRAJ", "LINEAR_UNITS");
        if units == "mm" || units == "cm" || units == "inch" { Ok(jstr(&units)) }
        else { Ok(Json::Null) }
    }

    fn get_user_command_file(&self) -> CResult { Ok(opt_str(&self.ini.find("DISPLAY", "USER_COMMAND_FILE"))) }
    fn get_user_css_file(&self) -> CResult { Ok(opt_str(&self.ini.find("DISPLAY", "USER_CSS_FILE"))) }
}

fn opt_str(v: &Option<String>) -> Json {
    match v { Some(s) => jstr(s), None => Json::Null }
}
