//! Diagnostic GTK3 Builder and signal checks. Production callbacks remain in Python.
pub mod glade;
pub mod python;

use std::ffi::{c_char, CString};
use std::rc::Rc;

use gtk::prelude::*;
use gtk::glib;

use glade::GladeInfo;
use python::PyRuntime;

pub struct GtkApp {
    pub info: GladeInfo,
    builder: gtk::Builder,
    py: Rc<PyRuntime>,
    _handlers: Vec<glib::SignalHandlerId>,
}

fn default_py_paths() -> Vec<String> {
    let mut paths = Vec::new();
    if let Ok(root) = std::env::var("GMOCCAPY_ROOT") {
        paths.push(format!("{}/lib/python", root));
        paths.push(format!("{}/src/emc/usr_intf", root));
    } else {
        paths.push("lib/python".to_owned());
        paths.push("src/emc/usr_intf".to_owned());
    }
    paths
}

fn report_json(info: &GladeInfo) -> String {
    let mut out = String::from("{\"objects\":[");
    for (i, (id, class)) in info.objects.iter().enumerate() {
        if i > 0 { out.push(','); }
        out.push_str(&format!("[{:?},{:?}]", id, class));
    }
    out.push_str("],\"signals\":[");
    for (i, (wid, signal, handler)) in info.signals.iter().enumerate() {
        if i > 0 { out.push(','); }
        out.push_str(&format!("[{:?},{:?},{:?}]", wid, signal, handler));
    }
    out.push_str("]}");
    out
}

impl GtkApp {
    pub fn py(&self) -> &PyRuntime { &self.py }

    pub fn object(&self, id: &str) -> Option<glib::Object> {
        self.builder.object(id)
    }

    /// Load the Glade file with Rust gtk-rs Builder and connect all declared
    /// signals to Python business callbacks. Does not run the main loop.
    pub fn new(glade_path: &str) -> Result<Self, String> {
        if gtk::init().is_err() {
            return Err("gtk::init failed (no display?)".to_owned());
        }
        let paths = default_py_paths();
        let path_refs: Vec<&str> = paths.iter().map(|s| s.as_str()).collect();
        let py = Rc::new(PyRuntime::init(&path_refs)?);
        let info = glade::parse_glade(&std::fs::read_to_string(glade_path)
            .map_err(|e| format!("read glade: {}", e))?);
        let builder = gtk::Builder::new();
        builder.add_from_file(glade_path).map_err(|e| e.to_string())?;
        for (id, _) in &info.objects {
            if builder.object::<glib::Object>(id).is_none() {
                return Err(format!("missing builder object {}", id));
            }
        }
        let mut handlers = Vec::new();
        for (widget_id, signal_name, handler_name) in &info.signals {
            let obj = match builder.object::<glib::Object>(widget_id) {
                Some(o) => o,
                None => return Err(format!("missing signal target {widget_id}")),
            };
            let py = Rc::clone(&py);
            let (w, s, h) = (widget_id.clone(), signal_name.clone(), handler_name.clone());
            let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                obj.connect_local(signal_name, false, move |_| {
                    unsafe { py.dispatch(&h, &w, &s); }
                    None
                })
            }));
            handlers.push(res.map_err(|_| format!("cannot connect {widget_id}.{signal_name}"))?);
        }
        Ok(GtkApp { info, builder, py, _handlers: handlers })
    }

    /// Headless validation report (object IDs, classes, signals) as JSON.
    pub fn check(glade_path: &str) -> Result<String, String> {
        let app = Self::new(glade_path)?;
        Ok(report_json(&app.info))
    }

}

#[no_mangle]
pub unsafe extern "C" fn gmoccapy_gtk_check(glade_path: *const c_char, out_json: *mut *mut c_char) -> i32 {
    if glade_path.is_null() || out_json.is_null() { return 1; }
    let path = match std::ffi::CStr::from_ptr(glade_path).to_str() {
        Ok(s) => s,
        Err(_) => return 1,
    };
    match GtkApp::check(path) {
        Ok(json) => {
            *out_json = CString::new(json).unwrap().into_raw();
            0
        }
        Err(_) => 1,
    }
}

#[no_mangle]
pub unsafe extern "C" fn gmoccapy_gtk_str_free(p: *mut c_char) {
    if !p.is_null() { drop(CString::from_raw(p)); }
}
