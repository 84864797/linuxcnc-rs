//! Differential test: Rust gtk-rs Builder must load the exact same object IDs,
//! classes and signals as PyGObject Gtk.Builder on gmoccapy.glade.

use gmoccapy_gtk::GtkApp;
use std::path::PathBuf;

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..")
}

fn extract_lists(json: &str) -> (Vec<(String, String)>, Vec<(String, String, String)>) {
    let v: serde_json::Value = serde_json::from_str(json).unwrap();
    let objects = v["objects"].as_array().unwrap().iter()
        .map(|a| (a[0].as_str().unwrap().to_owned(), a[1].as_str().unwrap().to_owned()))
        .collect();
    let signals = v["signals"].as_array().unwrap().iter()
        .map(|a| (a[0].as_str().unwrap().to_owned(), a[1].as_str().unwrap().to_owned(),
                  a[2].as_str().unwrap().to_owned()))
        .collect();
    (objects, signals)
}

#[test]
fn builder_matches_pygobject() {
    let r = root();
    std::fs::create_dir_all(r.join("src/target/gtk-probe")).unwrap();
    std::env::set_var("HOME", r.join("src/target/gtk-probe"));
    std::env::set_var("GSETTINGS_BACKEND", "memory");
    std::env::set_var("GMOCCAPY_ROOT", &r);
    std::env::set_var("CONFIG_DIR", &r);
    std::env::set_var("LINUXCNC_TCL_DIR", &r);
    std::env::set_var("INI_FILE_NAME", r.join("configs/sim/gmoccapy/gmoccapy.ini"));
    let glade = r.join("src/emc/usr_intf/gmoccapy/gmoccapy.glade");
    let rust_json = GtkApp::check(glade.to_str().unwrap()).expect("Rust Builder check");
    let golden = std::fs::read_to_string(
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/reference_builder.json")).unwrap();
    let (rust_objects, rust_signals) = extract_lists(&rust_json);
    let (py_objects, py_signals) = extract_lists(&golden);
    assert_eq!(rust_objects, py_objects, "object ID/class list mismatch");
    assert_eq!(rust_signals, py_signals, "signal list mismatch");
    assert_eq!(rust_objects.len(), 613);
    assert_eq!(rust_signals.len(), 181);
}
