//! Verify Rust signal connections dispatch to Python business callbacks.

use gmoccapy_gtk::GtkApp;
use gtk::glib::prelude::*;
use std::path::PathBuf;

#[test]
fn signal_dispatches_to_python() {
    let r = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..");
    std::fs::create_dir_all(r.join("src/target/gtk-probe")).unwrap();
    std::env::set_var("HOME", r.join("src/target/gtk-probe"));
    std::env::set_var("GSETTINGS_BACKEND", "memory");
    std::env::set_var("GMOCCAPY_ROOT", &r);
    std::env::set_var("CONFIG_DIR", &r);
    std::env::set_var("LINUXCNC_TCL_DIR", &r);
    std::env::set_var("INI_FILE_NAME", r.join("configs/sim/gmoccapy/gmoccapy.ini"));
    let glade = r.join("src/emc/usr_intf/gmoccapy/gmoccapy.glade");
    let app = GtkApp::new(glade.to_str().unwrap()).expect("GtkApp::new");
    let marker = r.join("src/target/gtk-probe/dispatch_marker.txt");
    let _ = std::fs::remove_file(&marker);
    let code = format!(
        "import gmoccapy_gtk_bridge as b; \
         b.register('on_btn_zoom_in_clicked', lambda w, s: open({:?}, 'w').write(w + ':' + s))",
        marker.to_str().unwrap());
    app.py().run(&code).unwrap();
    app.object("btn_zoom_in").unwrap()
        .emit_by_name::<()>("clicked", &[]);
    let text = std::fs::read_to_string(&marker).expect("Python callback was not invoked");
    assert_eq!(text, "btn_zoom_in:clicked");
    let _ = std::fs::remove_file(&marker);
}
