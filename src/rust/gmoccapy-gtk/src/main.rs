//! `gmoccapy-rs`: Rust GTK3 main-loop entry point for GMOCCAPY.

use gmoccapy_gtk::GtkApp;

fn resolve_glade() -> String {
    if let Ok(p) = std::env::var("GMOCCAPY_GLADE") {
        return p;
    }
    for candidate in [
        "src/emc/usr_intf/gmoccapy/gmoccapy.glade",
        "/opt/linuxcnc-rs/share/gmoccapy/gmoccapy.glade",
        "share/gmoccapy/gmoccapy.glade",
    ] {
        if std::path::Path::new(candidate).exists() {
            return candidate.to_owned();
        }
    }
    "gmoccapy.glade".to_owned()
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let glade = resolve_glade();
    let check_only = args.iter().any(|a| a == "--check");
    if !check_only {
        eprintln!("Only --check is supported. Start gmoccapy for machine controls.");
        std::process::exit(2);
    }
    let app = match GtkApp::new(&glade) {
        Ok(app) => app,
        Err(e) => {
            eprintln!("gmoccapy-rs: {}", e);
            std::process::exit(1);
        }
    };
    println!("objects={} signals={}", app.info.objects.len(), app.info.signals.len());
}
