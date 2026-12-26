//! Differential equivalence tests against the unmodified Python GMOCCAPY
//! `GetIniInfo` (300 real sample INIs x 37 methods) and `preferences.py`.

use gmoccapy::config::GetIniInfo;
use gmoccapy::json::Json;
use std::path::PathBuf;

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..")
}

fn eq(a: &Json, b: &Json) -> bool {
    match (a, b) {
        (Json::Null, Json::Null) => true,
        (Json::Bool(x), Json::Bool(y)) => x == y,
        (Json::Num(x), Json::Num(y)) => (x - y).abs() <= 1e-12,
        (Json::Str(x), Json::Str(y)) => x == y,
        (Json::Arr(x), Json::Arr(y)) => x.len() == y.len() && x.iter().zip(y).all(|(p, q)| eq(p, q)),
        (Json::Obj(x), Json::Obj(y)) => {
            x.len() == y.len()
                && x.iter().all(|(k, v)| {
                    y.iter().find(|(k2, _)| k == k2).map(|(_, v2)| eq(v, v2)).unwrap_or(false)
                })
        }
        _ => false,
    }
}

#[test]
fn getiniinfo_matches_python_on_all_configs() {
    let text = std::fs::read_to_string(
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/reference_gmoccapy.json"),
    ).expect("reference_gmoccapy.json");
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..").canonicalize().unwrap();
    let quoted = Json::from_str(repo.to_str().unwrap()).to_string();
    let text = text.replace("@ROOT@", &quoted[1..quoted.len()-1]);
    let reference = Json::parse(&text).expect("valid JSON");
    let obj = match reference { Json::Obj(o) => o, _ => panic!() };
    let mut checked = 0usize;
    for (rel, expected) in &obj {
        let ini_path = std::fs::canonicalize(root().join(rel)).unwrap();
        let config_dir = ini_path.parent().unwrap().to_str().unwrap();
        let expected = match expected { Json::Obj(o) => o, _ => panic!() };
        let init_expected = expected.iter().find(|(k, _)| k == "__init__").map(|(_, v)| v);
        let g = GetIniInfo::new(ini_path.to_str().unwrap(), config_dir);
        if let Some(exp) = init_expected {
            // Python's GetIniInfo.__init__ does sys.exit() only when ini() fails.
            if exp.as_str() == Some("EXIT") {
                assert!(g.is_none(), "{}: expected init exit", rel);
            }
            continue;
        }
        let g = g.unwrap_or_else(|| panic!("{}: Rust failed to open INI", rel));
        for (method, want) in expected {
            let got = match g.call(method) {
                Ok(v) => v,
                Err(e) => Json::Str(e.tag().to_owned()),
            };
            assert!(
                eq(&got, want),
                "{} / {}: rust={} python={}",
                rel, method, got.to_string(), want.to_string()
            );
            checked += 1;
        }
    }
    assert!(checked > 10000, "expected >10000 comparisons, got {}", checked);
}
