// SPDX-License-Identifier: GPL-2.0-only
//! On-demand native comparison against the original C, extracted by the harness.
//! Normal `cargo test` does not build or embed the oracle.
use std::{env, path::PathBuf};

#[test]
fn rust_matches_baseline_c_for_geometry_and_mapping() {
    let Some(oracle) = env::var_os("LINUXCNC_TRT_ORACLE") else {
        eprintln!("NOT RUN: set LINUXCNC_TRT_ORACLE to the externally built verifier");
        return;
    };
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let root = manifest.ancestors().nth(3).expect("source root");
    let status = std::process::Command::new(oracle)
        .arg(root)
        .current_dir(root)
        .status()
        .expect("execute independent C/Rust comparison");
    assert!(status.success(), "C reference comparison failed: {status}");
}
