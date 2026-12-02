//! Hands the board's spec (`BOARDSPEC_BOARD` in `BOARDSPEC_DIR`, as edeploy
//! sets them) to the firmware: a `spec_*` cfg flag and a `SPEC_*` variable per
//! fact (`src/board.rs` reads them), and the memory map. Also links in
//! cortex-m-rt's, defmt's and embedded-test's linker scripts.

use boardspec::build;

/// The BMP groups a spec can have, one per model.
const MODELS: [&str; 4] = ["bmp180", "bmp280", "bmp390", "bmp581"];

fn main() {
    let spec = build::emit().unwrap_or_else(|e| build::fail(&e));
    build::memory_x(&spec).unwrap_or_else(|e| build::fail(&e));
    one_twim(&spec);

    // embedded-test's macros name it.
    println!("cargo::rustc-check-cfg=cfg(rust_analyzer)");
    println!("cargo::rerun-if-changed=build.rs");
    println!("cargo::rustc-link-arg-bins=--nmagic");
    println!("cargo::rustc-link-arg-bins=-Tlink.x");
    println!("cargo::rustc-link-arg-bins=-Tdefmt.x");
    println!("cargo::rustc-link-arg-bins=-Tembedded-test.x");
}

/// Fail the build unless every BMP group names the same TWIM: the firmware
/// binds one interrupt handler, and drives one sensor's bus at a time.
fn one_twim(spec: &boardspec::Spec) {
    let mut twims = MODELS.iter().filter_map(|model| {
        let instance = spec.try_get(&format!("{model}.instance"))?;
        let irq = spec.try_get(&format!("{model}.irq"))?;
        Some((*model, instance, irq))
    });
    let Some(first) = twims.next() else { return };
    for other in twims {
        if (other.1, other.2) != (first.1, first.2) {
            build::fail(&format!(
                "{}: {} is on {}/{} but {} on {}/{}; the test firmware needs every BMP group on one TWIM",
                spec.name(),
                first.0,
                first.1,
                first.2,
                other.0,
                other.1,
                other.2
            ));
        }
    }
}
