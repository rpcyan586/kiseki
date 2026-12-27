// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
//! Kiseki sensor-only firmware for the STM32F042: generates `board.rs` from
//! the options file `cargo fw` writes (`KISEKI_FW_BUILD_OPTIONS`) and the
//! board file it names. What the image takes from them, and what it
//! refuses, is `kiseki_fw_support::f042`.

use kiseki_board::Board;
use kiseki_board::build_options::{
    BuildOptions, OptionKey, device_choices, device_id_spec, extra_features,
};
use kiseki_board::build_target::{ChipFamily, chip_features};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

/// Flash size budget, percent of the 24 KiB window: the link fails above it.
/// Most of the window, as the image is small and the chip has no more.
const SIZE_BUDGET_PCT: u32 = 96;

fn fail(msg: impl AsRef<str>) -> ! {
    eprintln!("\nerror: {}\n", msg.as_ref());
    std::process::exit(1);
}

fn main() {
    let opts = BuildOptions::from_process_env().unwrap_or_else(|e| fail(e.to_string()));
    let manifest = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap_or_default());
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-env-changed=DEFMT_LOG");
    for l in opts.rerun_lines() {
        println!("{l}");
    }
    let repo = manifest.join("../..");
    let path = match opts.raw(OptionKey::Board) {
        Some(p) if Path::new(p).is_absolute() => PathBuf::from(p),
        Some(p) if !p.contains('/') && !p.ends_with(".kdl") => {
            repo.join("configs/boards").join(format!("{p}.board.kdl"))
        }
        Some(p) => repo.join(p),
        None => fail("the options file has no `board`: use `cargo fw build` (fw/README.md)"),
    };
    if let Some(dir) = path.parent() {
        println!("cargo:rerun-if-changed={}", dir.display());
    }
    let board =
        Board::load(&path).unwrap_or_else(|e| fail(format!("board file {}:\n{e}", path.display())));
    if board.info.simulated || board.info.placeholder.is_some() {
        fail(format!(
            "board {}: simulated or with placeholders",
            board.id
        ));
    }
    let choices = device_choices(&opts).unwrap_or_else(|e| fail(e));
    let device = board
        .resolve(&choices)
        .unwrap_or_else(|e| fail(format!("board {}: {e}", board.id)));
    if ChipFamily::of_chip(&device.mcu.chip) != Some(ChipFamily::F0) {
        fail(format!("board {}: not an STM32F042", board.id));
    }
    let t = kiseki_fw_support::f042::f042(&device, &opts)
        .unwrap_or_else(|e| fail(format!("board {}: {e}", board.id)));

    println!("cargo:rustc-check-cfg=cfg(link_can, link_usb, accelerometer)");
    println!(
        "cargo:rustc-cfg={}",
        if t.can { "link_can" } else { "link_usb" }
    );

    if t.accel_cs.is_some() {
        println!("cargo:rustc-cfg=accelerometer");
    }

    // The hash `cargo fw` and the host compute.
    let chip: Vec<&str> = chip_features("kiseki-fw-f042").collect();
    let hash = opts
        .with_resolved_log(device.mcu.window_kib())
        .unwrap_or_else(|e| fail(e))
        .image_build_hash(
            device.build_hash(),
            &extra_features(std::env::vars(), &chip),
        );
    let (id, suffix) = match device_id_spec(&opts).unwrap_or_else(|e| fail(e)) {
        Some((id, s)) => (Some(id), s),
        None => (None, false),
    };
    let mut rs = t.source();
    let _ = write!(
        rs,
        "/// Device build hash, reported in identify.\npub const BOARD_HASH: u64 = {hash:#018x};\n\
         /// `device-id`; `None`: derived from the chip's unique id.\npub const DEVICE_ID_OVERRIDE: Option<&str> = {id:?};\n\
         /// `DEVICE_ID_OVERRIDE` is a prefix, the chip's suffix follows.\npub const DEVICE_ID_CHIP_SUFFIX: bool = {suffix};\n"
    );
    let out = PathBuf::from(std::env::var("OUT_DIR").unwrap_or_default());
    let write = |name: &str, text: String| {
        std::fs::write(out.join(name), text).unwrap_or_else(|e| fail(e.to_string()));
    };
    write("board.rs", rs);
    let budget = device.mcu.window_kib() * 1024 * SIZE_BUDGET_PCT / 100;
    write(
        "size_budget.x",
        format!(
            "ASSERT(__sidata + (__edata - __sdata) - ORIGIN(FLASH) <= {budget}, \
             \"kiseki-fw-f042 image above its {budget}-byte budget (fw/README.md, Size budget)\");\n"
        ),
    );
    println!("cargo:rustc-link-search={}", manifest.display());
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rustc-link-arg=-Tlink.x");
    println!("cargo:rustc-link-arg=-Tsize_budget.x");
    println!("cargo:rustc-link-arg=--nmagic");
    // Identical functions once (the encoders have several).
    println!("cargo:rustc-link-arg=--icf=all");
}
