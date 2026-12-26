// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
//! Kiseki sensor-only firmware for the STM32F042: one loop, no executor.
//! Links the image for the Katapult offset of the one part it supports.
//!
//! `cargo fw` does not know this chip yet: `F042_LINK` (`can`, the default,
//! or `usb`) picks the link, and the pins and the build hash are constants
//! in `src/`. An image built this way must not be flashed.

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-env-changed=F042_LINK");
    println!("cargo:rustc-check-cfg=cfg(link_can, link_usb)");
    let usb = std::env::var("F042_LINK").is_ok_and(|l| l == "usb");
    let link = if usb { "link_usb" } else { "link_can" };
    println!("cargo:rustc-cfg={link}");
    println!("cargo:rustc-link-search={}", env!("CARGO_MANIFEST_DIR"));
    println!("cargo:rustc-link-arg=-Tlink.x");
    println!("cargo:rustc-link-arg=--nmagic");
    // Identical functions once (the encoders have several).
    println!("cargo:rustc-link-arg=--icf=all");
}
