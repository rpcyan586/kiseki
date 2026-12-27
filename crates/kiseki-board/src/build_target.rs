// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The chip -> firmware build table: which crate, Rust target, chip
//! feature and profile build the image for a board file's `mcu`.
//!
//! One table, read by every firmware `build.rs` (and by the firmware build
//! tool), so a build script and the tool
//! cannot disagree. The table is data only: per-family code generation
//! (RAM, ports, reserved timers) stays in `kiseki-fw-support`.

/// A chip family with its own firmware code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChipFamily {
    /// STM32G0B1 (Cortex-M0+): `kiseki-fw-stm32`.
    G0,
    /// STM32H723, STM32H743 and STM32H750 (Cortex-M7): `kiseki-fw-stm32`.
    H7,
    /// STM32F103 (Cortex-M3): `kiseki-fw-stm32`.
    F1,
    /// STM32F407, STM32F446, STM32F429 and the GigaDevice GD32F425, an
    /// STM32F407 clone (Cortex-M4F): `kiseki-fw-stm32`.
    F4,
    /// STM32F042 (Cortex-M0, 32 KiB of flash): `kiseki-fw-f042`, a
    /// sensor-only image (one eddy probe, one accelerometer, one link).
    F0,
    /// RP2040 (dual Cortex-M0+): `kiseki-fw-rp`.
    Rp2040,
}

impl ChipFamily {
    /// The family of a board file `mcu` chip name (`"STM32G0B1RE"`), by
    /// prefix and ignoring case; any package of a family counts.
    pub fn of_chip(chip: &str) -> Option<ChipFamily> {
        let c = chip.to_ascii_uppercase();
        if c.starts_with("STM32G0B1") {
            Some(ChipFamily::G0)
        } else if ["STM32H723", "STM32H743", "STM32H750"]
            .iter()
            .any(|p| c.starts_with(p))
        {
            Some(ChipFamily::H7)
        } else if c.starts_with("STM32F103") {
            Some(ChipFamily::F1)
        } else if ["STM32F407", "STM32F446", "STM32F429", "GD32F425"]
            .iter()
            .any(|p| c.starts_with(p))
        {
            Some(ChipFamily::F4)
        } else if c.starts_with("STM32F042") {
            Some(ChipFamily::F0)
        } else if c == "RP2040" {
            Some(ChipFamily::Rp2040)
        } else {
            None
        }
    }

    /// Segment queue depth per motor of this family's motor images, as the
    /// firmware sets it (`QUEUE_DEPTH` in `fw/kiseki-fw-stm32/src/motion.rs`
    /// and `fw/kiseki-fw-rp/src/motion.rs`): 64 on the F103 (20 KiB of
    /// RAM), else the most the wire allows (`kiseki_proto::MAX_QUEUE_DEPTH`,
    /// 127). The simulator advertises it for a board of the family. The
    /// sensor-only STM32F042 image drives no motor and reports the least a
    /// host accepts (`kiseki_fw_core::sensor_only`).
    pub fn segment_queue_depth(self) -> usize {
        match self {
            ChipFamily::F1 => 64,
            ChipFamily::F0 => 2,
            ChipFamily::G0 | ChipFamily::H7 | ChipFamily::F4 | ChipFamily::Rp2040 => {
                usize::from(kiseki_proto::MAX_QUEUE_DEPTH)
            }
        }
    }

    /// Short name (`cfg(chip_family = ...)` value for the STM32 families).
    pub fn name(self) -> &'static str {
        match self {
            ChipFamily::G0 => "g0",
            ChipFamily::H7 => "h7",
            ChipFamily::F1 => "f1",
            ChipFamily::F4 => "f4",
            ChipFamily::F0 => "f0",
            ChipFamily::Rp2040 => "rp2040",
        }
    }

    /// Address of the chip's 96-bit unique device ID in the debug port's
    /// memory map (what the firmware reports as its UID, in memory byte
    /// order), read by the flash step through the debug probe to check
    /// that the probe is wired to the board it checked. `None`: no
    /// memory-mapped UID (the RP2040's unique id is the external flash
    /// chip's, read by a flash command).
    ///
    /// STM32G0B1: RM0444 Rev 6, section 41.1 "Unique device ID register
    /// (96 bits)", p. 1368: base 0x1FFF 7590. STM32H723: RM0468 Rev 3,
    /// section 66.1 "Unique device ID register (96 bits)", p. 3315: base
    /// 0x1FF1 E800. STM32H743 and H750: RM0433 Rev 9, section 61.1 "Unique device
    /// ID register (96 bits)", p. 3276: the same base. STM32F103: RM0008
    /// Rev 21, section 30.2 "Unique device ID register (96 bits)", p. 1077:
    /// base 0x1FFF F7E8. STM32F4: base 0x1FFF 7A10 (stm32-metapac 21.0.0's
    /// `UID` for the STM32F407, F446 and F429); the GD32F425 the same
    /// (GD32F4xx User Manual Rev 2.8, section 1.6.2 "Unique device ID (96
    /// bits)", p. 52). STM32F042: base 0x1FFF F7AC (RM0091 Rev 10, "Unique
    /// device ID register (96 bits)").
    pub fn uid_address(self) -> Option<u32> {
        match self {
            ChipFamily::G0 => Some(0x1FFF_7590),
            ChipFamily::H7 => Some(0x1FF1_E800),
            ChipFamily::F1 => Some(0x1FFF_F7E8),
            ChipFamily::F4 => Some(0x1FFF_7A10),
            ChipFamily::F0 => Some(0x1FFF_F7AC),
            // The RP2040 has no unique id in its memory map (its firmware
            // reports the flash chip's, read by a flash command): no probe
            // read, so the flash step cannot check the identity.
            ChipFamily::Rp2040 => None,
        }
    }

    /// The firmware crate that builds the family.
    pub fn crate_name(self) -> &'static str {
        match self {
            ChipFamily::G0 | ChipFamily::H7 | ChipFamily::F1 | ChipFamily::F4 => "kiseki-fw-stm32",
            ChipFamily::F0 => "kiseki-fw-f042",
            ChipFamily::Rp2040 => "kiseki-fw-rp",
        }
    }

    /// Rust target the family builds for.
    pub fn target(self) -> &'static str {
        match self {
            ChipFamily::G0 | ChipFamily::F0 | ChipFamily::Rp2040 => "thumbv6m-none-eabi",
            ChipFamily::H7 | ChipFamily::F4 => "thumbv7em-none-eabihf",
            ChipFamily::F1 => "thumbv7m-none-eabi",
        }
    }
}

/// The H7 parts whose bridge facts were checked against their reference
/// manual: named here so a part added to [`ChipFamily::of_chip`] is not
/// accepted for a bridge until someone decides.
pub(crate) fn h7_bridge_part(chip: &str) -> bool {
    let c = chip.to_ascii_uppercase();
    ["STM32H723", "STM32H743", "STM32H750"]
        .iter()
        .any(|p| c.starts_with(p))
}

/// Why no firmware for `chip` (a board file `mcu`) can be the host's
/// USB-to-CAN bridge, or `None` when one
/// can. The one rule both sides read: the firmware build scripts
/// (`kiseki_fw_support::chip::can_bridge_refusal`, for `can-bridge`)
/// and the printer config's derivation of the build options (a `bridge`
/// node, so `ks-printer check` and `cargo fw` refuse what no image
/// can be built for).
///
/// The bridge firmware exists for the H7 parts the firmware builds, the
/// STM32H723, the STM32H743 and the STM32H750 (`kiseki-fw-stm32`
/// `can_bridge.rs`; RM0433 covers the last two); the STM32G0 is refused for now (no G0
/// board needs a bridge, and its FDCAN driver differs); the STM32F103
/// cannot run USB and CAN at once; an RP2040 image has one link.
pub fn can_bridge_refusal(chip: &str) -> Option<String> {
    match ChipFamily::of_chip(chip) {
        Some(ChipFamily::H7) if h7_bridge_part(chip) => None,
        Some(ChipFamily::H7) => Some(format!(
            "the USB-to-CAN bridge is built for the STM32H723, STM32H743 and STM32H750 only ({chip} is another H7 part; \
             its FDCAN and OTG facts are not checked)"
        )),
        Some(ChipFamily::G0) => Some(format!(
            "the USB-to-CAN bridge is built for the STM32H723, STM32H743 and STM32H750 only ({chip} is an STM32G0)"
        )),
        // A bridge is USB and CAN at once, which the F103 cannot run.
        Some(ChipFamily::F1) => usb_can_refusal(chip, true, true),
        Some(ChipFamily::F4) => Some(format!(
            "the USB-to-CAN bridge is built for the STM32H723, STM32H743 and STM32H750 only ({chip} is an STM32F4)"
        )),
        Some(ChipFamily::F0) => usb_can_refusal(chip, true, true),
        Some(ChipFamily::Rp2040) => {
            Some("the USB-to-CAN bridge is not built for the RP2040".to_string())
        }
        None => Some(format!("{chip} has no firmware with the USB-to-CAN bridge")),
    }
}

/// Why an image of `chip` cannot run a USB device and a CAN controller
/// together (`usb`, `can`: what the image would run), or `None` when it
/// can. The STM32F103's USB device and its bxCAN share one 512-byte packet
/// SRAM and cannot be used at the same time (RM0008 Rev 21, section 23.2
/// "USB main features", p. 622, and the note in section 24.2, p. 654), so
/// an F1 image carries one link, USB or CAN, and no USB-to-CAN bridge. The
/// one rule every layer reads: the printer config's derivation of the
/// build options ([`can_bridge_refusal`]), the firmware build script
/// (`link` with `can-bridge`), and the firmware's own
/// `compile_error!`.
pub fn usb_can_refusal(chip: &str, usb: bool, can: bool) -> Option<String> {
    if usb && can && ChipFamily::of_chip(chip) == Some(ChipFamily::F0) {
        return Some(format!(
            "{chip}: an STM32F042 image runs USB or CAN, never both: they share the pins PA11 and PA12 \
             (DocID025832 Rev 5, pin definitions); choose one link"
        ));
    }
    (usb && can && ChipFamily::of_chip(chip) == Some(ChipFamily::F1)).then(|| {
        format!(
            "{chip}: an STM32F103 image runs USB or CAN, never both: the USB device and the bxCAN share \
             one 512-byte packet SRAM and cannot be used at the same time (RM0008 Rev 21, section 23.2, \
             p. 622), so there is no USB link with a CAN bridge or a second CAN link on an F1; \
             choose one link"
        )
    })
}

/// How the Cargo profile follows from the resolved flash size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileRule {
    /// `release`.
    Release,
    /// `release-small` when the resolved flash is 128 KiB or less, else `release`.
    SmallAtMost128Kib,
    /// Always `release-small`.
    Small,
    /// Always `release-tiny`.
    Tiny,
}

impl ProfileRule {
    /// The Cargo profile for a resolved flash size.
    pub fn profile(self, flash_kib: u32) -> &'static str {
        match self {
            ProfileRule::Release => "release",
            ProfileRule::SmallAtMost128Kib if flash_kib <= 128 => "release-small",
            ProfileRule::SmallAtMost128Kib => "release",
            ProfileRule::Small => "release-small",
            ProfileRule::Tiny => "release-tiny",
        }
    }
}

/// One row of the table: a chip (exact part) and what builds it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BuildTarget {
    /// Board file `mcu` chip name, upper case.
    pub chip: &'static str,
    /// Its family.
    pub family: ChipFamily,
    /// Cargo chip feature of the firmware crate.
    pub feature: &'static str,
    /// Profile rule.
    pub profile: ProfileRule,
}

impl BuildTarget {
    /// The firmware crate.
    pub fn crate_name(&self) -> &'static str {
        self.family.crate_name()
    }

    /// The Rust target.
    pub fn target(&self) -> &'static str {
        self.family.target()
    }

    /// The crate's base chip feature (the first row of its crate:
    /// `stm32g0b1re`, `rp2040`).
    pub fn crate_base_feature(&self) -> &'static str {
        BUILD_TARGETS
            .iter()
            .find(|t| t.crate_name() == self.crate_name())
            .map_or(self.feature, |t| t.feature)
    }

    /// The chip feature `cargo fw` builds this part with: the crate's
    /// base feature whenever it fits ([`feature_fits`]: one die, only the
    /// package differs, so the EBB36's G0B1CB builds with `stm32g0b1re`),
    /// else the row's own. One feature per die keeps one image per die (an
    /// exact-part feature would change the code of the chip support).
    pub fn build_feature(&self) -> &'static str {
        let d = self.crate_base_feature();
        if feature_fits(d, self.chip) {
            d
        } else {
            self.feature
        }
    }
}

/// Every chip a firmware crate has a feature for.
pub const BUILD_TARGETS: &[BuildTarget] = &[
    BuildTarget {
        chip: "STM32G0B1RE",
        family: ChipFamily::G0,
        feature: "stm32g0b1re",
        profile: ProfileRule::SmallAtMost128Kib,
    },
    BuildTarget {
        chip: "STM32G0B1RC",
        family: ChipFamily::G0,
        feature: "stm32g0b1rc",
        profile: ProfileRule::SmallAtMost128Kib,
    },
    BuildTarget {
        chip: "STM32G0B1CB",
        family: ChipFamily::G0,
        feature: "stm32g0b1cb",
        profile: ProfileRule::Small,
    },
    BuildTarget {
        chip: "STM32H723ZE",
        family: ChipFamily::H7,
        feature: "stm32h723ze",
        profile: ProfileRule::Release,
    },
    // Sovol Zero main board. 128 KiB of flash by its datasheet; built as a
    // 1 MiB part (the board file's `flash-kib`, user decision 2026-12-08).
    // A `flash-kib 128` override gets the size profile, as build.rs expects
    // for any board of 128 KiB or less.
    BuildTarget {
        chip: "STM32H750VB",
        family: ChipFamily::H7,
        feature: "stm32h750vb",
        profile: ProfileRule::SmallAtMost128Kib,
    },
    // STM32H743VI (2 MiB flash, LQFP100): no board uses it; a build-check
    // fixture. The H750's die and code.
    BuildTarget {
        chip: "STM32H743VI",
        family: ChipFamily::H7,
        feature: "stm32h743vi",
        profile: ProfileRule::Release,
    },
    // STM32F103CB (128 KiB flash, 20 KiB RAM): the Sovol Zero toolhead,
    // an F103xB by its flash size register (hwtest 333, K-549; package not
    // read: the CB, LQFP48, has every pin its board file names). A
    // `flash-kib` of 128 or less gets the size profile, as build.rs
    // expects for any board of 128 KiB or less.
    BuildTarget {
        chip: "STM32F103CB",
        family: ChipFamily::F1,
        feature: "stm32f103cb",
        profile: ProfileRule::SmallAtMost128Kib,
    },
    // STM32F103RE (512 KiB flash, 64 KiB RAM, LQFP64): no board uses it;
    // the build-check fixture of the high-density die (K-905). Its own
    // embassy chip feature (more timers and interrupt lines, DMA2).
    BuildTarget {
        chip: "STM32F103RE",
        family: ChipFamily::F1,
        feature: "stm32f103re",
        profile: ProfileRule::SmallAtMost128Kib,
    },
    // STM32F103VE (512 KiB flash, 64 KiB RAM, LQFP100): the Sovol SV08
    // main board. The RE's die; its own embassy chip feature because the
    // LQFP100 bonds ports D and E in full (the RE's LQFP64 has PD0..PD2
    // only), which embassy's pin set follows.
    BuildTarget {
        chip: "STM32F103VE",
        family: ChipFamily::F1,
        feature: "stm32f103ve",
        profile: ProfileRule::SmallAtMost128Kib,
    },
    // The STM32F4 (`chip/f4.rs`): the Octopus V1.1 variants. Each its own
    // die and its own embassy chip feature.
    BuildTarget {
        chip: "STM32F407ZE",
        family: ChipFamily::F4,
        feature: "stm32f407ze",
        profile: ProfileRule::Release,
    },
    BuildTarget {
        chip: "STM32F446ZE",
        family: ChipFamily::F4,
        feature: "stm32f446ze",
        profile: ProfileRule::Release,
    },
    BuildTarget {
        chip: "STM32F429ZG",
        family: ChipFamily::F4,
        feature: "stm32f429zg",
        profile: ProfileRule::Release,
    },
    // GigaDevice GD32F425RE (Sovol SV06 ACE main board), an STM32F407
    // clone: built with embassy's STM32F407VE (512 KiB, LQFP100, whose pins
    // include every LQFP64 pin) and the GD32 differences in `chip/f4.rs`.
    BuildTarget {
        chip: "GD32F425RE",
        family: ChipFamily::F4,
        feature: "gd32f425re",
        profile: ProfileRule::Release,
    },
    // STM32F042G6 (32 KiB flash, 6 KiB RAM, UFQFPN28): the Cartographer V3.
    // The only F042 part: `kiseki-fw-f042` is linked for its flash and RAM.
    BuildTarget {
        chip: "STM32F042G6",
        family: ChipFamily::F0,
        feature: "stm32f042g6",
        profile: ProfileRule::Tiny,
    },
    BuildTarget {
        chip: "RP2040",
        family: ChipFamily::Rp2040,
        feature: "rp2040",
        profile: ProfileRule::Release,
    },
];

/// The row of an exact chip name (ignoring case).
pub fn build_target(chip: &str) -> Option<&'static BuildTarget> {
    BUILD_TARGETS
        .iter()
        .find(|t| t.chip.eq_ignore_ascii_case(chip))
}

/// The chip name probe-rs knows the part by, `None` where it knows none.
/// The GigaDevice GD32F425 has no probe-rs target; its 512 KiB parts (`E`
/// as the flash letter: GD32F425RE, VE, ZE) are an STM32F407 clone and are
/// driven as the STM32F407VE, which reads, writes flash and runs RTT on
/// them. The 1 MiB and 3 MiB parts (`G`, `K`) have no known target. Any
/// other chip is its own probe-rs name.
pub fn probe_rs_chip(chip: &str) -> Option<String> {
    let c = chip.to_ascii_uppercase();
    match c.strip_prefix("GD32F425") {
        Some(rest) if rest.ends_with('E') && rest.len() == 2 => Some("STM32F407VE".into()),
        Some(_) => None,
        None => Some(chip.into()),
    }
}

/// Where Katapult on an RP2040 starts the application: 16 KiB into flash,
/// the only address its RP2040 build offers (`docs/katapult-interface.md`,
/// "RP2040").
pub const RP2040_KATAPULT_OFFSET: u32 = 0x4000;

/// The cargo feature of `kiseki-fw-rp` for an image behind Katapult
/// ([`rp2040_behind_katapult`]). `cargo fw` passes it with the bootloader
/// option and the build script checks that the two agree, so it adds
/// nothing to the build hash (`build_options::extra_features`).
pub const RP2040_KATAPULT_FEATURE: &str = "behind-katapult";

/// Whether the RP2040 image for `bootloader` on `link` is linked behind
/// Katapult (`true`) or at the start of flash (`false`). `Err`: a layout
/// that is not built. The one rule for the config loader, `cargo fw` and
/// the firmware's build script.
pub fn rp2040_behind_katapult(
    bootloader: &crate::model::Bootloader,
    link: &crate::model::LinkKind,
) -> Result<bool, String> {
    use crate::model::{Bootloader, LinkKind};
    match bootloader {
        Bootloader::None => Ok(false),
        Bootloader::Kind { kind, offset: 0 } if kind != "katapult" => Ok(false),
        Bootloader::Kind { kind, offset } if kind != "katapult" => Err(format!(
            "an RP2040 image starts at the beginning of flash (`bootloader \"none\"`) or, on a CAN \
             link, behind Katapult (`bootloader \"katapult\" offset={RP2040_KATAPULT_OFFSET:#x}`); \
             `bootloader \"{kind}\" offset={offset:#x}` is not built"
        )),
        Bootloader::Kind { offset, .. } if *offset != RP2040_KATAPULT_OFFSET => Err(format!(
            "Katapult on an RP2040 starts the application at {RP2040_KATAPULT_OFFSET:#x} and nowhere \
             else; offset {offset:#x} is not built (use `bootloader \"katapult\" \
             offset={RP2040_KATAPULT_OFFSET:#x}`)"
        )),
        Bootloader::Kind { .. } if !matches!(link, LinkKind::Can { .. }) => Err(
            "`bootloader \"katapult\"` on an RP2040 is for a CAN link; on USB the board is flashed \
             through the chip's own ROM bootloader and the image starts at the beginning of flash \
             (use `bootloader \"none\"`, or the board's CAN link)"
                .into(),
        ),
        Bootloader::Kind { .. } => Ok(true),
    }
}

/// The chip features of one firmware crate, in table order.
pub fn chip_features(crate_name: &str) -> impl Iterator<Item = &'static str> + '_ {
    BUILD_TARGETS
        .iter()
        .filter(move |t| t.crate_name() == crate_name)
        .map(|t| t.feature)
}

/// Whether the enabled chip feature `feature` can build for `chip`: the
/// exact part, or the 64-pin 512 KiB G0B1RE for any STM32G0B1 (one die:
/// the packages differ only in bonded pins and the flash size, which
/// memory.x takes from the board file; the board file names only pins its
/// package has). So the default build works for every G0B1 board.
pub fn feature_fits(feature: &str, chip: &str) -> bool {
    let (feature, chip) = (feature.to_ascii_lowercase(), chip.to_ascii_lowercase());
    feature == chip || (feature == "stm32g0b1re" && chip.starts_with("stm32g0b1"))
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod rp2040_bootloader_tests {
    use super::rp2040_behind_katapult;
    use crate::model::Bootloader;

    /// Only Katapult, only at 16 KiB, only on a CAN link.
    #[test]
    fn katapult_on_can_at_16_kib_and_nothing_else() {
        let file = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../configs/boards/mellow-fly-sht36-v3.board.kdl"
        );
        let board = crate::Board::load(std::path::Path::new(file)).unwrap();
        let on = |link: &str, b: Bootloader| {
            let choices = crate::DeviceChoices {
                link: Some(link.into()),
                ..Default::default()
            };
            rp2040_behind_katapult(&b, &board.resolve(&choices).unwrap().link.kind)
        };
        let kind = |k: &str, offset| Bootloader::Kind {
            kind: k.into(),
            offset,
        };
        for link in ["usb", "can"] {
            assert_eq!(on(link, Bootloader::None), Ok(false));
            assert_eq!(on(link, kind("rom", 0)), Ok(false));
        }
        assert_eq!(on("can", kind("katapult", 0x4000)), Ok(true));
        for offset in [0, 0x100, 0x2000, 0x3F00, 0x4100, 0x8000] {
            let e = on("can", kind("katapult", offset)).unwrap_err();
            assert!(e.contains("at 0x4000 and nowhere else"), "{e}");
        }
        let e = on("usb", kind("katapult", 0x4000)).unwrap_err();
        assert!(e.contains("is for a CAN link"), "{e}");
        let e = on("can", kind("uf2", 0x4000)).unwrap_err();
        assert!(
            e.contains("`bootloader \"uf2\" offset=0x4000` is not built"),
            "{e}"
        );
    }
}

#[cfg(test)]
mod probe_rs_chip_tests {
    use super::probe_rs_chip;

    #[test]
    fn gd32_is_driven_as_the_stm32f407() {
        assert_eq!(probe_rs_chip("GD32F425RE").as_deref(), Some("STM32F407VE"));
        assert_eq!(probe_rs_chip("gd32f425ve").as_deref(), Some("STM32F407VE"));
        assert_eq!(probe_rs_chip("GD32F425RG"), None);
        assert_eq!(probe_rs_chip("GD32F425VK"), None);
        assert_eq!(probe_rs_chip("STM32G0B1RE").as_deref(), Some("STM32G0B1RE"));
    }
}
