// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! What the STM32F042 image (`kiseki-fw-f042`) takes from a board file and
//! the build options (host only). `build.rs` generates from it, and
//! `cargo fw` refuses with it before a build starts.
//!
//! The image is one program for one kind of board: an LDC1612 on I2C1,
//! clocked by TIM3, optionally an ADXL345 on SPI1, one link on PA11 and
//! PA12, a crystal, an 8 KiB Katapult.
//! Anything else in the board file or the options is refused, never ignored.

use kiseki_board::Device;
use kiseki_board::build_options::{BuildOptions, OptionKey};
use kiseki_board::model::{Bootloader, BusKind, DeviceBus, Hold, LinkKind, Pin, ResourceKind};
use std::fmt::Write as _;

/// System and timer clock.
pub const SYSCLK_HZ: u32 = 48_000_000;
/// Where the image starts, from the start of flash (`memory.x`).
pub const APP_OFFSET: u32 = 8 * 1024;
/// The chip's flash, KiB.
pub const FLASH_KIB: u32 = 32;

/// The build options the image knows.
const OPTIONS: &[OptionKey] = &[
    OptionKey::Board,
    OptionKey::Link,
    OptionKey::Bootloader,
    OptionKey::FlashKib,
    OptionKey::DeviceId,
    OptionKey::DeviceIdSuffix,
    OptionKey::CanBitrate,
    OptionKey::I2cBus,
    OptionKey::SpiBus,
    OptionKey::Accelerometer,
    OptionKey::Log,
];
/// Values that ask for what the image is anyway (a config derives the
/// first for every device).
const AS_BUILT: &[(OptionKey, &str)] = &[(OptionKey::Neopixel, "off"), (OptionKey::Watchdog, "on")];

/// A pin held at a level: port (0 is GPIOA), pin number, high.
pub type HeldPin = (u8, u8, bool);

/// What `build.rs` needs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct F042 {
    /// The link is CAN; else USB.
    pub can: bool,
    /// CAN bit rate.
    pub can_bitrate: u32,
    /// PLL multiplier from the crystal to [`SYSCLK_HZ`].
    pub pll_mul: u8,
    /// TIM3 periods per CLKIN period: even, at least 2.
    pub clkin_div: u32,
    /// The LDC1612's enable, at the level that enables it.
    pub probe_hold: Option<HeldPin>,
    /// The link's `hold` (a CAN transceiver's enable).
    pub link_hold: Option<HeldPin>,
    /// The bus among the board's `i2c-bus`es.
    pub bus_index: u8,
    /// The ADXL345's chip select, port (0 is GPIOA) and pin; `None`: the
    /// image does not read it.
    pub accel_cs: Option<(u8, u8)>,
}

/// The image's table for `device` with `opts`, or why no image can be built.
pub fn f042(device: &Device<'_>, opts: &BuildOptions) -> Result<F042, String> {
    let board = device.board;
    if let Some(k) = OptionKey::ALL
        .iter()
        .filter(|k| !OPTIONS.contains(k))
        .find(|k| {
            opts.raw(**k)
                .is_some_and(|v| !AS_BUILT.contains(&(**k, v.trim())))
        })
    {
        return Err(format!(
            "`{}`: not built for the STM32F042 (a sensor-only image)",
            k.file_name()
        ));
    }
    if opts.log_on(device.mcu.window_kib())? {
        return Err("`log`: the STM32F042 image has no logging".into());
    }
    if let Some(r) = board.resources.iter().find(|r| {
        !matches!(
            r.kind,
            ResourceKind::Led(_) | ResourceKind::Header(_) | ResourceKind::Accelerometer(_)
        )
    }) {
        return Err(format!(
            "{} `{}`: the STM32F042 image reads an eddy probe and an accelerometer only",
            r.kind.node_type(),
            r.name
        ));
    }
    let mcu = &device.mcu;
    let katapult = matches!(&mcu.bootloader,
        Bootloader::Kind { kind, offset } if kind == "katapult" && *offset == APP_OFFSET);
    if !katapult || mcu.flash_kib != FLASH_KIB {
        return Err(format!(
            "the STM32F042 image is linked for {FLASH_KIB} KiB of flash behind an 8 KiB Katapult \
             (`bootloader \"katapult\" offset=0x2000`)"
        ));
    }
    let pll_mul = mcu
        .hse_hz
        .filter(|hz| (4_000_000..=24_000_000).contains(hz) && SYSCLK_HZ.is_multiple_of(*hz))
        .and_then(|hz| SYSCLK_HZ.checked_div(hz))
        .and_then(|m| u8::try_from(m).ok())
        .ok_or(
            "`hse-hz`: the STM32F042 image needs a crystal of 4 to 24 MHz that divides 48 MHz",
        )?;

    let (can, rx_or_dm, tx_or_dp) = match &device.link.kind {
        LinkKind::Usb { dp, dm } => (false, dm, dp),
        LinkKind::Can { periph, rx, tx } if periph == "CAN" => (true, rx, tx),
        _ => {
            return Err(format!(
                "link `{}`: the STM32F042 image has USB and CAN (`can \"CAN\"`) only",
                device.link.name
            ));
        }
    };
    if (rx_or_dm.as_str(), tx_or_dp.as_str()) != ("PA11", "PA12") {
        return Err(format!(
            "link `{}`: the STM32F042 image has its link on PA11 (USB D-, CAN RX) and PA12 (D+, TX)",
            device.link.name
        ));
    }
    let can_bitrate = match opts.get(OptionKey::CanBitrate) {
        None => 1_000_000,
        Some(v) => v
            .trim()
            .parse()
            .map_err(|_| format!("can-bitrate \"{v}\": not a bit rate"))?,
    };
    if can {
        crate::can_timing::nominal_bxcan(SYSCLK_HZ, can_bitrate)
            .map_err(|_| format!("can-bitrate {can_bitrate}: not possible from 48 MHz"))?;
    }

    let probe = board
        .eddy_probes
        .first()
        .ok_or("the STM32F042 image reads an eddy probe; the board has none")?;
    let bus = opts.get(OptionKey::I2cBus).map(str::trim).ok_or_else(|| {
        format!(
            "the STM32F042 image reads an eddy probe: declare its bus \
                 (`i2c-bus \"<name>\" from=\"<device>:{}\"`)",
            probe.bus
        )
    })?;
    let bus_index = board
        .buses
        .iter()
        .filter_map(|b| match &b.kind {
            BusKind::I2c { periph, scl, sda } => Some((b, periph, scl, sda)),
            _ => None,
        })
        .position(|(b, periph, scl, sda)| {
            b.name == bus
                && b.name == probe.bus
                && (periph.as_str(), scl.as_str(), sda.as_str()) == ("I2C1", "PB6", "PB7")
        })
        .and_then(|i| u8::try_from(i).ok())
        .ok_or_else(|| {
            format!("i2c-bus \"{bus}\": the STM32F042 image reads the board's eddy probe on I2C1, PB6 and PB7")
        })?;
    let clock = probe.clock_out.as_ref().ok_or_else(|| {
        format!(
            "eddy-probe `{}`: the STM32F042 image needs its `clock-out`",
            probe.name
        )
    })?;
    // The datasheet's CLKIN range: SNOSCY9A, 6.5.
    let clkin_div = SYSCLK_HZ
        .checked_div(clock.hz)
        .filter(|d| {
            d.is_multiple_of(2)
                && SYSCLK_HZ.is_multiple_of(clock.hz)
                && (2_000_000..=40_000_000).contains(&clock.hz)
        })
        .filter(|_| clock.pin.as_str() == "PB4")
        .ok_or_else(|| {
            format!(
                "`clock-out \"{}\" hz={}`: the STM32F042 image makes it on PB4 (TIM3), 48 MHz \
                 divided by an even number, 2 to 24 MHz",
                clock.pin, clock.hz
            )
        })?;
    Ok(F042 {
        can,
        can_bitrate,
        pll_mul,
        clkin_div,
        probe_hold: probe.hold.as_ref().map(held).transpose()?,
        link_hold: device.link.hold.as_ref().map(held).transpose()?,
        bus_index,
        accel_cs: accelerometer(device, opts)?,
    })
}

/// The chip select of the accelerometer the options name.
fn accelerometer(device: &Device<'_>, opts: &BuildOptions) -> Result<Option<(u8, u8)>, String> {
    let named = |k| {
        opts.get(k)
            .map(str::trim)
            .filter(|v| !v.is_empty() && *v != "off")
    };
    let spi = named(OptionKey::SpiBus);
    let Some(name) = named(OptionKey::Accelerometer) else {
        return match spi {
            Some(b) => Err(format!(
                "spi-bus \"{b}\": the STM32F042 image opens an SPI bus for its accelerometer only"
            )),
            None => Ok(None),
        };
    };
    let board = device.board;
    let Some(ResourceKind::Accelerometer(a)) = board.resource(name).map(|r| &r.kind) else {
        return Err(format!(
            "accelerometer \"{name}\": the board has none of that name"
        ));
    };
    if a.kind.as_deref() != Some("adxl345") {
        return Err(format!(
            "accelerometer \"{name}\": the STM32F042 image reads an ADXL345 only"
        ));
    }
    let DeviceBus::Spi { bus, cs } = &a.bus else {
        return Err(format!(
            "accelerometer \"{name}\": the STM32F042 image reads it over SPI"
        ));
    };
    if spi != Some(bus.as_str()) {
        return Err(format!(
            "accelerometer \"{name}\" is on SPI bus \"{bus}\": declare it \
             (`spi-bus \"<name>\" from=\"<device>:{bus}\"`)"
        ));
    }
    let on_spi1 = board.buses.iter().any(|b| {
        b.name == *bus
            && matches!(&b.kind, BusKind::Spi { periph: Some(p), sck, miso, mosi, .. }
                if (p.as_str(), sck.as_str(), miso.as_str(), mosi.as_str())
                    == ("SPI1", "PA5", "PA6", "PA7"))
    });
    if !on_spi1 {
        return Err(format!(
            "spi-bus \"{bus}\": the STM32F042 image reads its accelerometer on SPI1, PA5 (SCK), \
             PA6 (MISO) and PA7 (MOSI)"
        ));
    }
    port_pin(cs)
        .map(Some)
        .ok_or_else(|| format!("accelerometer \"{name}\": cs=\"{cs}\" is not a pin of port A or B"))
}

fn held(h: &Hold) -> Result<HeldPin, String> {
    let (port, n) =
        port_pin(&h.pin).ok_or_else(|| format!("`hold \"{}\"`: a pin of port A or B", h.pin))?;
    Ok((port, n, h.high))
}

fn port_pin(p: &Pin) -> Option<(u8, u8)> {
    let port = match p.as_str().get(..2)? {
        "PA" => 0,
        "PB" => 1,
        _ => return None,
    };
    let n = p.as_str().get(2..)?.parse().ok().filter(|n| *n < 16)?;
    Some((port, n))
}

impl F042 {
    /// The constants as Rust source for `board.rs`.
    pub fn source(&self) -> String {
        let mut s = String::new();
        let _ = write!(
            s,
            "/// PLL multiplier from the crystal to 48 MHz.\npub const PLL_MUL: u8 = {};\n\
             /// TIM3 periods per period of the LDC1612's CLKIN.\npub const CLKIN_DIV: u32 = {};\n\
             /// The LDC1612's enable: port (0 is GPIOA), pin, high.\npub const PROBE_HOLD: Option<(u8, u8, bool)> = {:?};\n\
             /// The link's held pin.\npub const LINK_HOLD: Option<(u8, u8, bool)> = {:?};\n\
             /// The eddy probe's bus among the board's I2C buses.\npub const BUS_INDEX: u8 = {};\n",
            self.pll_mul, self.clkin_div, self.probe_hold, self.link_hold, self.bus_index
        );
        if let Some(cs) = self.accel_cs {
            let _ = writeln!(
                s,
                "/// The ADXL345's chip select: port (0 is GPIOA), pin.\npub const ACCEL_CS: (u8, u8) = {cs:?};"
            );
        }
        if self.can {
            let _ = writeln!(
                s,
                "/// CAN bit rate.\npub const CAN_BITRATE: u32 = {};",
                self.can_bitrate
            );
        }
        s
    }
}

#[cfg(test)]
#[path = "f042_tests.rs"]
mod tests;
