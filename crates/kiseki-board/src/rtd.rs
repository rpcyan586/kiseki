// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The RTD converters (MAX31865) an image reads, and the wires they are
//! on: the values of the `rtd-bus` and `rtd` build options, and the rules
//! both the printer config's loader and the firmware build apply, so one
//! never accepts what the other refuses (`docs/thermal.md` "RTD
//! converters").

use crate::Board;
use crate::model::{BusKind, DeviceBus, ResourceKind};

/// Channels of a thermal report: the board's thermistors, then the
/// converters.
pub const MAX_CHANNELS: usize = kiseki_proto::MAX_WIRE_ADC;

/// One converter as the image is built for it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RtdSpec {
    /// The board's `rtd` by name, or the chip select of a module wired to
    /// the board, `@<pin>`.
    pub chip: String,
    /// Wires to the sensor: 2, 3 or 4.
    pub wires: u8,
    /// Mains frequency the chip's filter rejects: 50 or 60 Hz.
    pub mains_hz: u8,
}

/// Parse an `rtd` value: a comma list of `<chip>=<wires>w<mains Hz>`.
pub fn parse_rtds(v: &str) -> Result<Vec<RtdSpec>, String> {
    let mut out: Vec<RtdSpec> = Vec::new();
    for e in v.split(',').map(str::trim).filter(|e| !e.is_empty()) {
        let bad = || format!("rtd `{e}`: expected `<chip>=<wires>w<mains Hz>`, e.g. `PT100=2w50`");
        let (chip, how) = e.split_once('=').ok_or_else(bad)?;
        let (wires, mains) = how.trim().split_once('w').ok_or_else(bad)?;
        let s = RtdSpec {
            chip: chip.trim().to_string(),
            wires: wires.parse().map_err(|_| bad())?,
            mains_hz: mains.parse().map_err(|_| bad())?,
        };
        if s.chip.is_empty() || !matches!(s.wires, 2..=4) || !matches!(s.mains_hz, 50 | 60) {
            return Err(bad());
        }
        if out.iter().any(|o| o.chip == s.chip) {
            return Err(format!("rtd: `{}` is listed twice", s.chip));
        }
        out.push(s);
    }
    Ok(out)
}

/// The `rtd` value of `rtds`, in the order given (their channel order).
pub fn render_rtds(rtds: &[RtdSpec]) -> String {
    let one = |r: &RtdSpec| format!("{}={}w{}", r.chip, r.wires, r.mains_hz);
    rtds.iter().map(one).collect::<Vec<_>>().join(",")
}

/// SCK, MISO and MOSI of the board's `spi-bus` `name`; `None` when it has
/// no such bus on MCU pins.
pub fn bus_pins(board: &Board, name: &str) -> Option<[String; 3]> {
    match &board.bus("spi-bus", name)?.kind {
        BusKind::Spi {
            sck, miso, mosi, ..
        } => Some([sck, miso, mosi].map(|p| p.as_str().to_string())),
        _ => None,
    }
}

/// The pins of an `spi-bus` or `rtd-bus` value: a board bus by name, or
/// `@<sck>,@<miso>,@<mosi>`.
pub fn option_pins(board: &Board, value: &str) -> Result<[String; 3], String> {
    if !value.contains('@') {
        return bus_pins(board, value)
            .ok_or_else(|| format!("board {} has no spi-bus `{value}` on MCU pins", board.id));
    }
    let pins: Vec<String> = value
        .split(',')
        .map(|p| {
            let p = p.trim().strip_prefix('@').unwrap_or("");
            crate::model::Pin::parse(p).map(|p| p.as_str().to_string())
        })
        .collect::<Option<_>>()
        .ok_or_else(|| format!("`{value}`: expected `@<sck>,@<miso>,@<mosi>`"))?;
    match <[String; 3]>::try_from(pins) {
        Ok(p) if p[0] != p[1] && p[1] != p[2] && p[0] != p[2] => Ok(p),
        _ => Err(format!("`{value}`: expected three different pins")),
    }
}

/// One converter with its pins settled.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RtdChip {
    /// As in [`RtdSpec::chip`].
    pub name: String,
    /// Chip select pin.
    pub cs: String,
    /// Wires to the sensor.
    pub wires: u8,
    /// Mains frequency, Hz.
    pub mains_hz: u8,
}

/// The converters' bus with every pin the image drives for it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RtdBus {
    /// SCK, MISO, MOSI (bit-banged, whatever peripheral the board names).
    pub pins: [String; 3],
    /// The converters, in channel order after the thermistors.
    pub chips: Vec<RtdChip>,
    /// Chip selects of the board's other chips on these wires, (name,
    /// pin): held high from early boot, so they stay off MISO.
    pub idle_cs: Vec<(String, String)>,
}

impl RtdBus {
    /// Every chip select on the bus, the converters' first.
    pub fn chip_selects(&self) -> impl Iterator<Item = &str> {
        let own = self.chips.iter().map(|c| c.cs.as_str());
        own.chain(self.idle_cs.iter().map(|(_, p)| p.as_str()))
    }
}

/// Settle the converters `rtds` on `bus` (an `rtd-bus` value).
///
/// `motors_used`: the board motors in use, with who uses each (empty: not
/// known); `others`: the `spi-bus` value of the image's other bus, if any.
/// Refused: more channels than a report carries, a converter on other
/// wires, wires shared with the other bus, and wires that reach a motor in
/// use (its socket's SPI lines are a TMC2209 module's address pins).
pub fn resolve(
    board: &Board,
    bus: &str,
    rtds: &[RtdSpec],
    motors_used: &[(&str, String)],
    other: Option<&str>,
) -> Result<RtdBus, String> {
    if board.mcu.is_linux() {
        return Err(
            "an rtd is read by a microcontroller; this device is a process of the host".into(),
        );
    }
    let pins = option_pins(board, bus)?;
    let shares = |p: &[String; 3]| p.iter().any(|x| pins.contains(x));
    let on_wires = |name: &str| bus_pins(board, name).is_some_and(|p| shares(&p));
    let wires = pins.join(", ");
    if rtds.is_empty() {
        return Err(format!("`{bus}` is declared for rtds, but none is on it"));
    }
    if let Some(o) = other
        && shares(&option_pins(board, o)?)
    {
        return Err(format!(
            "the rtd bus ({wires}) shares wires with SPI bus `{o}` of the drivers or the accelerometer"
        ));
    }
    let thermistors = board
        .resources
        .iter()
        .filter(|r| matches!(r.kind, ResourceKind::Thermistor(_)))
        .count();
    if thermistors + rtds.len() > MAX_CHANNELS {
        return Err(format!(
            "{} rtds after the board's {thermistors} thermistor inputs; a device reports {MAX_CHANNELS} temperatures",
            rtds.len()
        ));
    }
    let mut chips: Vec<RtdChip> = Vec::new();
    for r in rtds {
        let cs = match r.chip.strip_prefix('@') {
            Some(p) => crate::model::Pin::parse(p)
                .ok_or_else(|| format!("rtd: `{p}` is not a well-formed MCU pin"))?,
            None => {
                let Some(ResourceKind::Rtd(d)) = board.resource(&r.chip).map(|x| &x.kind) else {
                    return Err(format!("board {} has no rtd `{}`", board.id, r.chip));
                };
                if d.kind.as_deref() != Some("max31865") {
                    return Err(format!("rtd `{}`: only the MAX31865 is read", r.chip));
                }
                match &d.bus {
                    DeviceBus::Spi { bus: b, cs } if bus_pins(board, b).as_ref() == Some(&pins) => {
                        cs.clone()
                    }
                    DeviceBus::Spi { bus: b, .. } => {
                        return Err(format!(
                            "rtd `{}` is on board spi-bus `{b}`, not on `{bus}`",
                            r.chip
                        ));
                    }
                    DeviceBus::I2c { .. } => {
                        return Err(format!("rtd `{}` is not on SPI", r.chip));
                    }
                }
            }
        };
        let cs = cs.as_str().to_string();
        if pins.contains(&cs) || chips.iter().any(|c| c.cs == cs) {
            return Err(format!("rtd `{}`: chip select {cs} is used twice", r.chip));
        }
        chips.push(RtdChip {
            name: r.chip.clone(),
            cs,
            wires: r.wires,
            mains_hz: r.mains_hz,
        });
    }
    check_pins(board, bus, &pins, &chips)?;
    let mut idle_cs: Vec<(String, String)> = Vec::new();
    for r in &board.resources {
        let cs = match &r.kind {
            ResourceKind::Stepper(s) => {
                let Some(sp) = s.driver.as_ref().and_then(|d| d.spi.as_ref()) else {
                    continue;
                };
                if !on_wires(&sp.bus) {
                    continue;
                }
                if let Some((_, user)) = motors_used.iter().find(|(m, _)| *m == r.name) {
                    let user = if user.is_empty() {
                        String::new()
                    } else {
                        format!(" ({user})")
                    };
                    return Err(format!(
                        "the rtd bus ({wires}) also reaches the driver of motor `{}`{user}, which is in use: \
                         the readings would clock the driver's pins",
                        r.name
                    ));
                }
                sp.cs.as_ref()
            }
            ResourceKind::Eeprom(d)
            | ResourceKind::SdCard(d)
            | ResourceKind::Accelerometer(d)
            | ResourceKind::Rtd(d) => match &d.bus {
                DeviceBus::Spi { bus: b, cs } if on_wires(b) => Some(cs),
                _ => None,
            },
            _ => None,
        };
        if let Some(cs) = cs.map(|p| p.as_str().to_string())
            && !chips.iter().any(|c| c.cs == cs)
            && !idle_cs.iter().any(|(_, p)| *p == cs)
        {
            idle_cs.push((r.name.clone(), cs));
        }
    }
    Ok(RtdBus {
        pins,
        chips,
        idle_cs,
    })
}

/// The pins the image takes that the board file does not give the
/// converters: a module's chip select, and the pin form's wires. Each must
/// be a pin of this chip that nothing else on the board uses (a digital
/// input gives way, as to every other bus).
fn check_pins(
    board: &Board,
    bus: &str,
    pins: &[String; 3],
    chips: &[RtdChip],
) -> Result<(), String> {
    use crate::build_target::ChipFamily;
    let family = ChipFamily::of_chip(&board.mcu.chip);
    let uses = board.pin_map();
    let modules = chips.iter().filter(|c| c.name.starts_with('@'));
    let wires = pins.iter().filter(|_| bus.contains('@'));
    for (pin, cs) in modules
        .map(|c| (&c.cs, true))
        .chain(wires.map(|p| (p, false)))
    {
        if (family == Some(ChipFamily::Rp2040)) != pin.starts_with("GPIO") {
            return Err(format!("rtd: {} has no GPIO pin {pin}", board.mcu.chip));
        }
        let user = uses
            .iter()
            .filter(|u| u.pin.as_str() == pin)
            .flat_map(|u| &u.users)
            .find(|w| {
                let input = matches!(
                    board.resource(w).map(|r| &r.kind),
                    Some(ResourceKind::Input(_))
                );
                !(input || !cs && w.starts_with("spi-bus "))
            });
        if let Some(w) = user {
            return Err(format!("rtd: pin {pin} is the board's {w}"));
        }
    }
    // SWDIO and SWCLK: bit-banging them would cut off the debug probe.
    let swd = |p: &&String| matches!(p.as_str(), "PA13" | "PA14");
    if let Some(p) = pins.iter().chain(chips.iter().map(|c| &c.cs)).find(swd) {
        return Err(format!("rtd: {p} is a debug pin (SWD)"));
    }
    Ok(())
}

#[cfg(test)]
#[path = "tests_rtd.rs"]
mod tests;
