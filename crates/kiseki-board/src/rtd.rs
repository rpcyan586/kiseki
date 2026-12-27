// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The RTD converters (MAX31865) an image reads, and the wires they are
//! on: the values of the `rtd-bus`, `rtd` and `thermistors` build options,
//! which sensor each channel of the thermal report is, and the rules
//! both the printer config's loader and the firmware build apply, so one
//! never accepts what the other refuses (`docs/thermal.md` "RTD
//! converters").

use crate::Board;
use crate::model::{BusKind, DeviceBus, ResourceKind};

/// Channels of a thermal report.
pub const MAX_CHANNELS: usize = kiseki_proto::MAX_WIRE_ADC;

/// What the firmware version of an image with converters ends with in
/// identify: a host that goes on with an image not built for its config
/// (`--allow-firmware-mismatch`) warns that its channels may not be the
/// config's.
pub const VERSION_SUFFIX: &str = "-rtd";

/// The `thermistors` value of an image that reads none.
const NO_THERMISTORS: &str = "none";

/// Which sensor each channel of a device's thermal report is: the one
/// mapping the config's loader, the build scripts, the machine and the
/// simulator use, because a heater's limits go to a channel by number.
///
/// Without a converter: every board `thermistor` in board order. With one:
/// the thermistors the printer config uses on the device in board order,
/// then its converters; the selection is then the build option
/// `thermistors`, so an image made for another one is refused.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Channels {
    names: Vec<String>,
    thermistors: usize,
}

impl Channels {
    /// The channels of an image that reads the converters `rtds` (as in
    /// [`RtdSpec::chip`]) and, if there are any, the thermistors `used`, in
    /// any order.
    pub fn new(board: &Board, used: &[&str], rtds: &[&str]) -> Result<Channels, String> {
        let all = || {
            let th = |r: &&crate::model::Resource| matches!(r.kind, ResourceKind::Thermistor(_));
            board.resources.iter().filter(th).map(|r| r.name.as_str())
        };
        if let Some(u) = used.iter().find(|u| !all().any(|t| t == **u)) {
            return Err(format!("board {} has no thermistor `{u}`", board.id));
        }
        let read = all().filter(|t| rtds.is_empty() || used.contains(t));
        let mut names: Vec<String> = read.map(str::to_string).collect();
        let thermistors = names.len();
        names.extend(rtds.iter().map(|r| r.to_string()));
        if !rtds.is_empty() && names.len() > MAX_CHANNELS {
            return Err(format!(
                "{} temperatures on a device with an rtd ({}); a device reports {MAX_CHANNELS}",
                names.len(),
                names.join(", ")
            ));
        }
        Ok(Channels { names, thermistors })
    }

    /// The channel of a thermistor or converter by name; `None`: not read.
    pub fn index(&self, name: &str) -> Option<u8> {
        let i = self.names.iter().position(|n| n == name)?;
        u8::try_from(i).ok()
    }

    /// The thermistors read, in channel order.
    pub fn thermistors(&self) -> &[String] {
        &self.names[..self.thermistors]
    }

    /// The converters read, in channel order after the thermistors.
    pub fn rtds(&self) -> &[String] {
        &self.names[self.thermistors..]
    }

    /// The `thermistors` build option; `None` without a converter (the
    /// image reads them all).
    pub fn option_value(&self) -> Option<String> {
        if self.rtds().is_empty() {
            None
        } else if self.thermistors == 0 {
            Some(NO_THERMISTORS.to_string())
        } else {
            Some(self.thermistors().join(","))
        }
    }
}

/// The names of a `thermistors` value, as written.
pub fn parse_thermistors(v: &str) -> Vec<&str> {
    let names: Vec<&str> = v
        .split(',')
        .map(str::trim)
        .filter(|n| !n.is_empty())
        .collect();
    if names == [NO_THERMISTORS] {
        Vec::new()
    } else {
        names
    }
}

/// The converters' bus of an image from its build options (`rtd-bus`,
/// `rtd`, `thermistors`, `spi-bus`, `accelerometer`, `unused-motors`);
/// `None`: it reads no converter. An
/// image is refused unless its options are complete and in the order
/// [`Channels`] gives, so equal options mean equal channels.
pub fn from_options(
    board: &Board,
    opts: &crate::build_options::BuildOptions,
) -> Result<Option<RtdBus>, String> {
    use crate::build_options::OptionKey;
    let get = |k| opts.get(k).map(str::trim).filter(|v| !v.is_empty());
    let (bus, rtds) = (get(OptionKey::RtdBus), get(OptionKey::Rtd));
    let thermistors = get(OptionKey::Thermistors);
    let (Some(bus), Some(rtds), Some(th)) = (bus, rtds, thermistors) else {
        if bus.is_none() && rtds.is_none() && thermistors.is_none() {
            return Ok(None);
        }
        return Err(
            "`rtd-bus`, `rtd` and `thermistors` go together: an image has all or none".into(),
        );
    };
    let other = get(OptionKey::SpiBus).filter(|v| *v != "off");
    let used = parse_thermistors(th);
    let unused: Vec<&str> = get(OptionKey::UnusedMotors)
        .map(|v| v.split(',').map(str::trim).collect())
        .unwrap_or_default();
    let motors: Vec<(&str, String)> = board
        .steppers()
        .filter(|(r, _)| !unused.contains(&r.name.as_str()))
        .map(|(r, _)| (r.name.as_str(), String::new()))
        .collect();
    let accel = get(OptionKey::Accelerometer).filter(|v| *v != "off");
    let made = resolve(board, bus, &parse_rtds(rtds)?, &used, &motors, other, accel)?;
    if made.channels.thermistors() != used.as_slice() {
        return Err(format!(
            "`thermistors` \"{th}\": expected each once, in board order: {}",
            made.channels.thermistors().join(",")
        ));
    }
    Ok(Some(made))
}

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
    /// Which sensor each channel is.
    pub channels: Channels,
    /// The converters, in channel order.
    pub chips: Vec<RtdChip>,
    /// The accelerometer the image reads on these same wires, (name, chip
    /// select pin): one bit-banged master serves both.
    pub accelerometer: Option<(String, String)>,
    /// Chip selects of the board's other chips on these wires, none of
    /// which the image reads, (name, pin): held high from early boot, so they stay off MISO.
    pub idle_cs: Vec<(String, String)>,
}

impl RtdBus {
    /// Every chip select on the bus, the converters' first.
    pub fn chip_selects(&self) -> impl Iterator<Item = &str> {
        let own = self.chips.iter().map(|c| c.cs.as_str());
        own.chain(self.accelerometer.iter().map(|(_, p)| p.as_str()))
            .chain(self.idle_cs.iter().map(|(_, p)| p.as_str()))
    }
}

/// Settle the converters `rtds` on `bus` (an `rtd-bus` value).
///
/// `thermistors`: those the config uses on the device ([`Channels`]);
/// `motors_used`: the board motors in use, with who uses each (empty: not
/// known); `other`: the `spi-bus` value of the image's other bus, if any;
/// `accel`: the board accelerometer the image reads, if any, which may be on
/// these same three wires. Refused: more channels than a report carries, a
/// converter on other wires, wires shared with the other bus, some but not
/// all wires shared with the accelerometer, and wires that reach a motor in
/// use (its socket's SPI lines are a TMC2209 module's address pins).
pub fn resolve(
    board: &Board,
    bus: &str,
    rtds: &[RtdSpec],
    thermistors: &[&str],
    motors_used: &[(&str, String)],
    other: Option<&str>,
    accel: Option<&str>,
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
            "the rtd bus ({wires}) shares wires with SPI bus `{o}`, which the image drives as well"
        ));
    }
    let accelerometer = match accel.and_then(|a| accelerometer_pins(board, a)) {
        Some((name, on, cs)) if on == pins => Some((name, cs)),
        Some((name, on, _)) if shares(&on) => {
            return Err(format!(
                "the rtd bus ({wires}) shares some of the wires of accelerometer `{name}` ({}): all three or none",
                on.join(", ")
            ));
        }
        _ => None,
    };
    let names: Vec<&str> = rtds.iter().map(|r| r.chip.as_str()).collect();
    let channels = Channels::new(board, thermistors, &names)?;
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
        let accel_cs = accelerometer.as_ref().is_some_and(|(_, p)| *p == cs);
        if accel_cs || pins.contains(&cs) || chips.iter().any(|c| c.cs == cs) {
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
    for (r, s) in board.steppers() {
        let Some(sp) = s.driver.as_ref().and_then(|d| d.spi.as_ref()) else {
            continue;
        };
        if on_wires(&sp.bus)
            && let Some((_, user)) = motors_used.iter().find(|(m, _)| *m == r.name)
        {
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
    }
    let read: Vec<&str> = chips
        .iter()
        .map(|c| c.cs.as_str())
        .chain(accelerometer.iter().map(|(_, p)| p.as_str()))
        .collect();
    let idle_cs = other_chip_selects(board, &pins, &read);
    Ok(RtdBus {
        pins,
        channels,
        chips,
        accelerometer,
        idle_cs,
    })
}

/// The board's SPI accelerometer `name` with the pins of its bus and its
/// chip select; `None` when it has none by that name on MCU pins.
fn accelerometer_pins(board: &Board, name: &str) -> Option<(String, [String; 3], String)> {
    let Some(ResourceKind::Accelerometer(d)) = board.resource(name).map(|r| &r.kind) else {
        return None;
    };
    let DeviceBus::Spi { bus, cs } = &d.bus else {
        return None;
    };
    let pins = bus_pins(board, bus)?;
    Some((name.to_string(), pins, cs.as_str().to_string()))
}

/// The chip selects of the board's chips on any of the SPI wires `pins`,
/// (name, pin), without those in `read`: a chip the image does not read has
/// to be held off MISO.
pub fn other_chip_selects(
    board: &Board,
    pins: &[String; 3],
    read: &[&str],
) -> Vec<(String, String)> {
    let on_wires =
        |name: &str| bus_pins(board, name).is_some_and(|p| p.iter().any(|x| pins.contains(x)));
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
                // A socket's line is its SPI module's chip select.
                let line = s.driver.as_ref().and_then(|d| d.comm_pin.as_ref());
                sp.cs.as_ref().or(line)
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
            && !read.contains(&cs.as_str())
            && !idle_cs.iter().any(|(_, p)| *p == cs)
        {
            idle_cs.push((r.name.clone(), cs));
        }
    }
    idle_cs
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
