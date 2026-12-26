// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The printer config's `rtd` node (`docs/thermal.md` "RTD converters"): a
//! MAX31865 with a PT100 or PT1000 on it, the board's own
//! (`from="tool:PT100"`) or a module wired to the board
//! (`kind="max31865" cs="main:@PC9"`), on a declared `spi-bus`. A heater or
//! `temperature-sensor` names the node as its `sensor`. The rules on wires,
//! chip selects and channels are `kiseki_board::rtd`'s, which the firmware
//! build applies too.

use crate::{Errs, Origin, Ref, SpiBusConfig, parse};
use kiseki_board::model::ResourceKind;
use kiseki_board::rtd::{Channels, RtdSpec, bus_pins};
use kiseki_kdl::kdl::KdlNode;
use kiseki_kdl::*;

/// Mains frequency the converter's filter rejects unless `mains-hz` says
/// otherwise.
pub const DEFAULT_MAINS_HZ: u8 = 50;

/// `reference-ohm`'s range, Ω.
const REFERENCE_OHM: (f64, f64) = (100.0, 20_000.0);

const CHILDREN: &str = "wires, reference-ohm, mains-hz";

/// An `rtd` node as written.
#[derive(Clone, Debug)]
pub(crate) struct RawRtd {
    name: String,
    /// `from=` (a board `rtd`) or `cs=` (a module).
    chip: Ref,
    module: bool,
    /// `bus="<printer spi-bus>"` and where it is written.
    pub(crate) bus: (String, Origin),
    wires: u8,
    reference: Option<f64>,
    mains_hz: u8,
    origin: Origin,
}

/// A resolved `rtd`.
#[derive(Clone, Debug, PartialEq)]
pub struct RtdConfig {
    /// Its name in the printer config.
    pub name: String,
    /// Index of the device that reads it.
    pub device: usize,
    /// Its channel in the device's thermal report
    /// ([`kiseki_board::rtd::Channels`]).
    pub index: u8,
    /// The printer `spi-bus` it is on.
    pub bus: String,
    /// What the image is built for.
    pub spec: RtdSpec,
    /// Chip select pin.
    pub cs: String,
    /// Reference resistor, Ω (host only; not in the image).
    pub reference: f64,
    /// Where the node is.
    pub origin: Origin,
}

pub(crate) fn rtd(ctx: &mut Ctx<'_>, node: &KdlNode, name: String) -> Option<RawRtd> {
    let off = node.span().offset();
    let module = prop(node, "from").is_none();
    if module && prop(node, "cs").is_none() || !module && prop(node, "cs").is_some() {
        ctx.err_help(
            off,
            format!("rtd `{name}` needs either `from=` or `kind=` with `cs=`"),
            Some("the board's converter: `from=\"<device>:<board rtd>\"`; a module wired to the board: `kind=\"max31865\" cs=\"<device>:@<pin>\"`"),
        );
        return None;
    }
    match prop(node, "kind") {
        Some(e) => {
            let k = v_str(ctx, e)?;
            if k != "max31865" || !module {
                let m = if module {
                    format!("rtd `{name}`: unknown kind `{k}`")
                } else {
                    format!("rtd `{name}`: the board file says which chip `from=` is; drop `kind=`")
                };
                ctx.err_help(
                    e.span().offset(),
                    m,
                    Some("a module is `kind=\"max31865\"`"),
                );
                return None;
            }
        }
        None if module => {
            ctx.err(off, format!("rtd `{name}` needs `kind=\"max31865\"`"));
            return None;
        }
        None => {}
    }
    let chip =
        req(ctx, node, if module { "cs" } else { "from" }).and_then(|e| parse::reference(ctx, e));
    let bus =
        req(ctx, node, "bus").and_then(|e| Some((v_str(ctx, e)?, ctx.origin(e.span().offset()))));
    let (mut wires, mut reference, mut mains_hz) = (None, None, DEFAULT_MAINS_HZ);
    let mut seen = Vec::new();
    let mut ok = true;
    for c in children(node) {
        if !once(ctx, &mut seen, c) {
            continue;
        }
        let one_of = |ctx: &mut Ctx<'_>, allowed: &[u8]| -> Option<u8> {
            let e = arg(ctx, c, 0, "the number")?;
            let v = v_finite(ctx, e)?;
            let hit = allowed.iter().copied().find(|a| f64::from(*a) == v);
            if hit.is_none() {
                let all: Vec<String> = allowed.iter().map(u8::to_string).collect();
                let cn = c.name().value();
                ctx.err(
                    e.span().offset(),
                    format!("`{cn}` {v}: expected one of {}", all.join(", ")),
                );
            }
            hit
        };
        match c.name().value() {
            "wires" => {
                shape(ctx, c, 1, &[], false);
                wires = one_of(ctx, &[2, 3, 4]);
                ok &= wires.is_some();
            }
            "mains-hz" => {
                shape(ctx, c, 1, &[], false);
                match one_of(ctx, &[50, 60]) {
                    Some(v) => mains_hz = v,
                    None => ok = false,
                }
            }
            "reference-ohm" => {
                reference = ranged(ctx, c, REFERENCE_OHM.0, REFERENCE_OHM.1);
                ok &= reference.is_some();
            }
            _ => {
                unknown_child(ctx, "rtd", c, CHILDREN);
                ok = false;
            }
        }
    }
    if !seen.iter().any(|s| s == "wires") {
        ctx.err_help(
            ctx.missing_at(node, "wires"),
            format!("rtd `{name}` needs `wires`: how many wires go to the sensor (2, 3 or 4)"),
            Some("a wrong number gives a wrong temperature; the board's or module's solder jumpers or switches must match it"),
        );
        ok = false;
    }
    if module && !seen.iter().any(|s| s == "reference-ohm") {
        ctx.err_help(
            ctx.missing_at(node, "reference-ohm"),
            format!("rtd `{name}` needs `reference-ohm`: the module's reference resistor"),
            Some("430 on most PT100 modules, 4300 on PT1000 ones; it is printed on the resistor"),
        );
        ok = false;
    }
    let (chip, bus, wires) = (chip?, bus?, wires?);
    ok.then(|| RawRtd {
        name,
        chip,
        module,
        bus,
        wires,
        reference,
        mains_hz,
        origin: ctx.origin(off),
    })
}

/// The board thermistors the sensors `refs` name, (device, thermistor): what
/// a heater or `temperature-sensor` reads. The full load and the firmware
/// view both select the channels with it.
pub(crate) fn thermistors_used<'a>(
    devices: &[crate::DeviceConfig],
    refs: impl Iterator<Item = &'a Ref>,
) -> Vec<(usize, String)> {
    refs.filter_map(|r| {
        let di = devices.iter().position(|d| d.name == r.device)?;
        let res = devices[di].board.resource(&r.resource)?;
        matches!(res.kind, ResourceKind::Thermistor(_)).then(|| (di, res.name.clone()))
    })
    .collect()
}

/// Resolve the `rtd` nodes, and every device's report channels (a device
/// whose rtds do not resolve has none, and an error). `motors`: (device, board motor, who uses it)
/// of every motor in use; `accels`: (device, board accelerometer) of every
/// one the config reads; `thermistors`: [`thermistors_used`].
#[allow(clippy::too_many_arguments)] // the config's facts, as the two callers have them
pub(crate) fn resolve(
    devices: &[crate::DeviceConfig],
    find_dev: &mut dyn FnMut(&mut Errs, &Ref) -> Option<usize>,
    claim: &mut dyn FnMut(&mut Errs, &Origin, usize, &str, String),
    spi_buses: &[SpiBusConfig],
    motors: &[(usize, String, String)],
    accels: &[crate::accelerometer::AccelerometerConfig],
    thermistors: &[(usize, String)],
    raw: Vec<RawRtd>,
    e: &mut Errs,
) -> (Vec<RtdConfig>, Vec<Channels>) {
    let mut out: Vec<RtdConfig> = Vec::new();
    for r in raw {
        let Some(di) = find_dev(e, &r.chip) else {
            continue;
        };
        let (dev, board) = (&devices[di].name, &devices[di].board);
        let who = format!("rtd `{}`", r.name);
        if board.mcu.is_linux() {
            e.at(
                &r.chip.origin,
                format!("{who}: device `{dev}` is a process of the host, which reads no rtd"),
                Some("wire the converter to a microcontroller board".into()),
            );
            continue;
        }
        let list: Vec<&str> = board
            .resources
            .iter()
            .filter(|x| matches!(x.kind, ResourceKind::Rtd(_)))
            .map(|x| x.name.as_str())
            .collect();
        let (chip, board_reference) = if r.module {
            match board.lookup(&r.chip.resource).map(|t| t.pin().cloned()) {
                Ok(Some(p)) => (format!("@{}", p.as_str()), None),
                Ok(None) => {
                    e.at(
                        &r.chip.origin,
                        format!("{who}: `{}` is not a single MCU pin", r.chip.resource),
                        Some("name a header signal pin or an MCU pin (`@PC9`)".into()),
                    );
                    continue;
                }
                Err(m) => {
                    e.at(&r.chip.origin, format!("{who}: {m}"), None);
                    continue;
                }
            }
        } else {
            match board.resource(&r.chip.resource).map(|x| &x.kind) {
                Some(ResourceKind::Rtd(d)) => (r.chip.resource.clone(), d.reference_ohm),
                _ => {
                    e.at(
                        &r.chip.origin,
                        format!(
                            "board `{}` has no rtd `{}`{}",
                            board.id,
                            r.chip.resource,
                            board.found(&r.chip.resource)
                        ),
                        Some(format!(
                            "{}rtds on this board: {}",
                            did_you_mean(&r.chip.resource, list.iter().copied()),
                            if list.is_empty() {
                                "none (a module: `kind=\"max31865\" cs=`)".to_string()
                            } else {
                                list.join(", ")
                            }
                        )),
                    );
                    continue;
                }
            }
        };
        let Some(sb) = spi_buses.iter().find(|b| b.name == r.bus.0) else {
            let names: Vec<&str> = spi_buses.iter().map(|b| b.name.as_str()).collect();
            e.at(
                &r.bus.1,
                format!(
                    "{who}: no spi-bus `{}` in the printer config{}",
                    r.bus.0,
                    e.found(&r.bus.0, "spi-bus")
                ),
                Some(format!(
                    "{}declare it: `spi-bus \"{}\" from=\"{dev}:<board spi-bus>\"`, or its pins",
                    did_you_mean(&r.bus.0, names.iter().copied()),
                    r.bus.0
                )),
            );
            continue;
        };
        if sb.device != di {
            e.at(
                &r.bus.1,
                format!("{who}: spi-bus `{}` is not on device `{dev}`", r.bus.0),
                None,
            );
            continue;
        }
        let Some(reference) = r.reference.or(board_reference.map(f64::from)) else {
            e.at(
                &r.origin,
                format!(
                    "{who}: board `{}` does not say its `reference-ohm`",
                    board.id
                ),
                Some("give it here".into()),
            );
            continue;
        };
        out.push(RtdConfig {
            name: r.name,
            device: di,
            index: 0,
            bus: r.bus.0,
            spec: RtdSpec {
                chip,
                wires: r.wires,
                mains_hz: r.mains_hz,
            },
            cs: String::new(),
            reference,
            origin: r.origin,
        });
    }
    let mut channels = vec![Channels::default(); devices.len()];
    for (di, d) in devices.iter().enumerate() {
        let mine: Vec<usize> = (0..out.len()).filter(|&i| out[i].device == di).collect();
        let used: Vec<&str> = thermistors
            .iter()
            .filter(|t| t.0 == di)
            .map(|t| t.1.as_str())
            .collect();
        let Some(&first) = mine.first() else {
            if let Ok(c) = Channels::new(&d.board, &used, &[]) {
                channels[di] = c;
            }
            continue;
        };
        let Some(bus) = spi_buses.iter().find(|b| b.name == out[first].bus) else {
            continue;
        };
        let at = out[first].origin.clone();
        if let Some(&o) = mine.iter().find(|&&i| out[i].bus != bus.name) {
            e.at(
                &out[o].origin,
                format!(
                    "rtd `{}`: device `{}` reads its rtds on one SPI bus (`{}`)",
                    out[o].name, d.name, bus.name
                ),
                None,
            );
            continue;
        }
        let shared = accels.iter().find(|a| {
            let on = match d.board.resource(&a.resource).map(|x| &x.kind) {
                Some(ResourceKind::Accelerometer(x)) => match &x.bus {
                    kiseki_board::model::DeviceBus::Spi { bus, .. } => bus_pins(&d.board, bus),
                    _ => None,
                },
                _ => None,
            };
            a.device == di && on.is_some_and(|p| p.iter().any(|x| bus.pins.contains(x)))
        });
        if let Some(a) = shared {
            e.at(
                &at,
                format!(
                    "rtd `{}`: spi-bus `{}` is accelerometer `{}`'s; an rtd needs wires of its own",
                    out[first].name, bus.name, a.name
                ),
                None,
            );
            continue;
        }
        let specs: Vec<RtdSpec> = mine.iter().map(|&i| out[i].spec.clone()).collect();
        let motors: Vec<(&str, String)> = motors
            .iter()
            .filter(|m| m.0 == di)
            .map(|m| (m.1.as_str(), m.2.clone()))
            .collect();
        let other = spi_buses
            .iter()
            .find(|b| b.device == di && b.name != bus.name)
            .map(SpiBusConfig::option_value);
        let made = kiseki_board::rtd::resolve(
            &d.board,
            &bus.option_value(),
            &specs,
            &used,
            &motors,
            other.as_deref(),
        );
        let made = match made {
            Ok(m) => m,
            Err(m) => {
                e.at(&at, format!("device `{}`: {m}", d.name), None);
                continue;
            }
        };
        channels[di] = made.channels;
        for (&i, c) in mine.iter().zip(made.chips) {
            let Some(index) = channels[di].index(&c.name) else {
                continue;
            };
            out[i].index = index;
            let (at, user) = (out[i].origin.clone(), format!("rtd `{}`", out[i].name));
            claim(e, &at, di, &c.cs, user);
            out[i].cs = c.cs;
        }
    }
    (out, channels)
}
