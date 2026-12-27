// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Tests of the RTD bus rules against the boards in `configs/boards/`.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]

use super::*;

fn board(name: &str) -> Board {
    let p = format!(
        "{}/../../configs/boards/{name}.board.kdl",
        env!("CARGO_MANIFEST_DIR")
    );
    Board::load(std::path::Path::new(&p)).unwrap()
}

fn go(b: &Board, bus: &str, rtds: &str, used: &[&str]) -> Result<RtdBus, String> {
    let used: Vec<(&str, String)> = used.iter().map(|m| (*m, "stepper `s`".into())).collect();
    resolve(b, bus, &parse_rtds(rtds).unwrap(), &[], &used, None, None)
}

#[test]
fn values_parse_and_render() {
    let v = " PT100 = 2w50 , @PC9=3w60";
    assert_eq!(render_rtds(&parse_rtds(v).unwrap()), "PT100=2w50,@PC9=3w60");
    for bad in [
        "PT100",
        "PT100=5w50",
        "PT100=2w55",
        "=2w50",
        "A=2w50,A=3w50",
    ] {
        assert!(parse_rtds(bad).is_err(), "{bad}");
    }
}

/// The boards' own converters, and the other chip on the SHT36's wires.
#[test]
fn board_converters_resolve() {
    let r = go(&board("btt-ebb36-v1.2"), "SPI1-BUS", "PT100=2w50", &[]).unwrap();
    assert_eq!(r.pins, ["PA5", "PA6", "PA7"]);
    assert_eq!((r.chips[0].cs.as_str(), r.idle_cs.len()), ("PA4", 0));
    let r = go(&board("mellow-fly-sht36-v3"), "SPI0-BUS", "PT100=4w50", &[]).unwrap();
    assert_eq!(r.chips[0].cs, "GPIO17");
    let idle: Vec<&str> = r.idle_cs.iter().map(|c| c.1.as_str()).collect();
    assert_eq!(idle, ["GPIO12"]);
}

/// The SHT36's accelerometer in use on the converter's wires: its chip
/// select is no longer an idle one, and still one of the bus's. An
/// accelerometer on other wires changes nothing; one on some of the wires
/// is refused, as is a converter on its chip select.
#[test]
fn an_accelerometer_in_use_shares_the_wires() {
    use crate::build_options::{BuildOptions, OptionKey};
    let b = board("mellow-fly-sht36-v3");
    let with = |b: &Board, bus: &str, rtds: &str, accel| {
        resolve(b, bus, &parse_rtds(rtds).unwrap(), &[], &[], None, accel)
    };
    let r = with(&b, "SPI0-BUS", "PT100=4w50", Some("LIS2DW")).unwrap();
    assert_eq!(r.accelerometer, Some(("LIS2DW".into(), "GPIO12".into())));
    assert!(r.idle_cs.is_empty(), "{r:?}");
    assert_eq!(r.chip_selects().collect::<Vec<_>>(), ["GPIO17", "GPIO12"]);

    let mut o = BuildOptions::empty();
    o.set(OptionKey::RtdBus, "SPI0-BUS");
    o.set(OptionKey::Rtd, "PT100=4w50");
    o.set(OptionKey::Thermistors, "none");
    o.set(OptionKey::Accelerometer, "LIS2DW");
    assert_eq!(from_options(&b, &o).unwrap(), Some(r));

    let ebb = board("btt-ebb36-v1.2");
    let r = with(&ebb, "SPI1-BUS", "PT100=2w50", Some("ADXL345")).unwrap();
    assert_eq!(r.accelerometer, None);
    let r = with(&ebb, "SPI2-BUS", "@PB3=2w50", Some("ADXL345")).unwrap();
    assert_eq!(r.accelerometer, Some(("ADXL345".into(), "PB12".into())));
    let e = with(&ebb, "@PB10,@PB3,@PB4", "@PB5=2w50", Some("ADXL345")).unwrap_err();
    assert!(
        e.contains("all three or none") || e.contains("is the board's"),
        "{e}"
    );
    let e = with(&ebb, "SPI2-BUS", "@PB12=2w50", Some("ADXL345")).unwrap_err();
    assert!(e.contains("used twice"), "{e}");
}

/// Wires that reach a driver in use are refused, by board bus and by
/// pins; with every such motor unused the drivers' chip selects are held.
#[test]
fn a_motor_in_use_on_the_wires_is_refused() {
    let b = board("sovol-zero-main");
    let motor = b
        .steppers()
        .find(|(_, s)| s.driver.as_ref().is_some_and(|d| d.spi.is_some()))
        .unwrap()
        .0
        .name
        .clone();
    for bus in ["DRV-SPI-BUS", "@PB4,@PB5,@PB6"] {
        assert!(!go(&b, bus, "@PE15=2w50", &[]).unwrap().idle_cs.is_empty());
        let e = go(&b, bus, "@PE15=2w50", &[&motor]).unwrap_err();
        assert!(e.contains(&format!("motor `{motor}` (stepper `s`)")), "{e}");
    }
}

/// Without a converter the channels are the board's thermistors in board
/// order, used or not, and there is no option.
#[test]
fn without_a_converter_nothing_is_selected() {
    let b = board("btt-octopus-v1.1-f446");
    let c = Channels::new(&b, &["T2"], &[]).unwrap();
    assert_eq!(c.thermistors(), ["TB", "T0", "T1", "T2", "T3"]);
    assert_eq!(c.option_value(), None);
    for t in c.thermistors() {
        assert_eq!(c.index(t), b.thermal_index(t));
    }
}

/// With one, only the thermistors used have a channel, in board order
/// whatever the order they are given in, then the converters.
#[test]
fn a_converter_follows_the_thermistors_used() {
    let b = board("btt-octopus-v1.1-f446");
    let c = Channels::new(&b, &["T3", "T1", "T3"], &["@PE8", "@PE9"]).unwrap();
    let at = |n: &str| c.index(n);
    assert_eq!(
        (at("T1"), at("T3"), at("@PE8"), at("@PE9")),
        (Some(0), Some(1), Some(2), Some(3))
    );
    assert_eq!((at("TB"), at("T0"), at("T2")), (None, None, None));
    assert_eq!(c.option_value().as_deref(), Some("T1,T3"));
    let none = Channels::new(&b, &[], &["@PE8"]).unwrap();
    assert_eq!(
        (none.index("@PE8"), none.option_value().as_deref()),
        (Some(0), Some("none"))
    );
    let e = Channels::new(&b, &["TB", "T0", "T1", "T2"], &["@PE8"]).unwrap_err();
    assert!(
        e.contains("5 temperatures") && e.contains("TB, T0, T1, T2, @PE8"),
        "{e}"
    );
    assert!(Channels::new(&b, &["NOPE"], &["@PE8"]).is_err());
}

/// The build's side: the same channels from the options, and every
/// incomplete or reordered set refused.
#[test]
fn an_image_takes_its_channels_from_the_options() {
    use crate::build_options::{BuildOptions, OptionKey};
    let b = board("btt-octopus-v1.1-f446");
    let go = |th: Option<&str>, rtd: Option<&str>| {
        let mut o = BuildOptions::empty();
        o.set(OptionKey::RtdBus, "@PB3,@PB4,@PB5");
        if let Some(t) = th {
            o.set(OptionKey::Thermistors, t);
        }
        if let Some(r) = rtd {
            o.set(OptionKey::Rtd, r);
        }
        from_options(&b, &o)
    };
    let r = go(Some("T1,T3"), Some("@PE8=3w50")).unwrap().unwrap();
    assert_eq!(
        r.channels,
        Channels::new(&b, &["T3", "T1"], &["@PE8"]).unwrap()
    );
    let none = go(Some("none"), Some("@PE8=3w50")).unwrap().unwrap();
    assert!(none.channels.thermistors().is_empty());
    for bad in ["T3,T1", "T1,T1", "T1,NOPE"] {
        assert!(go(Some(bad), Some("@PE8=3w50")).is_err(), "{bad}");
    }
    assert!(
        go(None, Some("@PE8=3w50"))
            .unwrap_err()
            .contains("go together")
    );
    assert!(go(Some("T1"), None).unwrap_err().contains("go together"));
    assert_eq!(from_options(&b, &BuildOptions::empty()), Ok(None));
}

#[test]
fn refusals() {
    let ebb = board("btt-ebb36-v1.2");
    let e = |bus: &str, rtds: &str| go(&ebb, bus, rtds, &[]).unwrap_err();
    assert!(e("SPI2-BUS", "PT100=2w50").contains("is on board spi-bus `SPI1-BUS`"));
    assert!(e("NOPE", "PT100=2w50").contains("no spi-bus `NOPE`"));
    assert!(e("SPI1-BUS", "@PA6=2w50").contains("used twice"));
    assert!(e("SPI1-BUS", "@GPIO3=2w50").contains("has no GPIO pin"));
    assert!(e("SPI1-BUS", "@PA13=2w50").contains("PA13"));
    let heater = ebb
        .resources
        .iter()
        .find_map(|r| match &r.kind {
            ResourceKind::Heater(o) => Some(o.pin.as_str().to_string()),
            _ => None,
        })
        .unwrap();
    assert!(e("SPI1-BUS", &format!("@{heater}=2w50")).contains("is the board's"));
    let many = "PT100=2w50,@PB3=2w50,@PB4=2w50,@PB5=2w50,@PB6=2w50";
    assert!(e("SPI1-BUS", many).contains("5 temperatures"));
    let shared = resolve(
        &ebb,
        "SPI1-BUS",
        &parse_rtds("PT100=2w50").unwrap(),
        &[],
        &[],
        Some("SPI1-BUS"),
        None,
    );
    assert!(shared.unwrap_err().contains("shares wires"));
}
