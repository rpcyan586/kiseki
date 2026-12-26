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
    resolve(b, bus, &parse_rtds(rtds).unwrap(), &used, None)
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

/// Five thermistor inputs leave no channel of the report.
#[test]
fn a_board_with_five_thermistors_has_no_channel_left() {
    for (b, bus) in [
        ("btt-octopus-v1.1-f446", "SPI1-BUS"),
        ("btt-manta-m8p-v2.0", "SPI3-BUS"),
    ] {
        let e = go(&board(b), bus, "@PC7=2w50", &[]).unwrap_err();
        assert!(e.contains("after the board's 5 thermistor inputs"), "{e}");
    }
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
    let many = "PT100=2w50,@PB3=2w50,@PB4=2w50,@PB5=2w50";
    assert!(e("SPI1-BUS", many).contains("a device reports 4 temperatures"));
    let shared = resolve(
        &ebb,
        "SPI1-BUS",
        &parse_rtds("PT100=2w50").unwrap(),
        &[],
        Some("SPI1-BUS"),
    );
    assert!(shared.unwrap_err().contains("shares wires"));
}
