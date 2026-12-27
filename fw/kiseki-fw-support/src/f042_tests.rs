// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

use super::*;
use kiseki_board::Board;
use kiseki_board::build_options::device_choices;
use std::path::{Path, PathBuf};

fn board_file() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../configs/boards/cartographer-v3.board.kdl")
}

fn options(link: &str) -> BuildOptions {
    let mut o = BuildOptions::empty();
    o.set(OptionKey::Link, link);
    o.set(OptionKey::I2cBus, "LDC-I2C-BUS");
    o.set(OptionKey::Neopixel, "off");
    o.set(OptionKey::Log, "off");
    o
}

fn table(board: &Board, o: &BuildOptions) -> Result<F042, String> {
    f042(&board.resolve(&device_choices(o).unwrap()).unwrap(), o)
}

/// The Cartographer's board file with `from` replaced by `to`.
fn altered(name: &str, from: &str, to: &str) -> Board {
    let text = std::fs::read_to_string(board_file()).unwrap();
    assert!(text.contains(from), "{from}");
    let dir = std::env::temp_dir().join(format!("kiseki-f042-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("t.board.kdl");
    std::fs::write(&file, text.replace(from, to)).unwrap();
    let b = Board::load(&file).unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
    b
}

#[test]
fn the_cartographers_pins_and_clocks() {
    let b = Board::load(board_file()).unwrap();
    let can = table(&b, &options("can")).unwrap();
    assert_eq!(
        can,
        F042 {
            can: true,
            can_bitrate: 1_000_000,
            pll_mul: 2,
            clkin_div: 2,
            // PA15 low enables the LDC1612, PA1 high the transceiver.
            probe_hold: Some((0, 15, false)),
            link_hold: Some((0, 1, true)),
            bus_index: 0,
            accel_cs: None,
        }
    );
    let usb = table(&b, &options("usb")).unwrap();
    assert_eq!((usb.can, usb.link_hold), (false, Some((0, 1, false))));
    assert_eq!(SYSCLK_HZ / can.clkin_div, 24_000_000);
    assert!(can.source().contains("CAN_BITRATE: u32 = 1000000;"));
    assert!(!usb.source().contains("CAN_BITRATE"));
}

#[test]
fn what_the_image_cannot_do_is_refused() {
    let b = Board::load(board_file()).unwrap();
    for (key, value) in [
        (OptionKey::StepOutput, "burst"),
        (OptionKey::Accelerometer, "X"),
        // Its bus is not declared.
        (OptionKey::Accelerometer, "ADXL345"),
        // A bus nothing in the image reads.
        (OptionKey::SpiBus, "ACCEL-SPI-BUS"),
        (OptionKey::Watchdog, "off"),
        (OptionKey::StatusPin, "PB5"),
        (OptionKey::Neopixel, "board"),
        (OptionKey::Log, "on"),
        (OptionKey::CanBitrate, "999999"),
        (OptionKey::I2cBus, "PB6,PB7"),
    ] {
        let mut o = options("can");
        o.set(key, value);
        assert!(table(&b, &o).is_err(), "{} {value}", key.file_name());
    }
    let mut none = BuildOptions::empty();
    none.set(OptionKey::Link, "usb");
    assert!(table(&b, &none).unwrap_err().contains("declare its bus"));
}

#[test]
fn a_board_the_image_does_not_fit_is_refused() {
    for (n, (from, to, why)) in [
        (
            "hz=24_000_000           //",
            "hz=16_000_000 //",
            "clock-out",
        ),
        ("clock-out \"PB4\"", "clock-out \"PB0\"", "clock-out"),
        ("hse-hz 24_000_000", "hse-hz 25_000_000", "hse-hz"),
        ("hse-hz 24_000_000", "", "hse-hz"),
        ("offset=0x2000", "offset=0x1000", "Katapult"),
        ("\"katapult\"", "\"sd-card\"", "Katapult"),
        ("scl=\"PB6\" sda=\"PB7\"", "scl=\"PB8\" sda=\"PB7\"", "I2C1"),
        (
            "can \"CAN\" rx=\"PA11\" tx=\"PA12\"",
            "can \"CAN\" rx=\"PB8\" tx=\"PB9\"",
            "PA11",
        ),
        (
            "led \"STATUS\" pin=\"PB5\" active-low=#false",
            "thermistor \"T\" pin=\"PA4\" pullup-ohm=10000",
            "thermistor",
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let e = table(&altered(&n.to_string(), from, to), &options("can")).unwrap_err();
        assert!(e.contains(why), "{to}: {e}");
    }
}

fn with_accelerometer(link: &str) -> BuildOptions {
    let mut o = options(link);
    o.set(OptionKey::SpiBus, "ACCEL-SPI-BUS");
    o.set(OptionKey::Accelerometer, "ADXL345");
    o
}

#[test]
fn the_accelerometer_is_in_the_image_when_asked_for() {
    let b = Board::load(board_file()).unwrap();
    for link in ["can", "usb"] {
        let with = table(&b, &with_accelerometer(link)).unwrap();
        let without = table(&b, &options(link)).unwrap();
        // PA3.
        assert_eq!(with.accel_cs, Some((0, 3)));
        assert!(with.source().contains("ACCEL_CS: (u8, u8) = (0, 3);"));
        assert!(!without.source().contains("ACCEL_CS"));
        assert_eq!(
            F042 {
                accel_cs: None,
                ..with
            },
            without
        );
    }
}

#[test]
fn an_accelerometer_the_image_cannot_read_is_refused() {
    for (n, (from, to, why)) in [
        ("sck=\"PA5\"", "sck=\"PB3\"", "SPI1, PA5"),
        ("peripheral=\"SPI1\"", "peripheral=\"none\"", "SPI1, PA5"),
        ("kind=\"adxl345\"", "kind=\"lis2dw12\"", "ADXL345 only"),
        ("cs=\"PA3\"", "cs=\"PF0\"", "port A or B"),
    ]
    .into_iter()
    .enumerate()
    {
        let b = altered(&format!("accel-{n}"), from, to);
        let e = table(&b, &with_accelerometer("can")).unwrap_err();
        assert!(e.contains(why), "{to}: {e}");
        // An image without it does not mind.
        assert!(table(&b, &options("can")).is_ok(), "{to}");
    }
}

/// Its four pins are in the board file's conflict check.
#[test]
fn the_accelerometers_pins_are_its_own() {
    let text = std::fs::read_to_string(board_file()).unwrap();
    for pin in ["PA3", "PA5", "PA6", "PA7"] {
        let dir = std::env::temp_dir().join(format!("kiseki-f042-{}-{pin}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("t.board.kdl");
        let led = "led \"STATUS\" pin=\"PB5\"";
        assert!(text.contains(led));
        let twice = text.replace(led, &format!("led \"STATUS\" pin=\"{pin}\""));
        std::fs::write(&file, twice).unwrap();
        let e = Board::load(&file).unwrap_err().to_string();
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(e.contains(pin), "{pin}: {e}");
    }
}
