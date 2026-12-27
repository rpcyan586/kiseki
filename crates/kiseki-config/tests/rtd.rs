// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The `rtd` node: what the full load and the firmware view make of it,
//! and that both refuse the same wiring.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]

use kiseki_board::build_options::OptionKey;
use kiseki_config::thermal::SensorInput;
use kiseki_config::{LoadOptions, PrinterConfig, firmware_options};
use std::path::PathBuf;

fn opts() -> LoadOptions {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../../configs/boards");
    LoadOptions {
        board_dirs: vec![PathBuf::from(root)],
        ..LoadOptions::default()
    }
}

fn write(test: &str, board: &str, extra: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("kiseki-rtd-{}-{test}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("printer.kdl");
    let head = format!(
        "format-version 1\ndevice \"main\" board=\"{board}\" {{ link \"usb\" id=\"x\"; }}\n"
    );
    std::fs::write(&p, head + extra + "\n").unwrap();
    p
}

/// The Ender 3 fixture with a second device `tool` of `board`, and `extra`
/// written for `main` on it; the heater of `extra` is a further one.
fn whole(test: &str, board: &str, extra: &str) -> PathBuf {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../../configs/printers");
    let base = std::fs::read_to_string(format!("{root}/ender3-skr-mini-test-fixture.kdl")).unwrap();
    let extra = extra
        .replace("main:", "tool:")
        .replace("heater \"hotend\"", "heater \"second\"");
    let p = write(test, board, "");
    let tool = format!("device \"tool\" board=\"{board}\" {{ link \"usb\" id=\"x\"; }}\n");
    std::fs::write(&p, format!("{base}\n{tool}{extra}")).unwrap();
    p
}

/// The heater [`heater`] makes, in a [`whole`] config.
fn second(c: &PrinterConfig) -> &kiseki_config::thermal::HeaterConfig {
    c.heaters.iter().find(|h| h.name == "second").unwrap()
}

const BUS: &str = "spi-bus \"rtd\" from=\"main:SPI1-BUS\"\n";
const RTD: &str = "rtd \"nozzle\" from=\"main:PT100\" bus=\"rtd\" { wires 2; }\n";

fn heater(ty: &str, max: u32) -> String {
    format!(
        "heater \"hotend\" output=\"main:HE0\" sensor=\"nozzle\" {{\n sensor-type \"{ty}\"\n max-temp {max}\n max-target 260\n control \"bang-bang\" {{ hysteresis 2; }}\n}}\n"
    )
}

/// The image options of the device, from the firmware view.
fn options(p: &std::path::Path) -> Result<Vec<(OptionKey, String)>, String> {
    let v = PrinterConfig::load_firmware(p, &opts()).map_err(|e| e.to_string())?;
    let d = firmware_options::derive(&v, v.devices.len() - 1)?;
    Ok(d.options.into_iter().map(|(k, v, _)| (k, v)).collect())
}

#[test]
fn a_board_rtd_feeds_a_heater() {
    let p = whole(
        "ok",
        "btt-ebb36-v1.2",
        &format!("{BUS}{RTD}{}", heater("pt100", 300)),
    );
    let c = PrinterConfig::load(&p, &opts()).unwrap();
    let h = second(&c);
    assert_eq!(h.input, SensorInput::Rtd { reference: 430.0 });
    // The board's thermistor is not used: the converter is the only channel.
    assert_eq!((h.sensor.index, h.sensor.name.as_str()), (0, "nozzle"));
    assert!((h.model(12, 16).raw(0.0) - 100.0 / 430.0 * 65_536.0).abs() < 1.0);
    let o = options(&p).unwrap();
    assert!(o.contains(&(OptionKey::RtdBus, "SPI1-BUS".into())), "{o:?}");
    assert!(o.contains(&(OptionKey::Rtd, "PT100=2w50".into())), "{o:?}");
    assert!(
        o.contains(&(OptionKey::Thermistors, "none".into())),
        "{o:?}"
    );
    assert!(!o.iter().any(|(k, _)| *k == OptionKey::SpiBus));
}

const OCTOPUS: &str = "btt-octopus-v1.1-f446";
/// A module on the Octopus's SPI header, whose wires reach no socket.
const MODULE: &str = "spi-bus \"rtd\" sck=\"main:@PB3\" miso=\"main:@PB4\" mosi=\"main:@PB5\"\n\
    rtd \"nozzle\" kind=\"max31865\" cs=\"main:@PA15\" bus=\"rtd\" { wires 3; reference-ohm 430; }\n";

fn sensor(name: &str, input: &str) -> String {
    format!(
        "temperature-sensor \"{name}\" sensor=\"main:{input}\" {{ sensor-type \"ntc-100k-3950\"; }}\n"
    )
}

/// On a board of five thermistor inputs the ones the config uses have the
/// first channels, in board order, whatever they are and however written;
/// the image's options say which, from both views.
#[test]
fn an_octopus_gives_its_channels_to_the_thermistors_used() {
    // T3 is written before T1; TB, T0 and T2 are not used.
    let text = format!(
        "{}{MODULE}{}{}",
        sensor("late", "T3"),
        heater("pt100", 300),
        sensor("early", "T1")
    );
    let p = whole("octo", OCTOPUS, &text);
    let c = PrinterConfig::load(&p, &opts()).unwrap();
    let dev = c.devices.len() - 1;
    let of = |n: &str| c.sensors.iter().find(|s| s.name == n).unwrap().sensor.index;
    assert_eq!(
        (of("early"), of("late"), second(&c).sensor.index),
        (0, 1, 2)
    );
    assert_eq!(c.channels[dev].thermistors(), ["T1", "T3"]);
    let o = options(&p).unwrap();
    assert!(
        o.contains(&(OptionKey::Thermistors, "T1,T3".into())),
        "{o:?}"
    );
    // What the build makes of those options, and the firmware view.
    let mut b = kiseki_board::build_options::BuildOptions::empty();
    o.iter().for_each(|(k, v)| b.set(*k, v.clone()));
    let built = kiseki_board::rtd::from_options(&c.devices[dev].board, &b);
    assert_eq!(built.unwrap().unwrap().channels, c.channels[dev]);
    let v = PrinterConfig::load_firmware(&p, &opts()).unwrap();
    assert_eq!(v.channels, c.channels);
    assert_eq!(c.firmware_view().channels, c.channels);
    // The other device has no rtd: its board's order, and no option.
    assert_eq!(c.channels[0].option_value(), None);

    // A thermistor added before them moves the channels: another image.
    let q = whole(
        "octo2",
        OCTOPUS,
        &format!("{text}{}", sensor("plate", "TB")),
    );
    let d = PrinterConfig::load(&q, &opts()).unwrap();
    assert_eq!(second(&d).sensor.index, 3);
    assert_ne!(c.expected_build(dev).hash, d.expected_build(dev).hash);
    // One more is a channel too many, in both views, and names them.
    let r = whole(
        "octo3",
        OCTOPUS,
        &format!("{text}{}{}", sensor("plate", "TB"), sensor("more", "T0")),
    );
    for e in [
        PrinterConfig::load(&r, &opts()).unwrap_err().to_string(),
        PrinterConfig::load_firmware(&r, &opts())
            .unwrap_err()
            .to_string(),
    ] {
        assert!(
            e.contains("(TB, T0, T1, T3, @PA15); a device reports 4"),
            "{e}"
        );
    }
}

/// The sockets' SPI lines are a TMC2209 module's address pins: refused
/// with a motor in use, allowed with none, and free on other wires.
#[test]
fn an_octopus_socket_bus_is_for_a_board_without_motors() {
    let sockets = "spi-bus \"rtd\" from=\"main:SPI1-BUS\"\n\
        rtd \"nozzle\" kind=\"max31865\" cs=\"main:@PE8\" bus=\"rtd\" { wires 3; reference-ohm 430; }\n";
    let motor = "stepper \"left\" motor=\"main:MOTOR3\" { rotation-distance 40; full-steps-per-rotation 200; microsteps 16; run-current 0.5; driver \"tmc2209\" sense-ohm=0.11; }\n";
    let view = |test: &str, text: String| {
        PrinterConfig::load_firmware(write(test, OCTOPUS, &text), &opts())
            .map_err(|e| e.to_string())
    };
    let e = view("sock1", format!("{sockets}{motor}")).unwrap_err();
    assert!(e.contains("motor `MOTOR3` (stepper `left`)"), "{e}");
    let v = view("sock2", sockets.into()).unwrap();
    let mut b = kiseki_board::build_options::BuildOptions::empty();
    for (k, val, _) in firmware_options::derive(&v, 0).unwrap().options {
        b.set(k, val);
    }
    let bus = kiseki_board::rtd::from_options(&v.devices[0].board, &b)
        .unwrap()
        .unwrap();
    assert_eq!(
        bus.chip_selects().count(),
        9,
        "the module's and eight sockets'"
    );
    view("sock3", format!("{MODULE}{motor}")).unwrap();
}

/// The reference resistor is the host's: the same image, other options.
#[test]
fn the_reference_changes_no_image_but_the_wires_do() {
    let hash = |test: &str, inner: &str| {
        let r = RTD.replace("wires 2;", inner);
        let p = whole(
            test,
            "btt-ebb36-v1.2",
            &format!("{BUS}{r}{}", heater("pt100", 300)),
        );
        let c = PrinterConfig::load(&p, &opts()).unwrap();
        let b = c.expected_build(c.devices.len() - 1);
        assert!(b.derived, "{:?}", b.error);
        b.hash
    };
    let base = hash("h1", "wires 2;");
    assert_eq!(base, hash("h2", "wires 2; reference-ohm 400; mains-hz 50;"));
    assert_ne!(base, hash("h3", "wires 3;"));
    assert_ne!(base, hash("h4", "wires 2; mains-hz 60;"));
}

/// The RP2040 reads one as the STM32 does.
#[test]
fn an_rp2040_reads_its_board_rtd() {
    let all = format!(
        "{}{RTD}{}",
        BUS.replace("SPI1", "SPI0"),
        heater("pt1000", 300)
    )
    .replace("wires 2;", "wires 2; reference-ohm 4300;");
    let p = whole("rp", "mellow-fly-sht36-v3", &all);
    let c = PrinterConfig::load(&p, &opts()).unwrap();
    assert_eq!(second(&c).sensor.index, 0);
    let o = options(&p).unwrap();
    assert!(o.contains(&(OptionKey::RtdBus, "SPI0-BUS".into())), "{o:?}");
}

/// The EBB36's ADXL345 wires, for a converter wired on beside it.
const ACCEL_BUS: &str = "spi-bus \"rtd\" from=\"main:SPI2-BUS\"\naccelerometer \"a\" from=\"main:ADXL345\" bus=\"rtd\"\n";
const MODULE_RTD: &str = "rtd \"nozzle\" kind=\"max31865\" cs=\"main:@PB3\" bus=\"rtd\" { wires 2; reference-ohm 430; }\n";

/// An accelerometer and a converter that name one `spi-bus` load, in both
/// views: the wires are the image's rtd bus, no second bus is opened, and
/// the accelerometer is read at a bit-banged bus's rates. The RP2040's
/// accelerometer alone has the `spi-bus` option, bit-banged all the same.
#[test]
fn an_accelerometer_and_an_rtd_share_one_bus() {
    let sht = "spi-bus \"rtd\" from=\"main:SPI0-BUS\"\n";
    let accel = "accelerometer \"a\" from=\"main:LIS2DW\" bus=\"rtd\"\n";
    let rp = "mellow-fly-sht36-v3";
    let get = |o: &[(OptionKey, String)], k| o.iter().find(|x| x.0 == k).map(|x| x.1.clone());
    for (i, (board, text, bus, chip, rtd)) in [
        (rp, format!("{sht}{accel}{RTD}"), "SPI0-BUS", "LIS2DW", true),
        (rp, format!("{sht}{accel}"), "SPI0-BUS", "LIS2DW", false),
        (
            "btt-ebb36-v1.2",
            format!("{ACCEL_BUS}{MODULE_RTD}"),
            "SPI2-BUS",
            "ADXL345",
            true,
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let p = whole(&format!("share{i}"), board, &text);
        let c = PrinterConfig::load(&p, &opts()).unwrap();
        assert!(c.accelerometers[0].bit_banged, "{board}");
        assert!(
            c.accelerometers[0]
                .rate_refusal(kiseki_proto::AccelRate::Hz3200)
                .is_some()
        );
        let o = options(&p).unwrap();
        assert_eq!(get(&o, OptionKey::Accelerometer).as_deref(), Some(chip));
        let (on, off) = if rtd {
            (OptionKey::RtdBus, OptionKey::SpiBus)
        } else {
            (OptionKey::SpiBus, OptionKey::RtdBus)
        };
        assert_eq!(get(&o, on).as_deref(), Some(bus), "{o:?}");
        assert_eq!(get(&o, off), None, "{o:?}");
    }
}

/// Wiring refused by the config check and by the firmware view alike.
#[test]
fn wiring_refusals_agree() {
    let ebb = "btt-ebb36-v1.2";
    let accel = "accelerometer \"a\" from=\"main:ADXL345\" bus=\"rtd\"\n";
    let zero = "sovol-zero-main";
    let zbus = "spi-bus \"rtd\" from=\"main:DRV-SPI-BUS\"\n";
    let module = "rtd \"nozzle\" kind=\"max31865\" cs=\"main:@PE15\" bus=\"rtd\" { wires 3; reference-ohm 430; }\n";
    for (i, (board, text, want)) in [
        (ebb, RTD.to_string(), "no spi-bus `rtd`"),
        (ebb, format!("{BUS}{}", RTD.replace("PT100", "NOPE")), "has no rtd `NOPE`"),
        (ebb, format!("{BUS}{}", RTD.replace("wires 2;", "")), "needs `wires`"),
        (ebb, format!("{BUS}{}", RTD.replace("wires 2", "wires 5")), "expected one of 2, 3, 4"),
        (ebb, format!("{BUS}{}", RTD.replace("wires 2;", "wires 2; mains-hz 55;")), "expected one of 50, 60"),
        (ebb, format!("{}{RTD}", BUS.replace("SPI1", "SPI2")), "is on board spi-bus `SPI1-BUS`"),
        (ebb, format!("{BUS}{RTD}{accel}"), "is not the bus the sensor is on"),
        (ebb, format!("{BUS}{RTD}spi-bus \"other\" from=\"main:SPI1-BUS\"\n"), "already named by spi-bus `rtd`"),
        (ebb, format!("{ACCEL_BUS}spi-bus \"m\" sck=\"main:@PB10\" miso=\"main:@PB2\" mosi=\"main:@PB11\"\n{}", MODULE_RTD.replace("\"rtd\"", "\"m\"")), "chips on the same wires name the same `spi-bus`"),
        (ebb, format!("{ACCEL_BUS}{}", MODULE_RTD.replace("PB3", "PB12")), "used twice"),
        (zero, format!("{zbus}{}", module.replace(" reference-ohm 430;", "")), "needs `reference-ohm`"),
        (OCTOPUS, format!("{MODULE}{}", ["TB", "T0", "T1", "T2"].map(|t| sensor(t, t)).concat()), "5 temperatures on a device with an rtd (TB, T0, T1, T2, @PA15)"),
        (ebb, format!("{BUS}{RTD}temperature-sensor \"c\" sensor=\"main:PT100\" {{ sensor-type \"pt100\"; }}\n"), "needs an `rtd` node"),
    ]
    .into_iter()
    .enumerate()
    {
        let p = write(&format!("w{i}"), board, &text);
        let full = PrinterConfig::load(&p, &opts()).unwrap_err().to_string();
        let view = PrinterConfig::load_firmware(&p, &opts()).unwrap_err().to_string();
        assert!(full.contains(want), "full, {want}: {full}");
        assert!(view.contains(want), "firmware, {want}: {view}");
    }
}

/// A motor in use on the wires is refused by name, in both.
#[test]
fn a_motor_on_the_wires_is_named() {
    let b =
        kiseki_board::Board::load(opts().board_dirs[0].join("sovol-zero-main.board.kdl")).unwrap();
    let motor = b
        .steppers()
        .find(|(_, s)| s.driver.as_ref().is_some_and(|d| d.spi.is_some()))
        .unwrap()
        .0
        .name
        .clone();
    let text = format!(
        "spi-bus \"rtd\" from=\"main:DRV-SPI-BUS\"\nrtd \"r\" kind=\"max31865\" cs=\"main:@PE15\" bus=\"rtd\" {{ wires 3; reference-ohm 430; }}\nstepper \"left\" motor=\"main:{motor}\" {{ rotation-distance 40; full-steps-per-rotation 200; microsteps 16; run-current 0.5; driver bus=\"rtd\"; }}\n"
    );
    let p = write("motor", "sovol-zero-main", &text);
    let e = PrinterConfig::load_firmware(&p, &opts())
        .unwrap_err()
        .to_string();
    let want = format!("motor `{motor}` (stepper `left`)");
    assert!(e.contains(&want), "{e}");
}

#[test]
fn sensors_that_do_not_fit_the_reference_are_refused() {
    for (i, (ty, max, inner, want)) in [
        (
            "pt1000",
            300,
            "wires 2;",
            "beyond 98 % of the rtd's 430 Ω reference",
        ),
        (
            "pt100",
            300,
            "wires 2; reference-ohm 4300;",
            "which is a PT1000's",
        ),
        ("epcos-b57560g104f", 300, "wires 2;", "is a thermistor"),
    ]
    .into_iter()
    .enumerate()
    {
        let r = RTD.replace("wires 2;", inner);
        let text = format!("{BUS}{r}{}", heater(ty, max));
        let p = whole(&format!("s{i}"), "btt-ebb36-v1.2", &text);
        let e = PrinterConfig::load(&p, &opts()).unwrap_err().to_string();
        assert!(e.contains(want), "{e}");
    }
    let p = whole("none", "btt-ebb36-v1.2", &heater("pt100", 300));
    let e = PrinterConfig::load(&p, &opts()).unwrap_err().to_string();
    assert!(e.contains("no rtd named `nozzle`"), "{e}");
}

/// A converter feeds one heater or temperature sensor, as a thermistor
/// does: a second one is refused by name.
#[test]
fn a_converter_already_read_is_refused() {
    let h = heater("pt100", 300);
    let second = h
        .replace("heater \"hotend\"", "heater \"third\"")
        .replace("main:HE0", "main:HE1");
    let probe = |n: &str| {
        format!("temperature-sensor \"{n}\" sensor=\"nozzle\" {{ sensor-type \"pt100\"; }}\n")
    };
    let ntc = |t: &str| {
        t.replace("nozzle", "main:T0")
            .replace("pt100", "ntc-100k-3950")
            .replace("max-temp 300", "max-temp 280")
    };
    for (i, (text, users)) in [
        (
            format!("{h}{second}"),
            ["heater `third`", "heater `second`"],
        ),
        (
            format!("{h}{}", probe("s")),
            ["temperature-sensor `s`", "heater `second`"],
        ),
        (
            format!("{}{}", probe("s"), probe("t")),
            ["temperature-sensor `t`", "temperature-sensor `s`"],
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let load = |test: &str, text: &str| {
            let p = whole(&format!("{test}{i}"), OCTOPUS, text);
            let r = PrinterConfig::load(&p, &opts());
            r.err().map_or_else(String::new, |e| e.to_string())
        };
        // The rule of a thermistor's pin, and the same for a converter.
        let e = load("shared-ntc", &ntc(&text));
        let [a, b] = users;
        let by = format!("is used twice: by {a} and by {b}");
        assert!(e.contains(&by), "{e}");
        let e = load("shared-rtd", &format!("{MODULE}{text}"));
        assert!(e.contains(&format!("rtd `nozzle` {by}")), "{e}");
    }
}

/// Two `rtd` nodes on one converter or one chip select are refused, in both
/// views.
#[test]
fn two_rtds_on_one_chip_select_are_refused() {
    let ebb = "btt-ebb36-v1.2";
    let again = |t: &str| t.replace("rtd \"nozzle\"", "rtd \"other\"");
    let module = MODULE.lines().last().unwrap();
    // The board converter's own chip select, as a module's.
    let b = kiseki_board::Board::load(opts().board_dirs[0].join(format!("{ebb}.board.kdl")));
    let Some(kiseki_board::model::ResourceKind::Rtd(d)) =
        b.unwrap().resource("PT100").map(|r| r.kind.clone())
    else {
        panic!("no PT100")
    };
    let kiseki_board::model::DeviceBus::Spi { cs, .. } = d.bus else {
        panic!("not on SPI")
    };
    let on_cs = format!(
        "rtd \"other\" kind=\"max31865\" cs=\"main:@{}\" bus=\"rtd\" {{ wires 2; reference-ohm 430; }}\n",
        cs.as_str()
    );
    for (i, (board, text)) in [
        (ebb, format!("{BUS}{RTD}{}", again(RTD))),
        (ebb, format!("{BUS}{RTD}{on_cs}")),
        (OCTOPUS, format!("{MODULE}{}\n", again(module))),
    ]
    .into_iter()
    .enumerate()
    {
        let p = write(&format!("cs{i}"), board, &text);
        for e in [
            PrinterConfig::load(&p, &opts()).unwrap_err().to_string(),
            PrinterConfig::load_firmware(&p, &opts())
                .unwrap_err()
                .to_string(),
        ] {
            assert!(e.contains("is used twice"), "{i}: {e}");
        }
    }
}

/// The summary words a thermistor as before there were converters, which
/// people may read by script.
#[test]
fn the_summary_keeps_its_words_for_a_thermistor() {
    let text = format!("{MODULE}{}{}", heater("pt100", 300), sensor("s", "T1"));
    let p = whole("summary", OCTOPUS, &text);
    let s = PrinterConfig::load(&p, &opts()).unwrap().summary();
    for want in [
        "sensor main:TH0 (ADC 0) ",
        " on 4700 Ω pull-up, ",
        "temperature-sensor s: tool:T1 (ADC 0) ntc-100k-3950 on 4700 Ω pull-up, valid ",
        "sensor tool:nozzle (channel 1) pt100 on an rtd converter with a 430 Ω reference, ",
    ] {
        assert!(s.contains(want), "{want}\n{s}");
    }
}
