// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The `quad-gantry-level` node (`docs/config.md` "Quad gantry level"):
//! its points, its checks and its lines in the config check.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]

use kiseki_config::{Diagnostic, LoadOptions, PrinterConfig};
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn load(test: &str, edits: &[(&str, &str)]) -> Result<PrinterConfig, Vec<Diagnostic>> {
    load_file(test, "sovol-sv08-burst-groups.kdl", edits)
}

fn load_file(
    test: &str,
    file: &str,
    edits: &[(&str, &str)],
) -> Result<PrinterConfig, Vec<Diagnostic>> {
    let mut t = std::fs::read_to_string(root().join("configs/sim").join(file)).unwrap();
    for (a, b) in edits {
        assert!(t.contains(a), "{a}");
        t = t.replacen(a, b, 1);
    }
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("qgl-{test}"));
    std::fs::create_dir_all(&dir).unwrap();
    let f = dir.join("p.kdl");
    std::fs::write(&f, t).unwrap();
    PrinterConfig::load(
        f,
        &LoadOptions {
            board_dirs: vec![root().join("configs/boards")],
            include_dirs: vec![root().join("configs/sim")],
            ..Default::default()
        },
    )
    .map_err(|e| e.0)
}

/// The messages of a config that must not load.
fn refused(test: &str, edits: &[(&str, &str)]) -> Vec<String> {
    match load(test, edits) {
        Ok(_) => panic!("{test}: loaded"),
        Err(e) => e.into_iter().map(|d| d.message).collect(),
    }
}

const POINTS: &str =
    "margin 15\n    point 20 30\n    point 330 320\n    point 25 310\n    point 325 35";

#[test]
fn default_points_are_the_margin_inside_the_bed() {
    let c = load("default", &[]).unwrap();
    let q = c.gantry_level.clone().unwrap();
    assert_eq!(
        q.points,
        [(15.0, 15.0), (15.0, 335.0), (335.0, 335.0), (335.0, 15.0)]
    );
    assert!(q.default_points);
    let names = q.motors.map(|i| c.steppers[i].name.clone());
    assert_eq!(names, ["z1", "z2", "z3", "z4"]);
    let s = c.summary();
    for line in [
        "quad-gantry-level: gantry X-10..360 Y-10..360, motors front-left z1, back-left z2, back-right z3, front-right z4\n",
        "quad-gantry-level: the probe measures at front-left X15 Y15, back-left X15 Y335, back-right X335 Y335, front-right X335 Y15 (from `bed-bounds`, `margin` and what the probe can reach)\n",
        "quad-gantry-level: tolerance 0.025 mm, at most 10 corrections of up to 1 mm per corner, first pass at Z10 down to 5 mm below the expected bed\n",
    ] {
        assert!(s.contains(line), "{s}");
    }
}

#[test]
fn default_points_stop_where_the_probe_does() {
    // The probe 40 mm right of and 25 mm in front of the nozzle: it
    // reaches X40..390 and Y-25..325.
    let c = load(
        "clamp",
        &[
            ("probe-offset x=0 y=0", "probe-offset x=40 y=-25"),
            ("position 0\n        speed 8", "position 2\n        speed 8"),
        ],
    )
    .unwrap();
    assert_eq!(
        c.gantry_level.unwrap().points,
        [(40.0, 15.0), (40.0, 325.0), (335.0, 325.0), (335.0, 15.0)]
    );
}

#[test]
fn own_points_go_to_their_corners_and_need_no_bed_bounds() {
    let bounds = "bed-bounds {\n    min 0 0\n    max 350 350\n}\n";
    let c = load("own", &[("margin 15", POINTS), (bounds, "")]).unwrap();
    let q = c.gantry_level.clone().unwrap();
    assert_eq!(
        q.points,
        [(20.0, 30.0), (25.0, 310.0), (330.0, 320.0), (325.0, 35.0)]
    );
    assert!(c.summary().contains("(the config's `point`s)"));
}

#[test]
fn refusals() {
    let tilt = "z-tilt {\n    pivot \"z1\" -10 -10\n    pivot \"z2\" -10 360\n    pivot \"z3\" 360 360\n    pivot \"z4\" 360 -10\n    point 30 30\n    point 30 320\n    point 320 320\n    point 320 30\n    tolerance 0.025\n}\nquad-gantry-level {";
    /// The test's name, its edits, the message expected.
    type Case<'a> = (&'a str, &'a [(&'a str, &'a str)], &'a str);
    let cases: &[Case<'_>] = &[
        (
            "both",
            &[("quad-gantry-level {", tilt)],
            "has a `z-tilt` too",
        ),
        (
            "three",
            &[("z \"z1\" \"z2\" \"z3\" \"z4\"", "z \"z1\" \"z2\" \"z3\"")],
            "exactly four Z motors, one per corner of the gantry",
        ),
        (
            "missing",
            &[("    back-right \"z3\"\n", "")],
            "needs a `back-right` child",
        ),
        (
            "twice",
            &[("back-right \"z3\"", "back-right \"z2\"")],
            "`z2` is at both back-left and back-right",
        ),
        (
            "not-z",
            &[("back-left \"z2\"", "back-left \"belt-a\"")],
            "back-left: stepper `belt-a` does not drive Z",
        ),
        (
            "unknown",
            &[("front-right \"z4\"", "front-right \"z5\"")],
            "front-right: no stepper named `z5`",
        ),
        (
            "order",
            &[("gantry-min -10 -10", "gantry-min 370 -10")],
            "must be below gantry-max",
        ),
        (
            "narrow",
            &[("margin 15", "margin 100")],
            "less than half the gantry's width",
        ),
        (
            "count",
            &[("margin 15", "point 20 20\n point 20 300")],
            "2 `point`s; exactly four are needed",
        ),
        (
            "corner",
            &[(
                "margin 15",
                "point 20 20\n point 20 300\n point 300 300\n point 320 320",
            )],
            "two points are nearest the back-right corner",
        ),
        (
            "tolerance",
            &[("tolerance 0.025", "tolerance 0.01")],
            "tolerance 0.01 is below the probing sample-tolerance 0.02",
        ),
        (
            "low",
            &[("margin 15", "margin 15\n travel-height 5.5")],
            "travel-height 5.5 is only 5.5 mm above the bed, less than max-depth 5 plus 1 mm",
        ),
        (
            "trigger",
            &[(
                "position 0\n        speed 8",
                "position 4.5\n        speed 8",
            )],
            "above the probe's trigger position 4.5",
        ),
        (
            "top",
            &[("position-max 340", "position-max 19")],
            "above position-max 19",
        ),
    ];
    for (name, edits, want) in cases {
        let e = refused(name, edits);
        assert!(e.iter().any(|m| m.contains(want)), "{name}: {e:#?}");
    }
    // Points the probe cannot use are refused, never moved.
    let e = refused(
        "reach",
        &[
            ("margin 15", POINTS),
            ("probe-offset x=0 y=0", "probe-offset x=40 y=0"),
        ],
    );
    assert!(
        e.iter()
            .any(|m| m.contains("the probe cannot reach point X20 Y30")),
        "{e:#?}"
    );
    let e = refused(
        "outside",
        &[("margin 15", POINTS), ("max 350 350", "max 325 350")],
    );
    assert!(
        e.iter()
            .any(|m| m.contains("point X330 Y320 is outside `bed-bounds`")),
        "{e:#?}"
    );
    // A diamond spans enough but says next to nothing about a twist.
    let e = refused(
        "diamond",
        &[
            ("gantry-min -10 -10", "gantry-min 0 0"),
            ("gantry-max 360 360", "gantry-max 350 350"),
            (
                "margin 15",
                "point 0 174\n point 174 350\n point 350 176\n point 176 0",
            ),
        ],
    );
    assert!(
        e.iter().any(|m| m.contains("too far from a rectangle")),
        "{e:#?}"
    );
}

#[test]
fn bed_bounds_missing_is_said_once_and_only_when_missing() {
    let bounds = "bed-bounds {\n    min 0 0\n    max 350 350\n}\n";
    let needs = |e: &[String]| {
        e.iter()
            .filter(|m| m.contains("needs `bed-bounds`"))
            .count()
    };
    let e = refused("none", &[(bounds, "")]);
    assert_eq!((e.len(), needs(&e)), (1, 1), "{e:#?}");
    // There but wrong, in a check or already in its parse: its own error
    // alone.
    let e = refused("invalid", &[("max 350 350", "max 350 400")]);
    assert_eq!((e.len(), needs(&e)), (1, 0), "{e:#?}");
    let e = refused("unparsed", &[("    max 350 350\n", "")]);
    assert_eq!((e.len(), needs(&e)), (1, 0), "{e:#?}");
}

/// The same gantry with an eddy probe, `edits` to its file.
fn eddy(test: &str, edits: &[(&str, &str)]) -> Result<PrinterConfig, Vec<Diagnostic>> {
    load_file(test, "sovol-sv08-eddy.kdl", edits)
}

/// More settings for the node, in the eddy file.
/// Level with a switch probe that triggers `position` above the bed, at
/// `offset` from the nozzle.
fn mounted(
    test: &str,
    position: f64,
    offset: (f64, f64),
    more: &str,
) -> Result<PrinterConfig, Vec<Diagnostic>> {
    load(
        test,
        &[
            (
                "position 0\n        speed 8",
                &format!("position {position}\n        speed 8"),
            ),
            (
                "probe-offset x=0 y=0",
                &format!("probe-offset x={} y={}", offset.0, offset.1),
            ),
            ("margin 15", &format!("margin 15\n    {more}")),
        ],
    )
}

/// The usual ways to mount a switch probe on a 350 mm gantry all load
/// without a word about `max-depth`. A probe that triggers low gets a
/// smaller one.
#[test]
fn usual_switch_probes_load_with_the_defaults() {
    for (position, offset, depth) in [
        (0.5, (0.0, 25.0), 2.96),
        (0.5, (-40.0, 0.0), 1.85),
        (0.5, (0.0, 45.0), 1.64),
        (0.5, (25.0, 25.0), 1.48),
        (1.0, (0.0, 25.0), 5.0),
        (1.0, (0.0, 45.0), 3.7),
        (1.5, (0.0, 45.0), 5.0),
        (1.0, (-30.0, -30.0), 2.77),
        (2.0, (45.0, 25.0), 5.0),
        (4.0, (45.0, 45.0), 5.0),
    ] {
        let c = mounted("mounted", position, offset, "")
            .unwrap_or_else(|e| panic!("{position} {offset:?}: {e:#?}"));
        let q = c.gantry_level.as_ref().unwrap();
        assert!(
            (q.max_depth - depth).abs() < 1e-9,
            "{position} {offset:?}: {}",
            q.max_depth
        );
        assert!(
            c.summary().contains(&format!("down to {depth} mm below")),
            "{}",
            c.summary()
        );
    }
    // One that triggers at 7 mm needs a higher travel, and a higher `lift`
    // for every procedure.
    let c = load(
        "mounted-7",
        &[
            ("position 0\n        speed 8", "position 7\n        speed 8"),
            ("probe-offset x=0 y=0", "probe-offset x=0 y=45"),
            ("lift 5", "lift 8"),
            ("margin 15", "margin 15\n    travel-height 13"),
        ],
    )
    .unwrap();
    assert_eq!(c.gantry_level.unwrap().max_depth, 5.0);
    // At the nozzle there is nothing to allow for.
    assert_eq!(
        load("at-nozzle", &[])
            .unwrap()
            .gantry_level
            .unwrap()
            .max_depth,
        5.0
    );
}

#[test]
fn a_max_depth_the_trigger_height_does_not_cover_is_refused() {
    let e = mounted("deep", 0.5, (-40.0, 0.0), "max-depth 5").unwrap_err();
    assert!(
        e.iter()
            .any(|d| d.message.contains("set `max-depth` to at most 1.85")),
        "{e:#?}"
    );
    mounted("deep-fits", 0.5, (-40.0, 0.0), "max-depth 1.85").unwrap();
    // Nothing helps a probe that triggers with the nozzle at the bed.
    let e = mounted("none", 0.0, (0.0, 25.0), "").unwrap_err();
    assert!(
        e.iter().any(|d| d
            .message
            .contains("mount the probe so that it triggers higher")),
        "{e:#?}"
    );
}

/// Without a `position` the trigger height is still to be measured, which
/// needs a config that loads. The run is refused (kiseki-machine).
#[test]
fn a_trigger_height_that_is_not_set_does_not_keep_the_config_from_loading() {
    let unset = ("position 0\n        speed 8", "speed 8");
    let offset = ("probe-offset x=0 y=0", "probe-offset x=0 y=25");
    for depth in ["margin 15", "margin 15\n    max-depth 5"] {
        let c = load("unset", &[unset, offset, ("margin 15", depth)]).unwrap();
        assert_eq!(c.gantry_level.unwrap().max_depth, 5.0);
    }
}

/// The rules hold for a run's own settings too, whatever they are.
#[test]
fn settings_out_of_range_are_a_problem() {
    use kiseki_config::gantry_level::{LevelSettings, settings_problems};
    let good = LevelSettings {
        tolerance: 0.05,
        max_correction: 1.0,
        retries: 10,
        travel_height: 10.0,
    };
    let of = |s: LevelSettings, covered: f64| settings_problems(&s, 5.0, 0.02, 2.0, 300.0, covered);
    assert!(of(good, 5.0).is_empty());
    assert_eq!(of(good, 4.9)[0].0, "max-depth");
    for bad in [f64::NAN, -1.0, 0.0, f64::INFINITY] {
        assert_eq!(
            of(
                LevelSettings {
                    tolerance: bad,
                    ..good
                },
                5.0
            )[0]
            .0,
            "tolerance"
        );
        assert_eq!(
            of(
                LevelSettings {
                    max_correction: bad,
                    ..good
                },
                5.0
            )[0]
            .0,
            "max-correction"
        );
        assert_eq!(
            of(
                LevelSettings {
                    travel_height: bad,
                    ..good
                },
                5.0
            )[0]
            .0,
            "travel-height"
        );
    }
    for bad in [0, 51] {
        assert_eq!(
            of(
                LevelSettings {
                    retries: bad,
                    ..good
                },
                5.0
            )[0]
            .0,
            "retries"
        );
    }
}

const TILT: &str = "z-tilt {\n    pivot \"z1\" -10 -10\n    pivot \"z2\" -10 360\n    pivot \"z3\" 360 360\n    pivot \"z4\" 360 -10\n    point 30 30\n    point 30 320\n    point 320 320\n    point 320 30\n    tolerance 0.025\n}\n";

/// `z-tilt` and `quad-gantry-level` are never both in force: not in one
/// file, not when either comes from an included one. `remove z-tilt` in the
/// user's file settles it.
#[test]
fn z_tilt_and_quad_gantry_level_together_are_refused() {
    let base =
        std::fs::read_to_string(root().join("configs/sim/sovol-sv08-burst-groups.kdl")).unwrap();
    let i = base.find("quad-gantry-level {").unwrap();
    let j = i + base[i..].find("\n}\n").unwrap() + 3;
    let (node, without) = (&base[i..j], format!("{}{}", &base[..i], &base[j..]));
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("qgl-include");
    std::fs::create_dir_all(&dir).unwrap();
    let load = |included: &str, own: &str| {
        std::fs::write(dir.join("included.kdl"), included).unwrap();
        let f = dir.join("printer.kdl");
        std::fs::write(
            &f,
            format!("format-version 1\ninclude \"included.kdl\"\n{own}"),
        )
        .unwrap();
        PrinterConfig::load(
            f,
            &LoadOptions {
                board_dirs: vec![root().join("configs/boards")],
                ..Default::default()
            },
        )
        .map_err(|e| e.0)
    };
    let tilted = format!("{without}{TILT}");
    for (included, own) in [
        (format!("{base}{TILT}"), String::new()),
        (tilted.clone(), node.to_string()),
        (base.clone(), TILT.to_string()),
    ] {
        let e = load(&included, &own).unwrap_err();
        let d = e.iter().find(|d| d.message.contains("has a `z-tilt` too"));
        let help = d
            .and_then(|d| d.help.clone())
            .unwrap_or_else(|| panic!("{e:#?}"));
        assert!(
            help.contains("write `remove z-tilt`") && help.contains(".kdl:"),
            "{help}"
        );
    }
    for own in [
        format!("remove z-tilt\n{node}"),
        format!("{node}\nremove z-tilt\n"),
    ] {
        let c = load(&tilted, &own).unwrap();
        assert!(c.gantry_level.is_some() && c.z_tilt.is_none());
    }
}

const MORE: &str = "\nprobing {";

#[test]
fn an_eddy_probe_measures_where_its_coil_reaches() {
    let q = eddy("eddy", &[]).unwrap().gantry_level.unwrap();
    // 25 mm behind the nozzle, the coil reaches Y 25..375.
    assert_eq!(
        q.points,
        [(15.0, 25.0), (15.0, 335.0), (335.0, 335.0), (335.0, 25.0)]
    );
    let q = eddy("eddy-left", &[("offset x=0 y=25", "offset x=-40 y=-10")])
        .unwrap()
        .gantry_level
        .unwrap();
    assert_eq!(
        q.points,
        [(15.0, 15.0), (15.0, 335.0), (310.0, 335.0), (310.0, 15.0)]
    );
}

#[test]
fn eddy_refusals() {
    let node = |s: &str| format!("\nquad-gantry-level {{\n    {s}\n}}\nprobing {{");
    let cases = [
        (
            "blind",
            (MORE, node("travel-height 40")),
            "a gantry whose bed is as far off as travel-height 40",
        ),
        (
            "far",
            (MORE, node("max-correction 1.9\n retries 3")),
            "beyond the 5 mm it is calibrated for",
        ),
        (
            "steep",
            (MORE, node("retries 40\n travel-height 20")),
            "less than 0.25 mm above that",
        ),
        (
            "travel",
            (MORE, node("travel-height 6.5")),
            "would stop the first pass over a bed max-depth 5 above",
        ),
        (
            "low",
            (MORE, node("travel-height 5.5")),
            "travel-height 5.5 is only 5.5 mm above the bed",
        ),
        (
            "window",
            ("scan-height 3", "scan-height 4.8".into()),
            "must stay within 0.5..5 mm",
        ),
        (
            "guard",
            (
                "scan-height 3",
                "scan-height 3\n    guard-height 2.6".into(),
            ),
            "guard-height 2.6 would stop the travel over a bed",
        ),
        (
            "home",
            (
                "        xy-position 175 175\n",
                "        remove xy-position\n".into(),
            ),
            "needs Z homing toward the bed on the probe",
        ),
        (
            "reach",
            (
                MORE,
                node("point 20 10\n point 20 320\n point 330 320\n point 330 30"),
            ),
            "cannot reach point X20 Y10: with the eddy probe's `offset` x=0 y=25",
        ),
        (
            "unknown",
            ("eddy-probe=\"probe\"", "eddy-probe=\"prob\"".into()),
            "prob",
        ),
    ];
    for (name, (a, b), want) in cases {
        let e: Vec<String> = match eddy(&format!("eddy-{name}"), &[(a, &b)]) {
            Ok(_) => panic!("{name}: loaded"),
            Err(e) => e.into_iter().map(|d| d.message).collect(),
        };
        assert!(e.iter().any(|m| m.contains(want)), "{name}: {e:#?}");
    }
    // Without `bed-bounds` only the axis limits say where the bed can be.
    let own = node("point 20 30\n point 20 360\n point 330 320\n point 330 30");
    let e = eddy(
        "eddy-off-bed",
        &[(MORE, &format!("\nremove \"bed-bounds\"\n{own}"))],
    )
    .err()
    .unwrap();
    assert!(
        e.iter().any(|d| d
            .message
            .contains("the eddy coil is outside the X/Y limits")),
        "{e:#?}"
    );
    // With the guard off the travel rule for it goes, the others stay.
    let off = format!("{} guard-height \"off\"", node("travel-height 6.5"));
    eddy("eddy-off", &[(MORE, &off)]).unwrap();
}
