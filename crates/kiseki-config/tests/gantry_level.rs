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
    let mut t =
        std::fs::read_to_string(root().join("configs/sim/sovol-sv08-burst-groups.kdl")).unwrap();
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

#[test]
fn an_eddy_probe_is_refused() {
    // The kind of the Z endstop decides, whatever else is wrong with it.
    let e = refused(
        "eddy",
        &[(
            "endstop \"main:LIMIT_Z\" trigger=\"low\" pull=\"up\"",
            "endstop eddy-probe=\"eddy\"",
        )],
    );
    assert!(
        e.iter()
            .any(|m| m.contains("eddy probe, which cannot level a gantry yet")),
        "{e:#?}"
    );
}
