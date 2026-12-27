// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Quad gantry levelling with an eddy probe as the Z endstop
//! (`configs/sim/sovol-sv08-eddy.kdl`), in virtual time: one search for the
//! bed per point and none after the first pass, the travel guard, wrong
//! wiring and how near the nozzle comes to the bed with it, and a probe that
//! fails.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]

use crate::common;
use common::*;
use kiseki_config::PrinterConfig;
use kiseki_config::gantry_level::CORNERS;
use kiseki_machine::sim::{SimOptions, SimPrinter};
use kiseki_machine::*;
use kiseki_sim::SimEddyProbeFault;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Duration;

const SCAN: f64 = 3.0;

fn load(test: &str, file: &str, edits: &[(&str, &str)]) -> PrinterConfig {
    let dir = root().join("configs/sim");
    let mut t = std::fs::read_to_string(dir.join(file)).unwrap();
    for (a, b) in edits {
        assert!(t.contains(a), "{a}");
        t = t.replacen(a, b, 1);
    }
    let out = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("machine-{test}-{}", std::process::id()));
    std::fs::create_dir_all(&out).unwrap();
    let f = out.join("printer.kdl");
    std::fs::write(&f, t).unwrap();
    let mut o = opts();
    o.include_dirs.push(dir);
    kiseki_machine::sim::with_model_calibration(PrinterConfig::load(&f, &o).unwrap())
}

pub(crate) fn cfg(test: &str, edits: &[(&str, &str)]) -> PrinterConfig {
    load(test, "sovol-sv08-eddy.kdl", edits)
}

fn sim(corners: [f64; 4]) -> SimOptions {
    SimOptions {
        motor_groups: true,
        gantry_corners: corners,
        ..sim_opts([175.0, 150.0, 12.0])
    }
}

/// A machine on `c` driving the printer `real` really is, homed, with the
/// nozzle's gap to the bed tracked from here on.
fn up(c: &PrinterConfig, real: &PrinterConfig, so: &SimOptions) -> (Machine, SimPrinter) {
    let (sim, links) = SimPrinter::spawn(real, so).unwrap();
    let m = Machine::start(c.clone(), links, MachineOptions::default()).unwrap();
    m.enable().unwrap();
    m.home(&[]).unwrap();
    sim.reset_min_nozzle_gap();
    (m, sim)
}

type Outcome = (
    Result<GantryLevelReport, MachineError>,
    Vec<GantryLevelEvent>,
);

fn run(m: &Machine) -> Outcome {
    run_with(m, &Default::default())
}

fn run_with(m: &Machine, p: &GantryLevelParams) -> Outcome {
    let mut ev = Vec::new();
    let r = m.quad_gantry_level(p, &mut |e| {
        println!("{e:?}");
        ev.push(e.clone());
    });
    println!("{r:?}");
    (r, ev)
}

fn corners(c: &PrinterConfig, sim: &SimPrinter, start: [f64; 4]) -> [f64; 4] {
    let mm = sim.motor_mm();
    let q = c.gantry_level.as_ref().unwrap();
    let h: [f64; 4] = std::array::from_fn(|i| mm[q.motors[i]] + start[i]);
    let mean = h.iter().sum::<f64>() / 4.0;
    h.map(|v| v - mean)
}

fn corrections(ev: &[GantryLevelEvent]) -> usize {
    ev.iter()
        .filter(|e| matches!(e, GantryLevelEvent::Corrected { .. }))
        .count()
}

fn smallest(sim: &SimPrinter, what: &str, least: f64) {
    let g = sim.min_nozzle_gap();
    println!("smallest gap, {what}: {g:.3} mm");
    assert!(g > least, "{what}: the nozzle came to {g} mm");
}

fn end(m: Machine, sim: SimPrinter) {
    m.shutdown().unwrap();
    sim.stop();
}

/// Where the printer was, every 5 ms.
#[derive(Clone, Copy, Debug)]
struct Seen {
    pass: usize,
    x: f64,
    y: f64,
    z: f64,
    /// The coil's gap to the bed.
    coil: f64,
}

/// `Seen::pass` once the heights agree: Z is homed again.
const LEVEL: usize = 1000;

/// A run, and where the printer was during it. `pass` counts the
/// corrections made.
fn watched(m: &Machine, sim: &SimPrinter) -> (Outcome, Vec<Seen>) {
    let (stop, pass) = (AtomicBool::new(false), AtomicUsize::new(0));
    let (stop_, pass_, clock) = (&stop, &pass, m.clock());
    std::thread::scope(|s| {
        let watcher = clock
            .spawn_scoped(s, "watcher", move || {
                let mut seen = Vec::new();
                for _ in 0..200_000 {
                    if stop_.load(Ordering::SeqCst) {
                        break;
                    }
                    let t = sim.toolhead();
                    seen.push(Seen {
                        pass: pass_.load(Ordering::SeqCst),
                        x: t[0],
                        y: t[1],
                        z: t[2],
                        coil: sim.bed_gap().unwrap(),
                    });
                    m.clock().sleep(Duration::from_millis(5));
                }
                seen
            })
            .unwrap();
        let mut ev = Vec::new();
        let r = m.quad_gantry_level(&Default::default(), &mut |e| {
            println!("{e:?}");
            match e {
                GantryLevelEvent::Corrected { round, .. } => pass_.store(*round, Ordering::SeqCst),
                GantryLevelEvent::Probed { round, spread, .. } if *round > 0 && *spread < 0.02 => {
                    pass_.store(LEVEL, Ordering::SeqCst);
                }
                GantryLevelEvent::Probed { .. } => {}
            }
            ev.push(e.clone());
        });
        stop.store(true, Ordering::SeqCst);
        ((r, ev), watcher.join().unwrap())
    })
}

/// Several mm out in tilt and twist, most of it beyond the 5 mm the probe
/// is calibrated for from any one height: the first pass goes down to each
/// point once. After it the coil stays at the scan height along the bed.
#[test]
fn only_the_first_pass_descends() {
    let c = cfg("qgle-far", &[]);
    let start = [4.2, -1.6, 1.3, -3.9];
    let (m, sim) = up(&c, &c, &sim(start));
    let ((r, ev), seen) = watched(&m, &sim);
    let r = r.unwrap();
    assert!(r.rounds >= 4, "{}", r.rounds);
    assert!(corners(&c, &sim, start).iter().all(|h| h.abs() < 0.02));
    assert_eq!(m.homed(), [true; 3]);
    let q = c.gantry_level.clone().unwrap();
    // Straight down, at rest in X and Y: how far, by pass and corner.
    let mut down = vec![[0.0; 4]; r.rounds + 1];
    for w in seen.windows(2) {
        if (w[0].x - w[1].x).hypot(w[0].y - w[1].y) > 1e-6
            || w[0].pass != w[1].pass
            || w[1].pass == LEVEL
        {
            continue;
        }
        let at = q
            .points
            .iter()
            .position(|p| (p.0 - w[1].x).hypot(p.1 - 25.0 - w[1].y) < 0.1);
        if let Some(i) = at {
            down[w[1].pass][i] += (w[0].z - w[1].z).max(0.0);
        }
    }
    println!("{down:.3?}");
    // The gantry starts up to 4.2 mm from the bed's height, travel is at
    // Z 10 and reading starts 4 mm above the bed.
    assert!(down[0].iter().all(|d| *d > 1.5), "{down:?}");
    // A pass begins at the corner the last one ended at, where Z goes to
    // the height of the pass; at the other three nothing goes down.
    for (n, d) in down.iter().enumerate().skip(1) {
        let first = if n % 2 == 1 { 3 } else { 0 };
        for (i, v) in d.iter().enumerate() {
            assert!(
                i == first || *v < 0.01,
                "pass {n}, {}: {down:?}",
                CORNERS[i]
            );
        }
        assert!(d[first] < 2.6, "{down:?}");
    }
    // The coil keeps the scan height, less what a prediction was off.
    let low = seen
        .iter()
        .filter(|s| (1..LEVEL).contains(&s.pass))
        .fold(f64::INFINITY, |a, s| a.min(s.coil));
    println!("lowest coil after the first pass: {low:.3} mm");
    assert!(low > SCAN - 0.1, "{low}");
    for (n, e) in ev.iter().enumerate() {
        if let GantryLevelEvent::Probed { round, points, .. } = e {
            assert!(points.iter().all(|p| p.kind == ProbeKind::Eddy), "{n}");
            assert!(*round <= r.rounds);
        }
    }
    smallest(&sim, "tilt and twist", 1.5);
    end(m, sim);
}

/// Level at once, but read from where the first pass stops: a second pass
/// from the scan height decides.
#[test]
fn the_first_pass_never_ends_the_run() {
    let c = cfg("qgle-level", &[]);
    let (m, sim) = up(&c, &c, &sim([0.0; 4]));
    let (r, ev) = run(&m);
    let r = r.unwrap();
    assert_eq!((r.rounds, r.spreads.len()), (0, 2));
    assert_eq!(corrections(&ev), 0);
    smallest(&sim, "level", 1.5);
    end(m, sim);
}

/// The time of the same gantry with the switch probe and the eddy probe.
#[test]
fn an_eddy_run_is_shorter_than_a_switch_run() {
    let start = [3.1, -1.2, 0.6, -2.5];
    let mut took = Vec::new();
    for (name, file) in [
        ("switch", "sovol-sv08-burst-groups.kdl"),
        ("eddy", "sovol-sv08-eddy.kdl"),
    ] {
        let edits: &[(&str, &str)] = if name == "switch" {
            &[
                ("position 0\n        speed 8", "position 2\n        speed 8"),
                ("probe-offset x=0 y=0", "probe-offset x=0 y=25"),
            ]
        } else {
            &[]
        };
        let c = load(&format!("qgle-time-{name}"), file, edits);
        let (m, sim) = up(&c, &c, &sim(start));
        let t0 = m.clock().now();
        let r = run(&m).0.unwrap();
        took.push(m.clock().elapsed(t0).as_secs_f64());
        println!(
            "{name}: {:.1} s, {} corrections",
            took.last().unwrap(),
            r.rounds
        );
        end(m, sim);
    }
    assert!(took[1] < took[0], "{took:?}");
}

/// The coil 40 mm left of the nozzle cannot reach X 335: the right points
/// move to X 310, and the heights are still those of the corners.
#[test]
fn clamped_coil_positions_solve_at_the_corners() {
    let c = cfg("qgle-clamp", &[("offset x=0 y=25", "offset x=-40 y=-10")]);
    let start = [1.6, -1.3, 0.9, -1.2];
    let (m, sim) = up(&c, &c, &sim(start));
    let (r, ev) = run(&m);
    assert_eq!(r.unwrap().rounds, 2);
    let GantryLevelEvent::Probed { points, .. } = &ev[0] else {
        panic!("{ev:?}")
    };
    assert_eq!(points[2].probe, (310.0, 335.0));
    assert_eq!(points[2].nozzle, (350.0, 345.0));
    assert!(corners(&c, &sim, start).iter().all(|h| h.abs() < 0.02));
    smallest(&sim, "coil 41 mm off", 1.5);
    end(m, sim);
}

/// The owner's SV08 with a Cartographer V3 on CAN, whose reference clock is
/// 24 MHz: it homes, and levels a gantry that hangs crooked.
#[test]
fn buzzard_homes_and_levels() {
    let c = kiseki_machine::sim::with_model_calibration(
        PrinterConfig::load(root().join("configs/machines/buzzard.kdl"), &opts()).unwrap(),
    );
    let (m, sim) = up(&c, &c, &sim(MIXED));
    let (r, _) = run(&m);
    r.unwrap();
    let left = corners(&c, &sim, MIXED);
    assert!(left.iter().all(|h| h.abs() < 0.03), "{left:?}");
    smallest(&sim, "buzzard", 1.0);
    end(m, sim);
}

/// Two motors exchanged in the config: undone, with the nozzle clear.
fn swapped(a: usize, b: usize, start: [f64; 4]) {
    let real = cfg("qgle-swap-real", &[]);
    let mut wrong = real.clone();
    wrong.gantry_level.as_mut().unwrap().motors.swap(a, b);
    let what = format!("{} and {} swapped, {start:?}", CORNERS[a], CORNERS[b]);
    let (m, sim) = up(&wrong, &real, &sim(start));
    let before = corners(&real, &sim, start);
    sim.take_least_gaps();
    let (r, ev) = run(&m);
    let g = sim.take_least_gaps();
    println!("{what}: {g:.3?}");
    // The nozzle's 1 mm and the coil's, in travel and as the motors move.
    for v in [g.travel.0, g.travel.1, g.apart.0, g.apart.1] {
        assert!(v >= 0.99, "{what}: {g:?}");
    }
    smallest(&sim, &what, 0.9);
    let s = r.unwrap_err().to_string();
    assert!(
        s.contains("undone") && s.contains("are exchanged"),
        "{what}: {s}"
    );
    for i in [a, b] {
        assert!(s.contains(&format!("({})", CORNERS[i])), "{what}: {s}");
    }
    assert_eq!(corrections(&ev), 1, "{what}");
    let after = corners(&real, &sim, start);
    assert!(before.iter().zip(after).all(|(x, y)| (x - y).abs() < 1e-9));
    assert_eq!((m.homed(), m.state()), ([true; 3], State::Ready));
    end(m, sim);
}

const MIXED: [f64; 4] = [-1.0, 3.0, -2.5, 0.5];

#[test]
fn adjacent_motors_swapped_left() {
    swapped(0, 1, [3.0, -3.0, 3.0, -3.0]);
}

#[test]
fn adjacent_motors_swapped_back() {
    swapped(1, 2, MIXED);
}

#[test]
fn adjacent_motors_swapped_right() {
    swapped(2, 3, [3.0, -3.0, 3.0, -3.0]);
}

#[test]
fn adjacent_motors_swapped_front() {
    swapped(3, 0, MIXED);
}

#[test]
fn diagonal_motors_swapped_front_left() {
    swapped(0, 2, [2.5, 2.5, -2.5, -2.5]);
}

#[test]
fn diagonal_motors_swapped_back_left() {
    swapped(1, 3, MIXED);
}

#[test]
fn a_reversed_correction_is_undone() {
    let c = cfg("qgle-reverse", &[]);
    for i in 0..4 {
        let (m, sim) = up(&c, &c, &sim([3.0, -2.0, 1.5, -2.5]));
        sim.reverse_gantry_corrections(i);
        let (r, ev) = run(&m);
        smallest(&sim, &format!("{} reversed", CORNERS[i]), 0.9);
        let s = r.unwrap_err().to_string();
        let who = format!("`z{}` ({}) turns the wrong way", i + 1, CORNERS[i]);
        assert!(s.contains("undone") && s.contains(&who), "{s}");
        assert_eq!((corrections(&ev), m.homed()), (1, [true; 3]));
        end(m, sim);
    }
}

/// `xy-position 60 60`: a corner of the gantry has a weight of 0.036 there.
const HOME_60: (&str, &str) = ("xy-position 175 175", "xy-position 60 60");

/// The bed tilted up toward the front left, `across` mm over the gantry on
/// each axis, motors right: the first pass's guard, with settings that
/// lower the budget or slow the stop.
fn first_guard(name: &str, edits: &[(&str, &str)], p: &GantryLevelParams, across: f64) -> f64 {
    let c = cfg(name, edits);
    let (m, sim) = up(&c, &c, &sim([0.0; 4]));
    let slope = across / 370.0;
    sim.set_bed_tilt([-slope * 350.0, slope, slope]);
    let s = run_with(&m, p).0.unwrap_err().to_string();
    let g = sim.min_nozzle_gap();
    println!("{name}, {across} mm across: {g:.3} mm; {s}");
    assert!(s.contains("nothing was corrected"), "{s}");
    end(m, sim);
    g
}

#[test]
fn a_lower_budget_does_not_lower_the_first_guard() {
    let two = GantryLevelParams {
        retries: Some(2),
        ..Default::default()
    };
    for across in [14.0, 17.0, 20.0] {
        let g = first_guard("qgle-budget", &[], &two, across);
        assert!(g > 0.1, "{across}: {g}");
        let full = first_guard("qgle-budget-full", &[], &Default::default(), across);
        assert!((g - full).abs() < 0.05, "{g} {full}");
    }
}

#[test]
fn trigger_samples_count_in_the_first_guard() {
    for n in ["4", "8"] {
        let line = format!("home-trigger-height 2\n    trigger-samples {n}");
        let g = first_guard(
            &format!("qgle-samples-{n}"),
            &[("home-trigger-height 2", &line)],
            &Default::default(),
            20.0,
        );
        assert!(g > 0.1, "{n} samples: {g}");
    }
}

/// A coil that goes blind during the first pass, after the check at the
/// homing point.
fn blind_first_pass(name: &str, edits: &[(&str, &str)]) -> (f64, String) {
    let c = cfg(name, edits);
    let (m, sim) = up(&c, &c, &sim([0.0; 4]));
    let r = std::thread::scope(|s| {
        let (m_, sim_) = (&m, &sim);
        let blinder = m
            .clock()
            .spawn_scoped(s, "blinder", move || {
                for _ in 0..40_000 {
                    m_.clock().sleep(Duration::from_millis(2));
                    // At `travel-height`, on the way to the first corner.
                    let t = sim_.toolhead();
                    if t[2] > 9.9 && t[0] < 100.0 {
                        sim_.eddy_probe().unwrap().lock().unwrap().fault = SimEddyProbeFault::Far;
                        return;
                    }
                }
                panic!("no first pass");
            })
            .unwrap();
        let r = run(&m).0;
        blinder.join().unwrap();
        r
    });
    let g = sim.min_nozzle_gap();
    end(m, sim);
    (g, r.unwrap_err().to_string())
}

/// The search has a floor above the bed, whatever `max-depth` and the
/// calibrated range ask for.
#[test]
fn a_blind_coil_does_not_take_the_nozzle_to_the_bed() {
    let deep = "margin 15\n    max-depth 10\n    travel-height 13\n";
    let deep = format!(
        "\nquad-gantry-level {{\n    {}\n}}\nprobing {{",
        &deep[10..]
    );
    for (name, edits) in [
        ("qgle-blind", vec![]),
        ("qgle-blind-deep", vec![("\nprobing {", deep.as_str())]),
        ("qgle-blind-short", vec![("height 5", "height 4")]),
    ] {
        let (g, s) = blind_first_pass(name, &edits);
        println!("{name}: {g:.3} mm; {s}");
        assert!(g > 0.49, "{name}: {g}");
        assert!(
            s.contains("the front-left corner") && s.contains("found no bed down to Z0.50"),
            "{s}"
        );
        assert!(s.contains("nothing was corrected, Z stays homed"), "{s}");
    }
    let c = cfg("qgle-blind-check", &[]);
    assert!(
        c.summary()
            .contains("down to 4.5 mm below the expected bed"),
        "{}",
        c.summary()
    );
}

/// Every pass of a healthy run, on a gantry steep enough to bring the
/// nozzle nearer to the bed than the coil: both keep twice the last
/// correction and 1 mm, and the coil stays where the calibration reads.
#[test]
fn every_later_pass_keeps_the_nozzles_gap_too() {
    let c = cfg("qgle-need", &[("offset x=0 y=25", "offset x=-40 y=-20")]);
    // Up toward the back right: the nozzle is on the high side of the coil.
    let start = [4.0, 0.0, -4.0, 0.0];
    let (m, sim) = up(&c, &c, &sim(start));
    let p = GantryLevelParams {
        // Near the most the range allows on a level gantry.
        max_correction: Some(1.7),
        retries: Some(6),
        ..Default::default()
    };
    let mut step = 0.0f64;
    let mut first = None;
    let mut passes = 0;
    let r = m.quad_gantry_level(&p, &mut |e| match e {
        GantryLevelEvent::Corrected { corrections, .. } => {
            step = corrections.iter().fold(0.0, |a: f64, c| a.max(c.2.abs()));
            first.get_or_insert(step);
            sim.take_least_gaps();
        }
        GantryLevelEvent::Probed { round, .. } if *round > 0 => {
            let g = sim.take_least_gaps().travel;
            println!("pass {round}, step {step:.3}: {g:.3?}");
            passes += 1;
            assert!(g.0 >= 2.0 * step + 0.95 && g.1 >= 2.95, "{step}: {g:?}");
            // A repeat before the run ends follows no correction.
            step = 0.0;
        }
        GantryLevelEvent::Probed { .. } => {}
    });
    r.unwrap();
    assert!(passes >= 3);
    // The whole 1.7 mm would leave the coil no room for a bed that is off.
    assert!((1.0..1.6).contains(&first.unwrap()), "{first:?}");
    end(m, sim);
}

/// A pass read from above `scan-height` does not end the run: the same
/// heights are read again from there, and only then is it level.
#[test]
fn a_run_ends_only_on_readings_from_the_scan_height() {
    let c = cfg("qgle-close", &[]);
    let p = GantryLevelParams {
        max_correction: Some(1.6),
        ..Default::default()
    };
    let (m, sim) = up(&c, &c, &sim([1.55, -1.55, 1.55, -1.55]));
    let r = run_with(&m, &p).0.unwrap();
    assert_eq!((r.rounds, r.spreads.len()), (1, 3), "{r:?}");
    end(m, sim);
    // The bed moves between the two: said as what it is, and the good
    // correction is not undone.
    let start = [1.55, -1.55, 1.55, -1.55];
    let (m, sim) = up(&c, &c, &self::sim(start));
    let r = m.quad_gantry_level(&p, &mut |e| {
        if matches!(e, GantryLevelEvent::Probed { round: 1, .. }) {
            sim.set_bed_tilt([-0.4, 0.0, 0.0]);
        }
    });
    let s = r.unwrap_err().to_string();
    assert!(
        s.contains("in the pass before, with nothing moved in between"),
        "{s}"
    );
    assert!(
        !s.contains("undone") && !s.contains("exchanged") && !s.contains("wrong way"),
        "{s}"
    );
    assert!(s.contains("stay applied") && !m.homed()[2], "{s}");
    assert!(corners(&c, &sim, start).iter().all(|h| h.abs() < 0.02));
    end(m, sim);
}

/// The undo of several corrections, at a corner that has long been low.
#[test]
fn z_goes_up_before_the_undo_of_several_corrections() {
    let c = cfg("qgle-raise-undo", &[]);
    let start = [4.0, -4.0, 4.0, -4.0];
    let (m, sim) = up(&c, &c, &sim(start));
    sim.take_least_gaps();
    let r = m.quad_gantry_level(&Default::default(), &mut |e| {
        if let GantryLevelEvent::Corrected { round: 4, .. } = e {
            sim.set_bed_tilt([-0.5, 0.0, 0.0]);
        }
    });
    let s = r.unwrap_err().to_string();
    assert!(s.contains("undone"), "{s}");
    let g = sim.take_least_gaps();
    println!("{g:?}");
    assert!(g.apart.0 > 0.49 && g.apart.1 > 0.49, "{g:?}");
    end(m, sim);
}

/// The reference follows the corrections at the coil's homing point.
#[test]
fn the_reference_follows_the_corrections_at_the_homing_point() {
    let c = cfg("qgle-shift", &[HOME_60]);
    for start in [[2.0, 0.0, -2.0, 0.0], [-2.0, 0.0, 2.0, 0.0]] {
        let (m, sim) = up(&c, &c, &sim(start));
        let r = run(&m).0.unwrap();
        assert!(r.rehome.correction.abs() < 0.02, "{:?}", r.rehome);
        assert!(r.total[0].2.abs() > 1.9, "{:?}", r.total);
        end(m, sim);
    }
}

/// The guard of a later pass is higher where the predicted bed is nearer to
/// the nozzle than to the coil, and where the move goes down.
#[test]
fn a_later_guard_allows_for_the_predicted_bed() {
    // Low enough that only the predicted bed asks for more.
    let low = "scan-height 3\n    guard-height 0.4\n    guard-slope 0.5";
    let c = cfg(
        "qgle-nearer",
        &[
            ("offset x=0 y=25", "offset x=-40 y=-20"),
            ("scan-height 3", low),
        ],
    );
    let (m, sim) = up(&c, &c, &sim([4.0, 0.0, -4.0, 0.0]));
    let r = m.quad_gantry_level(&Default::default(), &mut |e| {
        if matches!(e, GantryLevelEvent::Corrected { round: 1, .. }) {
            // 5 mm up at X 15, level where the pass starts.
            sim.set_bed_tilt([-5.0 / 295.0 * 310.0, 5.0 / 295.0, 0.0]);
        }
    });
    println!("{r:?}");
    r.unwrap_err();
    let g = m.guard_stop().unwrap();
    println!("{g:?}, nozzle {:.3}", sim.min_nozzle_gap());
    // 0.49 mm nearer after one correction, and 0.1 mm of clearance.
    assert!(g.guard_height > 0.58, "{}", g.guard_height);
    end(m, sim);
}

/// A corner so high that the coil meets the bed on the way to it at
/// `travel-height`: the guard stops the travel at speed, so X and Y are
/// unhomed, and nothing has been corrected.
#[test]
fn the_guard_stops_the_first_pass() {
    let c = cfg("qgle-guard", &[]);
    let (m, sim) = up(&c, &c, &sim([0.0; 4]));
    // As steep as a gantry that 10 rounds of 1 mm could level, 20 mm over
    // its 370 mm both ways, up toward the front left corner.
    let slope = 20.0 / 370.0;
    sim.set_bed_tilt([-slope * 350.0, slope, slope]);
    let (r, ev) = run(&m);
    let s = r.unwrap_err().to_string();
    assert!(s.contains("stopped by the eddy travel guard"), "{s}");
    assert!(s.contains("nothing was corrected, Z stays homed"), "{s}");
    assert_eq!((ev.len(), m.state()), (0, State::Ready));
    assert!(m.homed()[2]);
    smallest(&sim, "guard, first pass", 0.0);
    end(m, sim);
}

/// The bed rises after a correction: the guard stops the next travel and
/// the correction is undone.
#[test]
fn the_guard_stops_a_later_pass_and_the_correction_is_undone() {
    let c = cfg("qgle-guard-later", &[]);
    let start = [1.5, -1.5, 1.5, -1.5];
    let (m, sim) = up(&c, &c, &sim(start));
    let before = corners(&c, &sim, start);
    let mut n = 0;
    let r = m.quad_gantry_level(&Default::default(), &mut |e| {
        n += usize::from(matches!(e, GantryLevelEvent::Corrected { .. }));
        if n == 1 {
            // Level at the corner the pass starts at, 3.5 mm up at X 15.
            sim.set_bed_tilt([-3.5 / 320.0 * 335.0, 3.5 / 320.0, 0.0]);
        }
    });
    let s = r.unwrap_err().to_string();
    println!("{s}");
    assert_eq!(n, 1);
    assert!(s.contains("stopped by the eddy travel guard"), "{s}");
    assert!(s.contains("undone") && s.contains("Z stays homed"), "{s}");
    let after = corners(&c, &sim, start);
    assert!(before.iter().zip(after).all(|(x, y)| (x - y).abs() < 1e-9));
    assert_eq!(m.state(), State::Ready);
    smallest(&sim, "guard, later pass", 0.0);
    end(m, sim);
}

/// Without the guard the heights alone keep the nozzle clear.
#[test]
fn it_levels_with_the_guard_off() {
    let off = [("scan-height 3", "scan-height 3\n    guard-height \"off\"")];
    let c = cfg("qgle-off", &off);
    let start = [3.1, -1.2, 0.6, -2.5];
    let (m, sim) = up(&c, &c, &sim(start));
    run(&m).0.unwrap();
    assert!(corners(&c, &sim, start).iter().all(|h| h.abs() < 0.02));
    smallest(&sim, "guard off", 1.5);
    end(m, sim);
    let mut wrong = c.clone();
    wrong.gantry_level.as_mut().unwrap().motors.swap(1, 2);
    let (m, sim) = up(&wrong, &c, &self::sim(MIXED));
    let s = run(&m).0.unwrap_err().to_string();
    assert!(s.contains("undone"), "{s}");
    smallest(&sim, "guard off, swapped", 0.9);
    end(m, sim);
}

/// The coil sees no bed after a correction: nothing goes down to look for
/// it, and the correction is undone.
#[test]
fn a_probe_that_reads_far_after_a_correction_undoes_it() {
    let c = cfg("qgle-blind-later", &[]);
    let start = [1.5, -1.5, 1.5, -1.5];
    let (m, sim) = up(&c, &c, &sim(start));
    let before = corners(&c, &sim, start);
    let r = m.quad_gantry_level(&Default::default(), &mut |e| {
        if matches!(e, GantryLevelEvent::Corrected { .. }) {
            sim.eddy_probe().unwrap().lock().unwrap().fault = SimEddyProbeFault::Far;
        }
    });
    let s = r.unwrap_err().to_string();
    println!("{s}");
    assert!(
        s.contains("could not be measured") && s.contains("reads far"),
        "{s}"
    );
    assert!(s.contains("undone"), "{s}");
    let after = corners(&c, &sim, start);
    assert!(before.iter().zip(after).all(|(x, y)| (x - y).abs() < 1e-9));
    smallest(&sim, "blind probe, later pass", 1.5);
    end(m, sim);
}

/// The probe errors after a correction: the device does not arm the guard
/// on it, so the next travel does not start.
#[test]
fn a_probe_that_errors_after_a_correction_undoes_it() {
    let c = cfg("qgle-error", &[]);
    let start = [1.5, -1.5, 1.5, -1.5];
    let (m, sim) = up(&c, &c, &sim(start));
    let before = corners(&c, &sim, start);
    let r = m.quad_gantry_level(&Default::default(), &mut |e| {
        if matches!(e, GantryLevelEvent::Corrected { .. }) {
            sim.eddy_probe().unwrap().lock().unwrap().fault = SimEddyProbeFault::Amplitude;
        }
    });
    let s = r.unwrap_err().to_string();
    println!("{s}");
    assert!(s.contains("refused to arm") && s.contains("undone"), "{s}");
    assert!(!s.contains("motor"), "{s}");
    let after = corners(&c, &sim, start);
    assert!(before.iter().zip(after).all(|(x, y)| (x - y).abs() < 1e-9));
    assert_eq!((m.homed(), m.state()), ([true; 3], State::Ready));
    smallest(&sim, "erroring probe", 1.5);
    end(m, sim);
}

/// The same in a pass that is repeated with nothing moved: the correction
/// before it was good and stays.
#[test]
fn a_probe_that_errors_in_a_repeated_pass_undoes_nothing() {
    let c = cfg("qgle-error-repeat", &[]);
    let start = [1.55, -1.55, 1.55, -1.55];
    let (m, sim) = up(&c, &c, &sim(start));
    let p = GantryLevelParams {
        max_correction: Some(1.6),
        ..Default::default()
    };
    let r = m.quad_gantry_level(&p, &mut |e| {
        if matches!(e, GantryLevelEvent::Probed { round: 1, .. }) {
            sim.eddy_probe().unwrap().lock().unwrap().fault = SimEddyProbeFault::Amplitude;
        }
    });
    let s = r.unwrap_err().to_string();
    assert!(s.contains("stay applied") && !s.contains("undone"), "{s}");
    assert!(!m.homed()[2]);
    assert!(corners(&c, &sim, start).iter().all(|h| h.abs() < 0.02));
    end(m, sim);
}

/// A bed that reads further above the expected one than `max-depth` ends
/// the first pass: the heights of travel hold only up to there.
#[test]
fn a_bed_higher_than_max_depth_ends_the_first_pass() {
    let c = cfg(
        "qgle-high",
        &[(
            "\nprobing {",
            "\nquad-gantry-level { max-depth 2; }\nprobing {",
        )],
    );
    let (m, sim) = up(&c, &c, &sim([-3.0, 3.0, -3.0, 3.0]));
    let (r, ev) = run(&m);
    let s = r.unwrap_err().to_string();
    assert!(s.contains("more than max-depth 2"), "{s}");
    assert!(s.contains("nothing was corrected, Z stays homed"), "{s}");
    assert_eq!(ev.len(), 0);
    end(m, sim);
}

/// The probe errors during a watched travel: the devices stop the motors
/// and the machine faults, with what was corrected in the message.
#[test]
fn a_probe_that_errors_during_a_travel_faults() {
    let c = cfg("qgle-error-travel", &[]);
    let (m, sim) = up(&c, &c, &sim([1.5, -1.5, 1.5, -1.5]));
    let (m_, sim_) = (&m, &sim);
    let r = std::thread::scope(|s| {
        let mut breaker = None;
        let r = m.quad_gantry_level(&Default::default(), &mut |e| {
            if matches!(e, GantryLevelEvent::Corrected { .. }) {
                breaker = Some(
                    m.clock()
                        .spawn_scoped(s, "breaker", move || {
                            // Until the toolhead has left the corner.
                            let y = sim_.toolhead()[1];
                            for _ in 0..20_000 {
                                m_.clock().sleep(Duration::from_millis(2));
                                if (sim_.toolhead()[1] - y).abs() > 50.0 {
                                    let p = sim_.eddy_probe().unwrap();
                                    p.lock().unwrap().fault = SimEddyProbeFault::Amplitude;
                                    return;
                                }
                            }
                            panic!("no travel");
                        })
                        .unwrap(),
                );
            }
        });
        breaker.unwrap().join().unwrap();
        r
    });
    let Err(MachineError::Faulted(s)) = r else {
        panic!("{r:?}")
    };
    println!("{s}");
    assert!(
        s.contains("guarded travel") && s.contains("stay applied"),
        "{s}"
    );
    assert_eq!(m.homed(), [false; 3]);
    smallest(&sim, "error during a travel", 1.5);
    end(m, sim);
}

/// `MAX_CORRECTION` and `RETRIES` are held to the rules of config load.
#[test]
fn parameters_an_eddy_probe_cannot_serve_are_refused() {
    let c = cfg("qgle-params", &[]);
    let (m, sim) = up(&c, &c, &sim([0.0; 4]));
    let d = GantryLevelParams::default();
    for (p, want) in [
        (
            GantryLevelParams {
                max_correction: Some(1.9),
                ..d
            },
            "set `max-correction` to at most",
        ),
        (
            GantryLevelParams {
                retries: Some(30),
                ..d
            },
            "lower `retries` or `max-correction`",
        ),
        (
            GantryLevelParams {
                travel_height: Some(6.2),
                ..d
            },
            "raise `travel-height` to at least",
        ),
    ] {
        let s = m
            .quad_gantry_level(&p, &mut |_| ())
            .unwrap_err()
            .to_string();
        assert!(s.contains("refused") && s.contains(want), "{s}");
    }
    end(m, sim);
}
