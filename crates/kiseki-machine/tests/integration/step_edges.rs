// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! `step-edges "both"` end to end: bring-up sets every driver to step on
//! both edges because the device says so, and the simulated drivers count
//! the edges by their own CHOPCONF.dedge.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]

use crate::common::*;
use kiseki_config::{Axis, PrinterConfig, Setting};
use kiseki_machine::sim::{SimOptions, SimPrinter};
use kiseki_machine::*;
use kiseki_sim::StepEdges;
use std::time::Duration;

const CHOPCONF: u8 = 0x6C;
const DEDGE: u32 = 1 << 29;

fn trident(both: bool) -> PrinterConfig {
    let mut cfg = config("trident-manta-ebb36.kdl");
    if both {
        for d in &mut cfg.devices {
            d.firmware.step_edges = Some(Setting {
                value: "both".into(),
                origin: d.origin.clone(),
            });
        }
    }
    cfg
}

fn options() -> SimOptions {
    SimOptions {
        motor_groups: true,
        ..sim_opts([150.0, 150.0, 50.0])
    }
}

/// The CHOPCONF of every driver of the printer.
fn chopconfs(cfg: &PrinterConfig, sim: &SimPrinter) -> Vec<u32> {
    let steppers = cfg.steppers.iter();
    let of = steppers.map(|s| {
        let t = sim.device(s.motor.device).tmc();
        let t = t.lock().unwrap();
        t.chips[usize::from(s.motor.index)].raw(CHOPCONF)
    });
    of.collect()
}

/// Every motor's whole microsteps on the host are those its driver took.
fn mirror_holds(m: &Machine, sim: &SimPrinter, what: &str) {
    m.wait_idle().unwrap();
    m.clock().sleep(Duration::from_millis(200));
    let host: Vec<i64> = m.position().motors.iter().map(|p| p.usteps).collect();
    assert_eq!(host, sim.motor_steps(), "{what}");
}

/// Homing, joined Z moves and moves of one microstep up, with the drivers on
/// both edges.
#[test]
fn moves_on_both_edges() {
    let cfg = trident(true);
    let (m, sim) = bring_up(&cfg, &options());
    let limits: Vec<u8> = m.with_devices(|d, _| {
        assert!(d.iter().all(|d| d.info.caps.step_both_edges));
        d.iter().map(|d| d.info.caps.max_steps_per_tick).collect()
    });
    let rising: Vec<u8> = {
        let (m, sim) = bring_up(&trident(false), &options());
        let l = m.with_devices(|d, _| {
            assert!(d.iter().all(|d| !d.info.caps.step_both_edges));
            d.iter().map(|d| d.info.caps.max_steps_per_tick).collect()
        });
        assert!(chopconfs(&cfg, &sim).iter().all(|c| c & DEDGE == 0));
        drop(m);
        sim.stop();
        l
    };
    assert!(limits[0] > rising[0], "{limits:?} {rising:?}");
    assert!(chopconfs(&cfg, &sim).iter().all(|c| c & DEDGE != 0));
    m.home(&[]).unwrap();
    mirror_holds(&m, &sim, "homed");
    let step = 1.0 / spm(&cfg, Axis::Z);
    for i in 1..12 {
        let i = f64::from(i);
        m.move_to([Some(150.0 + i * 7.3), None, Some(20.0 + i * step)], 100.0)
            .unwrap();
        mirror_holds(&m, &sim, "small moves");
    }
    // A retune of an enabled driver keeps the bit.
    let z = cfg.steppers.iter().find(|s| s.name.contains('z')).unwrap();
    m.set_tmc_field(&z.name, TmcField::Toff, 4).unwrap();
    assert!(chopconfs(&cfg, &sim).iter().all(|c| c & DEDGE != 0));
    m.shutdown().unwrap();
    sim.stop();
}

/// A fault at several instants of a move, so that each belt's STEP stops
/// high in some and low in others; then the recovery, homing and moves, and
/// the drivers still have the host's count.
#[test]
fn faults_and_recovers_on_both_edges_at_either_step_level() {
    let cfg = trident(true);
    let (sim, links) = SimPrinter::spawn(&cfg, &options()).unwrap();
    let m = Machine::start(cfg.clone(), links, MachineOptions::default()).unwrap();
    // Nothing has stepped: STEP is low, and each step from here flips it.
    let boot = sim.motor_steps();
    m.enable().unwrap();
    m.home(&[]).unwrap();
    // Per motor, the levels its STEP was found at after a fault.
    let mut seen = vec![[false; 2]; cfg.steppers.len()];
    for ms in [101, 227, 337] {
        m.move_to([Some(140.0), Some(130.0), Some(9.0)], 200.0)
            .unwrap();
        mirror_holds(&m, &sim, "before the fault");
        let inj = sim.device(0).fault_injector();
        let clk = m.clock();
        std::thread::scope(|s| {
            clk.spawn_scoped(s, "fault", || {
                clk.sleep(Duration::from_millis(ms));
                inj.inject(
                    kiseki_proto::Fault {
                        source: kiseki_proto::FaultSource::System,
                        code: kiseki_proto::FaultCode::Late,
                        severity: kiseki_proto::Severity::StopMotion,
                        tick: 0,
                        detail: 0,
                    },
                    false,
                );
            })
            .unwrap();
            let r = m
                .move_to([Some(30.0), Some(40.0), Some(60.0)], 100.0)
                .and_then(|_| m.wait_idle());
            r.unwrap_err();
        });
        let steps = sim.motor_steps();
        for ((s, n), b) in seen.iter_mut().zip(&steps).zip(&boot) {
            s[usize::from((n - b) % 2 != 0)] = true;
        }
        m.recover().unwrap();
        m.home(&[]).unwrap();
        mirror_holds(&m, &sim, &format!("homed after the fault at {ms} ms"));
    }
    for (s, stepper) in seen.iter().zip(&cfg.steppers) {
        if stepper.name.starts_with("belt") {
            assert_eq!(*s, [true; 2], "{}", stepper.name);
        }
    }
    m.shutdown().unwrap();
    sim.stop();
}

/// A driver that is not in the image's mode moves half as far or twice as
/// far: what the device's CHOPCONF check prevents, and what a test on the
/// simulator would see.
#[test]
fn a_driver_in_the_other_mode_moves_half_or_double() {
    for edges in [StepEdges::Both, StepEdges::Rising] {
        let cfg = trident(edges == StepEdges::Both);
        let (m, sim) = bring_up(&cfg, &options());
        m.home(&[]).unwrap();
        let x = 10.0;
        let start = sim.motor_steps();
        let host =
            |m: &Machine| -> Vec<i64> { m.position().motors.iter().map(|p| p.usteps).collect() };
        let from = host(&m);
        // Behind the host's and the device's back.
        for s in &cfg.steppers {
            let t = sim.device(s.motor.device).tmc();
            let mut t = t.lock().unwrap();
            let c = &mut t.chips[usize::from(s.motor.index)];
            c.set_raw(CHOPCONF, c.raw(CHOPCONF) ^ DEDGE);
        }
        m.force_move([Some(x), None, None], Some(20.0)).unwrap();
        m.wait_idle().unwrap();
        m.clock().sleep(Duration::from_millis(200));
        let want: Vec<i64> = host(&m).iter().zip(&from).map(|(a, b)| a - b).collect();
        let took: Vec<i64> = sim
            .motor_steps()
            .iter()
            .zip(&start)
            .map(|(a, b)| a - b)
            .collect();
        assert!(want.iter().any(|w| w.abs() > 100), "{want:?}");
        for (w, t) in want.iter().zip(&took) {
            match edges {
                StepEdges::Both => assert!((2 * t - w).abs() <= 1, "{want:?} {took:?}"),
                StepEdges::Rising => assert_eq!(*t, 2 * w),
            }
        }
        drop(m);
        sim.stop();
    }
}
