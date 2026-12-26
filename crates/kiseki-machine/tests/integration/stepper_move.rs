// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! One motor by itself (`Machine::force_move_stepper`,
//! `Machine::stepper_buzz`), on the simulated Sovol SV08 in virtual time.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]

use crate::common::*;
use crate::gantry_level;
use crate::motor_groups::{Script, refuse};
use kiseki_config::PrinterConfig;
use kiseki_machine::sim::{SimOptions, SimPrinter};
use kiseki_machine::*;
use kiseki_proto::{EndpointId, MotorGroupError, MotorGroupSetEp};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

const Z: [&str; 4] = ["z1", "z2", "z3", "z4"];

/// Switched on with the nozzle `z` above a bed under a level gantry, not
/// homed.
fn on(c: &PrinterConfig, z: f64) -> (Machine, SimPrinter) {
    let so = SimOptions {
        motor_groups: true,
        ..sim_opts([175.0, 150.0, z])
    };
    let (sim, links) = SimPrinter::spawn(c, &so).unwrap();
    let m = Machine::start(c.clone(), links, MachineOptions::default()).unwrap();
    m.enable().unwrap();
    (m, sim)
}

fn end(m: Machine, sim: SimPrinter) {
    m.shutdown().unwrap();
    sim.stop();
}

fn near(a: f64, b: f64, by: f64) -> bool {
    (a - b).abs() < by
}

#[test]
fn each_motor_moves_alone_up_and_back() {
    let c = gantry_level::cfg("onem-each", &[]);
    let (m, sim) = on(&c, 12.0);
    let q = c.gantry_level.clone().unwrap();
    let start = sim.motor_mm();
    for (i, name) in Z.iter().enumerate() {
        let (axis, up) = m.force_move_stepper(name, 1.0, None).unwrap();
        assert_eq!(axis, kiseki_config::Axis::Z);
        assert!(near(up, 1.0, 0.002), "{up}");
        let mm = sim.motor_mm();
        for (k, (a, b)) in mm.iter().zip(&start).enumerate() {
            let want = if k == q.motors[i] { 1.0 } else { 0.0 };
            assert!(near(a - b, want, 0.002), "{name}: motor {k} {}", a - b);
        }
        // + lifts the corner: the nozzle's gap grows.
        assert!(sim.nozzle_gap().unwrap() > 12.1);
        let (_, back) = m.force_move_stepper(name, -1.0, Some(4.0)).unwrap();
        assert_eq!(back, -up);
        assert_eq!(sim.motor_mm(), start, "{name}");
        assert!(m.motor_groups().iter().all(|g| g.joined));
    }
    assert_eq!((m.homed(), m.state()), ([false; 3], State::Ready));
    end(m, sim);
}

#[test]
fn only_the_axis_of_the_motor_is_unhomed() {
    let c = gantry_level::cfg("onem-unhome", &[]);
    let (m, sim) = on(&c, 12.0);
    m.home(&[]).unwrap();
    // Refused: nothing moved, nothing unhomed.
    let before = sim.motor_mm();
    for (name, d, speed, want) in [
        ("z1", 5.01, None, "at most 5 mm"),
        ("z1", -5.01, None, "at most 5 mm"),
        ("z1", 0.0, None, "nothing to move"),
        ("z1", f64::NAN, None, "not a number"),
        ("z1", 1.0, Some(0.0), "above 0"),
        ("z9", 1.0, None, "no stepper `z9`"),
        ("z", 1.0, None, "z1, z2, z3, z4"),
        ("belt-a", 1.0, None, "more than one axis"),
        ("extruder", 1.0, None, "drives no axis"),
    ] {
        let e = m.force_move_stepper(name, d, speed).unwrap_err();
        assert!(matches!(e, MachineError::Refused(_)), "{e:?}");
        assert!(e.to_string().contains(want), "{name} {d}: {e}");
    }
    assert_eq!(m.homed(), [true; 3]);
    assert_eq!(sim.motor_mm(), before);
    m.force_move_stepper("z3", -5.0, None).unwrap();
    assert_eq!(m.homed(), [true, true, false]);
    end(m, sim);
}

/// What one motor was moved is part of the gantry's level: a run after it
/// finds it and takes it back.
#[test]
fn levelling_takes_back_what_one_motor_was_moved() {
    let c = gantry_level::cfg("onem-level", &[]);
    let (m, sim) = on(&c, 12.0);
    m.force_move_stepper("z2", 0.8, None).unwrap();
    m.home(&[]).unwrap();
    let r = m
        .quad_gantry_level(&Default::default(), &mut |_| {})
        .unwrap();
    println!("{:?}", r.total);
    for (t, want) in r.total.iter().zip([0.2, -0.6, 0.2, 0.2]) {
        assert!(near(t.2, want, 0.01), "{t:?}");
    }
    end(m, sim);
}

#[test]
fn a_refused_split_moves_nothing() {
    let c = gantry_level::cfg("onem-split", &[]);
    let (m, sim) = on(&c, 12.0);
    m.home(&[]).unwrap();
    let before = sim.motor_mm();
    let s = Script::install(
        &sim,
        vec![(MotorGroupSetEp::REQ_ID, vec![refuse(MotorGroupError::Busy)])],
    );
    let e = m.force_move_stepper("z1", 1.0, None).unwrap_err();
    assert!(s.used_up());
    assert!(e.to_string().contains("nothing moved"), "{e}");
    assert_eq!((m.homed(), m.state()), ([true; 3], State::Ready));
    assert_eq!(sim.motor_mm(), before);
    end(m, sim);
}

/// Stopped part way: how far it came is unknown, and levelling says so.
#[test]
fn an_abort_faults_and_levelling_is_refused_after_it() {
    let c = gantry_level::cfg("onem-abort", &[]);
    let (m, sim) = on(&c, 12.0);
    m.home(&[]).unwrap();
    let r = std::thread::scope(|s| {
        let m_ = &m;
        let t = m
            .clock()
            .spawn_scoped(s, "aborter", move || {
                m_.clock().sleep(Duration::from_millis(800));
                m_.abort();
            })
            .unwrap();
        let r = m.force_move_stepper("z1", 4.0, Some(2.0));
        t.join().unwrap();
        r
    });
    assert!(matches!(r, Err(MachineError::Faulted(_))), "{r:?}");
    assert_eq!(m.homed(), [false; 3]);
    m.recover().unwrap();
    m.home(&[]).unwrap();
    let e = m
        .quad_gantry_level(&Default::default(), &mut |_| {})
        .unwrap_err()
        .to_string();
    assert!(e.contains("unknown") && e.contains("M84"), "{e}");
    end(m, sim);
}

// ------------------------------------------------------- STEPPER_BUZZ

/// `STEPPER_BUZZ` of `name` while every motor is read each 5 ms: the
/// result, and the time and the positions relative to the start.
fn buzz(m: &Machine, sim: &SimPrinter, name: &str) -> (Result<bool, MachineError>, Trace) {
    let start = sim.motor_mm();
    let done = AtomicBool::new(false);
    let (done_, clk) = (&done, m.clock());
    std::thread::scope(|s| {
        let watcher = clk
            .spawn_scoped(s, "watcher", move || {
                let t0 = clk.now();
                let mut seen = Vec::new();
                for _ in 0..5_000 {
                    if done_.load(Ordering::SeqCst) {
                        break;
                    }
                    let at = sim.motor_mm();
                    let by = at.iter().zip(&start).map(|(a, b)| a - b).collect();
                    seen.push((clk.elapsed(t0).as_secs_f64(), by));
                    clk.sleep(Duration::from_millis(5));
                }
                seen
            })
            .unwrap();
        let r = m.stepper_buzz(name);
        done.store(true, Ordering::SeqCst);
        (r, watcher.join().unwrap())
    })
}

type Trace = Vec<(f64, Vec<f64>)>;

fn motor(c: &PrinterConfig, name: &str) -> usize {
    c.steppers.iter().position(|s| s.name == name).unwrap()
}

/// Five times there first and back, half a second each way, with a rest of
/// 750 ms after each: a Z motor, a belt motor and the cold extruder's.
/// Every other motor stands still.
#[test]
fn a_buzz_goes_there_and_back_five_times() {
    let c = gantry_level::cfg("buzz-each", &[]);
    let (m, sim) = on(&c, 12.0);
    for name in ["z3", "belt-a", "extruder"] {
        let i = motor(&c, name);
        let before = sim.motor_mm();
        let (r, seen) = buzz(&m, &sim, name);
        assert!(!r.unwrap(), "the motors were on");
        assert_eq!(sim.motor_mm(), before, "{name}");
        // Times at which it leaves its place and is back at it.
        let (mut left, mut back) = (Vec::new(), Vec::new());
        let mut away = false;
        for (t, by) in &seen {
            for (k, d) in by.iter().enumerate() {
                assert!(k == i || *d == 0.0, "{name}: motor {k} moved {d}");
            }
            assert!((-0.002..1.002).contains(&by[i]), "{name}: {}", by[i]);
            let now = by[i] > 0.01;
            if now != away {
                if now { &mut left } else { &mut back }.push(*t);
                away = now;
            }
        }
        let top = seen.iter().fold(0.0, |a: f64, s| a.max(s.1[i]));
        assert!(near(top, 1.0, 0.002), "{name}: {top}");
        assert_eq!((left.len(), back.len()), (5, 5), "{name}");
        for (l, b) in left.iter().zip(&back) {
            assert!((0.95..1.2).contains(&(b - l)), "{name}: away {}", b - l);
        }
        for (b, l) in back.iter().zip(&left[1..]) {
            assert!((0.74..0.95).contains(&(l - b)), "{name}: rest {}", l - b);
        }
        let end = seen.last().unwrap().0 - back[4];
        assert!((0.74..0.95).contains(&end), "{name}: last rest {end}");
    }
    assert!(m.motor_groups().iter().all(|g| g.joined));
    end(m, sim);
}

/// Homed axes stay homed and where they are, and levelling finds nothing
/// to take back.
#[test]
fn a_buzz_leaves_no_trace() {
    let c = gantry_level::cfg("buzz-homed", &[]);
    let (m, sim) = on(&c, 12.0);
    m.home(&[]).unwrap();
    let at = m.position().toolhead;
    for name in ["z2", "belt-b"] {
        m.stepper_buzz(name).unwrap();
    }
    assert_eq!(m.homed(), [true; 3]);
    assert_eq!(m.position().toolhead, at);
    let r = m
        .quad_gantry_level(&Default::default(), &mut |_| {})
        .unwrap();
    assert_eq!(r.rounds, 0);
    end(m, sim);
}

/// Motors that are off are all switched on and stay on. A name that is not
/// there switches nothing on.
#[test]
fn a_buzz_switches_the_motors_on() {
    let c = gantry_level::cfg("buzz-off", &[]);
    let (m, sim) = on(&c, 12.0);
    m.disable().unwrap();
    let e = m.stepper_buzz("z9").unwrap_err().to_string();
    assert!(e.contains("no stepper `z9`") && e.contains("z1, z2"), "{e}");
    assert_eq!(m.state(), State::Configured);
    assert!(m.stepper_buzz("z1").unwrap());
    assert_eq!((m.state(), m.homed()), (State::Ready, [false; 3]));
    end(m, sim);
}

/// An abort in a move and in a rest: both end it at once with a fault. In a
/// rest the motor is back, so what the Z motors differ by is still known.
#[test]
fn an_abort_ends_a_buzz_in_a_move_and_in_a_rest() {
    let c = gantry_level::cfg("buzz-abort", &[]);
    for (ms, resting) in [(300, false), (1400, true)] {
        let (m, sim) = on(&c, 12.0);
        m.home(&[]).unwrap();
        let clk = m.clock().clone();
        let r = std::thread::scope(|s| {
            let m_ = &m;
            let t = m
                .clock()
                .spawn_scoped(s, "aborter", move || {
                    m_.clock().sleep(Duration::from_millis(ms));
                    m_.abort();
                    m_.clock().now()
                })
                .unwrap();
            let r = m.stepper_buzz("z1");
            let took = clk.elapsed(t.join().unwrap());
            assert!(took < Duration::from_millis(300), "{ms}: {took:?}");
            r
        });
        assert!(matches!(r, Err(MachineError::Faulted(_))), "{r:?}");
        assert_eq!(m.homed(), [false; 3]);
        m.recover().unwrap();
        assert!(m.motor_groups().iter().all(|g| g.joined));
        m.home(&[]).unwrap();
        let level = m.quad_gantry_level(&Default::default(), &mut |_| {});
        if resting {
            assert_eq!(level.unwrap().rounds, 0);
        } else {
            let e = level.unwrap_err().to_string();
            assert!(e.contains("unknown"), "{e}");
        }
        end(m, sim);
    }
}
