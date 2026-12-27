// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Emergency stop buttons: the device stops itself, the host the others.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]

use crate::common;
use common::*;
use kiseki_machine::sim::{Reattach, SimPrinter};
use kiseki_machine::*;
use kiseki_sim::InputSource;
use std::sync::{Arc, Mutex};
use std::time::Duration;

const REASON: &str = "emergency stop (button `knob`)";

/// CoreXY of two devices, the button on the toolhead's (pressed or cut:
/// high).
fn cfg(test: &str) -> kiseki_config::PrinterConfig {
    let text = std::fs::read_to_string(root().join("configs/sim/corexy-4z-ebb36.kdl")).unwrap();
    config_text(
        test,
        &format!("{text}\nemergency-stop \"knob\" input=\"tool:ENDSTOP-PB6\" trigger=\"high\"\n"),
    )
}

fn press(cfg: &kiseki_config::PrinterConfig, sim: &SimPrinter, down: bool) {
    let i = &cfg.emergency_stops[0].input;
    sim.device(i.device)
        .set_input(usize::from(i.index), InputSource::Level(down));
}

fn faulted(m: &Machine) -> String {
    match m.state() {
        State::Faulted(why) => why,
        s => panic!("{s}"),
    }
}

/// Every stop the machine tells its owner of.
fn told(m: &Machine) -> Arc<Mutex<Vec<StopBy>>> {
    let v = Arc::new(Mutex::new(Vec::new()));
    let w = v.clone();
    m.set_stop_notice(Some(Arc::new(move |by| w.lock().unwrap().push(by))));
    v
}

#[test]
fn a_press_mid_move_stops_every_device() {
    let cfg = cfg("stop-move");
    let (m, sim) = bring_up(&cfg, &sim_opts([280.0, 280.0, 5.0]));
    let told = told(&m);
    m.home(&[]).unwrap();
    let r = std::thread::scope(|s| {
        let h = m
            .clock()
            .spawn_scoped(s, "op", || {
                m.move_to([Some(20.0), Some(30.0), Some(40.0)], 30.0)
            })
            .unwrap();
        m.clock().sleep(Duration::from_millis(600));
        press(&cfg, &sim, true);
        m.clock().sleep(Duration::from_millis(200));
        // Both devices stand: the button's and the mainboard.
        let a = sim.motor_steps();
        m.clock().sleep(Duration::from_millis(200));
        assert_eq!(a, sim.motor_steps());
        h.join().unwrap()
    });
    assert!(matches!(r, Err(MachineError::Faulted(_))), "{r:?}");
    assert_eq!(faulted(&m), REASON);
    assert_eq!(
        told.lock().unwrap().as_slice(),
        [StopBy::Button("knob".into())]
    );
    // Held: no recover. Released: a recover, and the button works again.
    let e = m.recover().unwrap_err();
    assert!(matches!(e, MachineError::StopButtonHeld { .. }), "{e}");
    press(&cfg, &sim, false);
    m.clock().sleep(Duration::from_millis(50));
    m.recover().unwrap();
    assert_eq!(m.state(), State::Ready);
    m.clock().sleep(Duration::from_millis(500));
    assert_eq!(m.state(), State::Ready);
    press(&cfg, &sim, true);
    m.clock().sleep(Duration::from_millis(200));
    assert_eq!(faulted(&m), REASON);
    drop(m);
    sim.stop();
}

/// A press while the machine is faulted for another reason still reaches
/// the owner; the first reason stays.
#[test]
fn a_press_while_faulted_is_told() {
    let cfg = cfg("stop-faulted");
    let (m, sim) = bring_up(&cfg, &sim_opts([150.0, 150.0, 6.0]));
    let told = told(&m);
    m.halt("first");
    press(&cfg, &sim, true);
    m.clock().sleep(Duration::from_millis(1500));
    assert!(faulted(&m).contains("first"));
    assert_eq!(told.lock().unwrap().len(), 1);
    drop(m);
    sim.stop();
}

/// Held (or its wire cut) at bring-up: the machine comes up and faults, and
/// an owner that installs its notice later still hears of it.
#[test]
fn a_button_held_at_bring_up_faults_the_machine() {
    let cfg = cfg("stop-held");
    let (sim, links) = SimPrinter::spawn(&cfg, &sim_opts([150.0, 150.0, 6.0])).unwrap();
    press(&cfg, &sim, true);
    let m = Machine::start(cfg.clone(), links, MachineOptions::default()).unwrap();
    m.clock().sleep(Duration::from_millis(300));
    assert_eq!(faulted(&m), REASON);
    assert_eq!(told(&m).lock().unwrap().len(), 1);
    press(&cfg, &sim, false);
    m.clock().sleep(Duration::from_millis(50));
    m.recover().unwrap();
    drop(m);
    sim.stop();
}

/// A tap released before anyone reported it: the recover that comes right
/// after reports it instead of undoing it.
#[test]
fn a_recover_does_not_undo_an_unreported_press() {
    let cfg = cfg("stop-tap");
    let (m, sim) = bring_up(&cfg, &sim_opts([150.0, 150.0, 6.0]));
    let told = told(&m);
    for n in 0..40u64 {
        if n % 2 == 1 {
            m.halt("first");
        }
        m.clock().sleep(Duration::from_millis(200 + n * 3 % 20));
        told.lock().unwrap().clear();
        press(&cfg, &sim, true);
        m.clock().sleep(Duration::from_millis(25 + n % 8));
        press(&cfg, &sim, false);
        let r = m.recover();
        m.clock().sleep(Duration::from_millis(100));
        // Reported by the service pass, before the recover, or by the
        // recover, which then fails.
        assert!(!told.lock().unwrap().is_empty(), "{n}: {r:?}");
        m.recover().unwrap();
    }
    drop(m);
    sim.stop();
}

/// The button's device stops by itself: its link is cut, and the host does
/// not notice before 500 ms.
#[test]
fn a_press_stops_its_device_with_the_link_cut() {
    let text = std::fs::read_to_string(root().join("configs/sim/corexy-4z-ebb36.kdl")).unwrap();
    let cfg = config_text(
        "stop-cut",
        &format!("{text}\nemergency-stop \"knob\" input=\"main:Z-STOP\" trigger=\"high\"\n"),
    );
    let (m, sim) = bring_up(&cfg, &sim_opts([280.0, 280.0, 5.0]));
    m.home(&[]).unwrap();
    m.set_temperature("bed", 60.0).unwrap();
    let heating = || {
        let th = sim.device(0).thermal();
        th.lock().unwrap().heater_on.iter().any(|on| *on)
    };
    std::thread::scope(|s| {
        let h = m
            .clock()
            .spawn_scoped(s, "op", || m.move_to([Some(20.0), None, None], 30.0))
            .unwrap();
        m.clock().sleep(Duration::from_millis(600));
        assert!(heating());
        sim.device(0).mute(true);
        press(&cfg, &sim, true);
        m.clock().sleep(Duration::from_millis(30));
        let a = sim.motor_steps();
        m.clock().sleep(Duration::from_millis(30));
        assert_eq!(a, sim.motor_steps(), "still moving");
        assert!(!heating());
        h.join().unwrap().unwrap_err();
    });
    drop(m);
    sim.stop();
}

#[test]
fn a_device_that_reset_is_watched_again_after_a_recover() {
    let cfg = cfg("stop-reset");
    let (m, sim) = bring_up(&cfg, &sim_opts([150.0, 150.0, 6.0]));
    sim.device(cfg.emergency_stops[0].input.device).reboot();
    m.clock().sleep(Duration::from_millis(200));
    m.halt("first");
    m.recover().unwrap();
    press(&cfg, &sim, true);
    m.clock().sleep(Duration::from_millis(200));
    assert_eq!(faulted(&m), REASON);
    drop(m);
    sim.stop();
}

/// A second press while faulted is told as the first was.
#[test]
fn a_second_press_is_told() {
    let cfg = cfg("stop-second");
    let (m, sim) = bring_up(&cfg, &sim_opts([150.0, 150.0, 6.0]));
    let told = told(&m);
    for n in 1..=3 {
        press(&cfg, &sim, true);
        m.clock().sleep(Duration::from_millis(200));
        press(&cfg, &sim, false);
        m.clock().sleep(Duration::from_millis(500));
        assert_eq!(told.lock().unwrap().len(), n);
    }
    m.recover().unwrap();
    drop(m);
    sim.stop();
}

/// The session `cfg` dies, `between` happens, and one of `next` begins.
fn restart(
    cfg: &kiseki_config::PrinterConfig,
    next: &kiseki_config::PrinterConfig,
    between: impl FnOnce(&SimPrinter),
) -> (Result<Machine, MachineError>, SimPrinter) {
    let (sim, links) = SimPrinter::spawn(cfg, &sim_opts([150.0, 150.0, 6.0])).unwrap();
    let mut ports: Vec<Reattach> = links
        .into_iter()
        .map(|l| Reattach::new(l).unwrap())
        .collect();
    let l = ports.iter_mut().map(Reattach::link).collect();
    let m = Machine::start(cfg.clone(), l, MachineOptions::default()).unwrap();
    for p in &ports {
        p.sever();
    }
    let _ = sim.clock().spawn_daemon("dead", move || drop(m));
    between(&sim);
    sim.clock().sleep(Duration::from_millis(100));
    let l = ports.iter_mut().map(Reattach::link).collect();
    let r = Machine::start(next.clone(), l, MachineOptions::default());
    (r, sim)
}

/// The next session's config has no button: the board stops watching it,
/// though it is held all along.
#[test]
fn a_button_gone_from_the_config_is_not_watched() {
    let cfg = cfg("stop-gone");
    let mut none = cfg.clone();
    none.emergency_stops.clear();
    let (m, sim) = restart(&cfg, &none, |sim| press(&cfg, sim, true));
    let m = m.unwrap();
    m.clock().sleep(Duration::from_millis(500));
    assert!(!matches!(m.state(), State::Faulted(_)), "{}", m.state());
    drop(m);
    sim.stop();
}

/// A locked-out board that still watches a button says why it is locked.
#[test]
fn a_locked_out_board_with_a_button_names_its_fault() {
    let cfg = cfg("stop-lock");
    let di = cfg.emergency_stops[0].input.device;
    let (r, sim) = restart(&cfg, &cfg, |sim| sim.device(di).inject_tick_overrun());
    let e = r.err().unwrap();
    assert!(matches!(e.root(), MachineError::LockedOut { .. }), "{e}");
    sim.stop();
}
