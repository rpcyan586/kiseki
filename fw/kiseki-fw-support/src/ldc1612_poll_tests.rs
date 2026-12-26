// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
//! Host tests of the stepped LDC1612 session against a register-level chip
//! whose transfers take bus time.

#![allow(
    clippy::indexing_slicing,
    clippy::arithmetic_side_effects,
    clippy::unwrap_used
)]

extern crate std;

use super::*;
use kiseki_proto::EddyProbeBus;
use std::collections::BTreeMap;
use std::vec::Vec;

const ADDR: u8 = 0x2A;
const BUILT: BuiltBus = BuiltBus {
    board_index: Some(0),
    scl: 0x16,
    sda: 0x17,
};
const SLOW: EddyProbeBusMode = EddyProbeBusMode {
    khz: 100,
    internal_pull_ups: true,
};
const FAST: EddyProbeBusMode = EddyProbeBusMode::DEFAULT;

fn cfg(m: EddyProbeBusMode) -> EddyProbeConfig {
    EddyProbeConfig {
        eddy_probe: 0,
        bus: EddyProbeBus::Board(0),
        bus_mode: m.code(),
        address: ADDR,
        channel: 0,
        rcount: 2999,
        settlecount: 750,
        clock_dividers: 0x2001,
        idrive: 15,
        deglitch: 5,
        clock: kiseki_proto::EddyProbeClock::External,
        stale_ticks: 480_000,
        sample_offset_ticks: 0,
        far_status: 0,
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Ev {
    Release(bool),
    Open(EddyProbeBusMode),
    Read(u8),
    Write(u8, u16),
}

struct Bus {
    t: u32,
    khz: u32,
    regs: BTreeMap<u8, u16>,
    ev: Vec<(u32, Ev)>,
    fail: Option<Failed>,
}

impl Bus {
    fn new(t: u32) -> Self {
        let mut b = Self {
            t,
            khz: 400,
            regs: BTreeMap::new(),
            ev: Vec::new(),
            fail: None,
        };
        b.power_up();
        b
    }
    fn power_up(&mut self) {
        self.regs.clear();
        self.regs
            .insert(ldc::reg::MANUFACTURER_ID, ldc::MANUFACTURER_TI);
        self.regs.insert(ldc::reg::DEVICE_ID, ldc::DEVICE_LDC161X);
    }
    fn configured(&self) -> bool {
        self.regs
            .get(&ldc::reg::CONFIG)
            .is_some_and(|c| c & ldc::config_bits::SLEEP_MODE_EN == 0)
    }
    fn convert(&mut self, v: u32) {
        self.convert_with(v, 0);
    }
    /// A conversion that ends with `flags` in STATUS.
    fn convert_with(&mut self, v: u32, flags: u16) {
        self.regs
            .insert(ldc::reg::STATUS, ldc::status::unreadconv(0) | flags);
        self.regs.insert(ldc::reg::data_msb(0), (v >> 16) as u16);
        self.regs.insert(ldc::reg::data_lsb(0), v as u16);
    }
    fn data_reads(&self) -> usize {
        let msb = Ev::Read(ldc::reg::data_msb(0));
        self.ev.iter().filter(|e| e.1 == msb).count()
    }
    fn traffic(&self) -> usize {
        let on_wire = |e: &&(u32, Ev)| matches!(e.1, Ev::Read(_) | Ev::Write(..));
        self.ev.iter().filter(on_wire).count()
    }
}

impl PollBus for Bus {
    const TICKS_PER_US: u32 = 48;
    fn now(&mut self) -> u32 {
        self.t = self.t.wrapping_add(4);
        self.t
    }
    fn release(&mut self, p: bool) {
        self.ev.push((self.t, Ev::Release(p)));
    }
    fn open(&mut self, m: EddyProbeBusMode) {
        self.khz = u32::from(m.khz);
        self.ev.push((self.t, Ev::Open(m)));
    }
    fn transfer(&mut self, a: u8, w: &[u8], r: &mut [u8], us: u32) -> Result<(), Failed> {
        assert_eq!(a, ADDR);
        if let Some(f) = self.fail {
            self.t = self.t.wrapping_add(if f.nack { 1_200 } else { us * 48 });
            return Err(f);
        }
        let bits = (w.len() + r.len() + 2) as u32 * 9;
        self.t = self.t.wrapping_add(bits * 48_000 / self.khz);
        if r.is_empty() {
            let v = u16::from_be_bytes([w[1], w[2]]);
            self.ev.push((self.t, Ev::Write(w[0], v)));
            if w[0] == ldc::reg::RESET_DEV {
                self.power_up();
            } else {
                self.regs.insert(w[0], v);
            }
        } else {
            self.ev.push((self.t, Ev::Read(w[0])));
            let v = self.regs.get(&w[0]).copied().unwrap_or(0);
            r.copy_from_slice(&v.to_be_bytes());
            if w[0] == ldc::reg::STATUS {
                self.regs.insert(ldc::reg::STATUS, 0);
            }
        }
        Ok(())
    }
}

#[derive(Default)]
struct Dev {
    job: Option<EddyProbeConfig>,
    cfg: Option<EddyProbeConfig>,
    taken: Option<EddyProbeConfig>,
    results: Vec<EddyProbeConfigResult>,
    readings: Vec<(EddyProbeReading, Option<(u32, u32)>)>,
}

impl PollLink for Dev {
    fn take_job(&mut self) -> Option<EddyProbeConfig> {
        self.taken = self.job.take();
        if self.taken.is_some() {
            self.cfg = None;
        }
        self.taken
    }
    fn config(&self) -> Option<EddyProbeConfig> {
        self.cfg
    }
    fn push(&mut self, r: EddyProbeReading, p: Option<(u32, u32)>) {
        self.readings.push((r, p));
    }
    fn finish(&mut self, r: EddyProbeConfigResult) {
        self.cfg = r.ok().and(self.taken);
        self.results.push(r);
    }
}

/// Step for `us`.
fn run(e: &mut EddyPoll, b: &mut Bus, d: &mut Dev, us: u32) {
    let t = b.t;
    while b.t.wrapping_sub(t) < us * 48 {
        e.step(b, d, &BUILT);
    }
}

fn configured(t: u32, m: EddyProbeBusMode) -> (EddyPoll, Bus, Dev) {
    configured_with(t, cfg(m))
}

fn configured_with(t: u32, c: EddyProbeConfig) -> (EddyPoll, Bus, Dev) {
    let mut b = Bus::new(t);
    let mut e = EddyPoll::new(t);
    let mut d = Dev {
        job: Some(c),
        ..Default::default()
    };
    while d.results.is_empty() {
        e.step(&mut b, &mut d, &BUILT);
    }
    assert!(d.results[0].is_ok(), "{:?}", d.results);
    assert!(b.configured());
    (e, b, d)
}

#[test]
fn a_job_runs_at_its_mode_and_polls_follow_the_period_over_a_tick_wrap() {
    for (m, period) in [(FAST, 1_000), (SLOW, 2_000)] {
        // The tick wraps 20 ms in.
        let (mut e, mut b, mut d) = configured(0u32.wrapping_sub(20_000 * 48), m);
        let opened: Vec<_> = b.ev.iter().filter(|x| matches!(x.1, Ev::Open(_))).collect();
        assert_eq!(opened.last().unwrap().1, Ev::Open(m));
        b.ev.clear();
        run(&mut e, &mut b, &mut d, 100_000);
        let polls: Vec<u32> =
            b.ev.iter()
                .filter(|x| x.1 == Ev::Read(ldc::reg::STATUS))
                .map(|x| x.0)
                .collect();
        assert!(
            polls.len() as u32 >= 100_000 / period - 2,
            "{}",
            polls.len()
        );
        for w in polls.windows(2) {
            let us = w[1].wrapping_sub(w[0]) / 48;
            assert!(us.abs_diff(period) <= 2, "{us} at {}", m.khz);
        }
        assert!(d.readings.is_empty());
        b.convert(0x0123_4567);
        run(&mut e, &mut b, &mut d, 3_000);
        let (r, p) = d.readings[0];
        assert_eq!(r, EddyProbeReading::Data(0x0123_4567));
        let (dur, interval) = p.unwrap();
        assert!(dur >= 3 * bus::read_us(m.khz) * 9 / 10, "{dur}");
        assert!(interval.abs_diff(period) <= 2, "{interval}");
    }
}

#[test]
fn another_bus_is_refused_without_traffic() {
    let mut b = Bus::new(0);
    let mut e = EddyPoll::new(0);
    let mut c = cfg(FAST);
    c.bus = EddyProbeBus::Board(1);
    let mut d = Dev {
        job: Some(c),
        ..Default::default()
    };
    run(&mut e, &mut b, &mut d, 5_000);
    assert_eq!(d.results, [Err(EddyProbeError::Bus)]);
    assert_eq!(b.traffic(), 0);
}

#[test]
fn no_acknowledge_is_no_chip_and_a_timeout_is_a_bus_error() {
    for (nack, want) in [(true, EddyProbeError::NoChip), (false, EddyProbeError::Bus)] {
        let mut b = Bus::new(0);
        b.fail = Some(Failed { nack });
        let mut e = EddyPoll::new(0);
        let mut d = Dev {
            job: Some(cfg(FAST)),
            ..Default::default()
        };
        run(&mut e, &mut b, &mut d, 5_000);
        assert_eq!(d.results, [Err(want)]);
        // Nothing is sampled, and a later job starts afresh.
        b.fail = None;
        d.job = Some(cfg(FAST));
        run(&mut e, &mut b, &mut d, 20_000);
        assert!(d.results[1].is_ok());
        assert!(d.readings.is_empty());
    }
}

#[test]
fn a_wrong_chip_is_named() {
    let mut b = Bus::new(0);
    b.regs.insert(ldc::reg::DEVICE_ID, 0x1234);
    let mut e = EddyPoll::new(0);
    let mut d = Dev {
        job: Some(cfg(FAST)),
        ..Default::default()
    };
    run(&mut e, &mut b, &mut d, 5_000);
    assert_eq!(d.results, [Err(EddyProbeError::WrongChip(0x5449_1234))]);
}

/// A failed poll pushes `Bus` (which faults an armed trigger) before
/// anything else; no value follows until the whole configuration was
/// written again, here to a chip that lost power meanwhile.
#[test]
fn a_failed_poll_says_so_first_and_rewrites_the_chip() {
    let (mut e, mut b, mut d) = configured(0, SLOW);
    b.fail = Some(Failed { nack: true });
    run(&mut e, &mut b, &mut d, 35_000);
    let n = d.readings.len();
    // One attempt per 10 ms pause.
    assert!((3..=4).contains(&n), "{n}");
    assert!(
        d.readings
            .iter()
            .all(|r| *r == (EddyProbeReading::Bus, None))
    );
    assert!(b.ev.iter().any(|x| x.1 == Ev::Release(true)));
    b.fail = None;
    b.power_up();
    b.convert(1);
    b.ev.clear();
    d.readings.clear();
    run(&mut e, &mut b, &mut d, 25_000);
    assert!(b.configured());
    let first = b.ev.iter().find(|x| !matches!(x.1, Ev::Release(_)));
    assert_eq!(first.unwrap().1, Ev::Open(SLOW));
    let status = b.ev.iter().position(|x| x.1 == Ev::Read(ldc::reg::STATUS));
    let wake =
        b.ev.iter()
            .rposition(|x| matches!(x.1, Ev::Write(ldc::reg::CONFIG, _)));
    assert!(wake.unwrap() < status.unwrap(), "polled before configured");
    // The reset dropped the old conversion: nothing was read as a value.
    assert!(d.readings.is_empty(), "{:?}", d.readings);
}

const AHE: u16 = kiseki_proto::EDDY_PROBE_STATUS_AHE;

fn tolerant() -> EddyProbeConfig {
    EddyProbeConfig {
        far_status: AHE,
        ..cfg(FAST)
    }
}

/// Every error bit, with its conversion: said at once, the value not read
/// in that poll, so it cannot count toward a trigger.
#[test]
fn a_fatal_status_is_pushed_and_its_value_is_not_read() {
    for c in [cfg(FAST), tolerant()] {
        let bits = (0..16).map(|i| 1u16 << i);
        for bit in bits.filter(|b| b & ldc::status::ERRORS & !c.far_status != 0) {
            let (mut e, mut b, mut d) = configured_with(0, c);
            b.ev.clear();
            b.convert_with(5, bit);
            run(&mut e, &mut b, &mut d, 3_000);
            let s = ldc::status::unreadconv(0) | bit;
            assert_eq!(d.readings, [(EddyProbeReading::Status(s), None)]);
            assert_eq!(b.data_reads(), 0, "{bit:#x}");
        }
    }
}

/// A coil too far away: `Far` with the tolerance, an error without.
#[test]
fn a_high_amplitude_is_far_only_where_tolerated() {
    let (mut e, mut b, mut d) = configured_with(0, tolerant());
    b.convert_with(5, AHE);
    run(&mut e, &mut b, &mut d, 3_000);
    assert_eq!(d.readings.len(), 1);
    assert_eq!(d.readings[0].0, EddyProbeReading::Far(AHE));
    assert!(d.readings[0].1.is_some());
    // The next one without the flag is a value again.
    b.convert(6);
    run(&mut e, &mut b, &mut d, 3_000);
    assert_eq!(d.readings[1].0, EddyProbeReading::Data(6));

    let (mut e, mut b, mut d) = configured(0, FAST);
    b.convert_with(5, AHE);
    run(&mut e, &mut b, &mut d, 3_000);
    let s = ldc::status::unreadconv(0) | AHE;
    assert_eq!(d.readings, [(EddyProbeReading::Status(s), None)]);
}

/// The flag without a conversion stays latched, but not into another
/// configuration, nor over a failed bus: the chip was written anew.
#[test]
fn a_latched_flag_ends_with_the_configuration() {
    for bus_fails in [false, true] {
        let (mut e, mut b, mut d) = configured_with(0, tolerant());
        b.regs.insert(ldc::reg::STATUS, AHE);
        run(&mut e, &mut b, &mut d, 3_000);
        assert!(d.readings.is_empty());
        if bus_fails {
            b.fail = Some(Failed { nack: false });
            run(&mut e, &mut b, &mut d, 3_000);
            b.fail = None;
            run(&mut e, &mut b, &mut d, 15_000);
            assert_eq!(d.readings.remove(0).0, EddyProbeReading::Bus);
        } else {
            d.job = Some(tolerant());
            run(&mut e, &mut b, &mut d, 20_000);
            assert!(d.results[1].is_ok());
        }
        assert!(d.readings.is_empty() && b.configured());
        b.convert(6);
        run(&mut e, &mut b, &mut d, 3_000);
        assert_eq!(d.readings.len(), 1);
        assert_eq!(d.readings[0].0, EddyProbeReading::Data(6), "{bus_fails}");
    }
}

/// A job that ends in a timeout leaves a bus nobody knows the state of: it
/// is released and opened anew before anything else is sent.
#[test]
fn a_job_that_times_out_recovers_the_bus() {
    let mut b = Bus::new(0);
    let mut e = EddyPoll::new(0);
    let mut d = Dev {
        job: Some(cfg(SLOW)),
        ..Default::default()
    };
    b.fail = Some(Failed { nack: false });
    while d.results.is_empty() {
        e.step(&mut b, &mut d, &BUILT);
    }
    assert_eq!(d.results, [Err(EddyProbeError::Bus)]);
    assert_eq!(b.ev.last().unwrap().1, Ev::Release(true));
    b.fail = None;
    b.ev.clear();
    d.job = Some(cfg(SLOW));
    run(&mut e, &mut b, &mut d, 25_000);
    assert_eq!(b.ev[0].1, Ev::Open(SLOW));
    assert!(d.results[1].is_ok() && b.configured());
}
