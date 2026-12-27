// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The measuring cycle against pin-level MAX31865 slaves.

extern crate std;
use super::*;
use crate::soft_spi::{InputPin, SoftSpi};
use core::convert::Infallible;
use core::task::{Context, Poll, Waker};
use std::cell::RefCell;
use std::rc::Rc;
use std::vec::Vec;

#[path = "shared_spi_tests.rs"]
mod shared;

/// What is wrong with a chip or its sensor.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Ill {
    Fine,
    /// A lead open: full scale, REFIN- above 0.85 VBIAS.
    Open,
    /// The sensor shorted.
    Short,
    /// An input above VDD: conversions halt, the bit comes back at once.
    Overvoltage,
    /// Conversions never end.
    Dead,
    /// No chip: MISO at this level.
    Absent(bool),
    /// The MOSI wire dead: the chip sees this level.
    Mosi(bool),
    /// The write that starts a conversion never arrives.
    NoOneShot,
    /// The write that starts the fault detection never arrives.
    NoDetect,
}

/// One chip: registers, shift state and timers (µs).
struct Slave {
    regs: [u8; 8],
    ill: Ill,
    code: u16,
    cs: bool,
    bits: u32,
    shift: u8,
    addr: Option<u8>,
    out: u8,
    miso: bool,
    /// Configuration written, acted on when CS rises.
    command: Option<u8>,
    converts_at: Option<u64>,
    detects_at: Option<u64>,
    /// XORed into every configuration read.
    config_error: u8,
}

const RESET: [u8; 8] = [0, 0, 0, 0xFF, 0xFF, 0, 0, 0];

impl Slave {
    fn new(code: u16) -> Self {
        Slave {
            regs: RESET,
            ill: Ill::Fine,
            code,
            cs: true,
            bits: 0,
            shift: 0,
            addr: None,
            out: 0,
            miso: true,
            command: None,
            converts_at: None,
            detects_at: None,
            config_error: 0,
        }
    }

    fn reset(&mut self) {
        self.regs = RESET;
        self.converts_at = None;
        self.detects_at = None;
    }

    fn fault(&mut self, bits: u8) {
        self.regs[7] |= bits;
        self.regs[2] |= 1;
    }

    fn time(&mut self, now: u64) {
        if self.ill == Ill::Overvoltage {
            self.fault(0x04);
        }
        if self.detects_at.is_some_and(|t| now >= t) {
            self.detects_at = None;
            self.regs[0] &= !0x0C;
            if self.ill == Ill::Open {
                self.fault(0x20);
            }
        }
        if self.converts_at.is_some_and(|t| now >= t)
            && !matches!(self.ill, Ill::Dead | Ill::Overvoltage)
        {
            self.converts_at = None;
            self.regs[0] &= !0x20;
            let code = match self.ill {
                Ill::Open => 0x7FFF,
                Ill::Short => 0,
                _ => self.code,
            };
            [self.regs[1], self.regs[2]] = (code << 1 | u16::from(self.regs[7] != 0)).to_be_bytes();
            let th = |h: u8, l: u8| u16::from_be_bytes([h, l]) >> 1;
            if code > th(self.regs[3], self.regs[4]) {
                self.fault(0x80);
            }
            if code < th(self.regs[5], self.regs[6]) {
                self.fault(0x40);
            }
        }
    }

    fn select(&mut self, high: bool, now: u64) {
        if high && !self.cs {
            if let Some(c) = self.command.take() {
                self.configure(c, now);
            }
        } else if !high && self.cs {
            self.bits = 0;
            self.addr = None;
        }
        self.cs = high;
    }

    fn configure(&mut self, c: u8, now: u64) {
        if self.ill == Ill::NoOneShot && c & 0x20 != 0
            || self.ill == Ill::NoDetect && c & 0x0C == 0x08
        {
            return;
        }
        // What the driver never writes. A MOSI wire that dies within the
        // byte can make anything of it.
        if !matches!(self.ill, Ill::Mosi(_)) {
            assert!(
                c & 0x02 == 0 || c & 0x2C == 0,
                "fault clear together with a command"
            );
            assert_eq!(c & 0x40, 0, "continuous conversion");
            assert!(c & 0x80 != 0, "bias off");
        }
        self.regs[0] = c & !0x02;
        if c & 0x02 != 0 {
            self.regs[7] = 0;
            self.regs[2] &= !1;
        }
        match c & 0x0C {
            0x0C => self.detects_at = Some(now + 600),
            0 if c & 0x20 != 0 => {
                self.converts_at = Some(now + if c & 1 != 0 { 67_500 } else { 56_000 });
            }
            _ => {}
        }
    }

    /// SCK moved while selected.
    fn clock(&mut self, high: bool, mosi: bool) {
        if !high {
            self.miso = self.out & 0x80 != 0;
            self.out <<= 1;
            return;
        }
        let mosi = match self.ill {
            Ill::Mosi(level) => level,
            _ => mosi,
        };
        self.shift = self.shift << 1 | u8::from(mosi);
        self.bits += 1;
        if self.bits % 8 != 0 {
            return;
        }
        let read = |s: &Self, a: u8| {
            let v = s.regs[usize::from(a & 7)];
            if a == 0 { v ^ s.config_error } else { v }
        };
        match self.addr {
            None => {
                self.addr = Some(self.shift);
                if self.shift & 0x80 == 0 {
                    self.out = read(self, self.shift);
                }
            }
            Some(a) => {
                let n = a.wrapping_add(1);
                self.addr = Some(n);
                if a & 0x80 == 0 {
                    self.out = read(self, n);
                } else if a & 7 == 0 {
                    self.command = Some(self.shift);
                } else {
                    self.regs[usize::from(a & 7)] = self.shift;
                }
            }
        }
    }
}

struct World {
    ns: u64,
    /// This happens to chip 0 at this time (ns).
    event: Option<(u64, Ill)>,
    sck: bool,
    mosi: bool,
    slaves: Vec<Slave>,
    /// An accelerometer on the same wires.
    accel: Option<shared::Accel>,
    /// The last SCK edge with a chip selected: its time and chip.
    edge: Option<(u64, Line)>,
    /// The shortest time between two SCK edges under one chip select, ns:
    /// converters, accelerometer.
    half_ns: [u64; 2],
}

impl World {
    fn clock_edge(&mut self) {
        let selected = match self.accel.as_ref().is_some_and(|a| !a.cs) {
            true => Some(Line::AccelCs),
            false => self.slaves.iter().position(|s| !s.cs).map(Line::Cs),
        };
        let Some(line) = selected else { return };
        if let Some((t, _)) = self.edge.filter(|e| e.1 == line) {
            let half = &mut self.half_ns[usize::from(line == Line::AccelCs)];
            *half = (*half).min(self.ns - t);
        }
        self.edge = Some((self.ns, line));
    }

    fn pass(&mut self, ns: u64) {
        self.ns += ns;
        if let Some((_, ill)) = self.event.take_if(|(at, _)| self.ns >= *at) {
            self.slaves[0].ill = ill;
        }
        let us = self.ns / 1000;
        self.slaves.iter_mut().for_each(|s| s.time(us));
        if let Some(a) = &mut self.accel {
            a.time(self.ns);
        }
    }

    /// No two chips have their chip selects low at once.
    fn one_selected(&self) {
        let accel = self.accel.as_ref().is_some_and(|a| !a.cs);
        let n = self.slaves.iter().filter(|s| !s.cs).count() + usize::from(accel);
        assert!(n <= 1, "{n} chips selected");
    }
}

type Shared = Rc<RefCell<World>>;

#[derive(Clone, Copy, PartialEq)]
enum Line {
    Sck,
    Mosi,
    Miso,
    Cs(usize),
    AccelCs,
}

struct Pin(Shared, Line);

impl embedded_hal::digital::ErrorType for Pin {
    type Error = Infallible;
}

impl Pin {
    fn set(&mut self, high: bool) {
        let w = &mut *self.0.borrow_mut();
        match self.1 {
            Line::Sck => {
                if w.sck != high {
                    w.clock_edge();
                    let mosi = w.mosi;
                    w.slaves
                        .iter_mut()
                        .filter(|s| !s.cs)
                        .for_each(|s| s.clock(high, mosi));
                    if let Some(a) = w.accel.as_mut().filter(|a| !a.cs) {
                        a.clock(high, mosi, w.ns);
                    }
                }
                w.sck = high;
            }
            Line::Mosi => {
                // Else an I2C start or stop to a deselected accelerometer.
                assert!(!w.sck || w.mosi == high, "MOSI moved while SCK is high");
                w.mosi = high;
            }
            Line::Miso => unreachable!(),
            Line::Cs(i) => {
                w.edge = None;
                let us = w.ns / 1000;
                w.slaves[i].select(high, us);
                w.one_selected();
            }
            Line::AccelCs => {
                w.edge = None;
                if let Some(a) = &mut w.accel {
                    a.select(high);
                }
                w.one_selected();
            }
        }
    }
}

impl OutputPin for Pin {
    fn set_low(&mut self) -> Result<(), Infallible> {
        self.set(false);
        Ok(())
    }
    fn set_high(&mut self) -> Result<(), Infallible> {
        self.set(true);
        Ok(())
    }
}

impl InputPin for Pin {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        let w = self.0.borrow();
        if let Some(level) = w.accel.as_ref().and_then(shared::Accel::miso) {
            return Ok(level);
        }
        Ok(match w.slaves.iter().find(|s| !s.cs) {
            Some(s) => match s.ill {
                Ill::Absent(level) => level,
                _ => s.miso,
            },
            None => true,
        })
    }
    fn is_low(&mut self) -> Result<bool, Infallible> {
        self.is_high().map(|h| !h)
    }
}

/// The bus's waits, this many times longer than asked.
struct Delay(Shared, u64);

impl DelayNs for Delay {
    fn delay_ns(&mut self, ns: u32) {
        self.0.borrow_mut().pass(u64::from(ns) * self.1);
    }
}

/// The world's clock: waiting moves it.
#[derive(Clone, Copy)]
struct Time<'a>(&'a RefCell<World>);

impl TaskTime for Time<'_> {
    type Late = ();
    type Instant = u64;
    fn now(self) -> u64 {
        self.0.borrow().ns
    }
    fn after(t: u64, us: u64) -> u64 {
        t + us * 1000
    }
    async fn until(self, t: u64) {
        let d = t.saturating_sub(self.now());
        self.0.borrow_mut().pass(d);
    }
    async fn bounded<F: Future>(self, _us: u64, f: F) -> Result<F::Output, ()> {
        Ok(f.await)
    }
}

struct Seen {
    w: Shared,
    raw: Vec<(usize, u16)>,
    /// When the last value was published, ns.
    last: u64,
    notes: Vec<(usize, State)>,
}

impl Sink for Seen {
    fn publish(&mut self, chip: usize, raw: u16) {
        self.raw.push((chip, raw));
        self.last = self.w.borrow().ns;
    }
    fn note(&mut self, chip: usize, state: State) {
        self.notes.push((chip, state));
    }
}

type Bus<const N: usize> = SoftBus<SoftSpi<Pin, Pin, Pin, Delay>, Pin, N>;

struct Rig<const N: usize> {
    w: Shared,
    bus: Bus<N>,
    chips: [Chip; N],
    seen: Seen,
}

impl<const N: usize> Rig<N> {
    fn new(cfgs: [ChipConfig; N], code: u16) -> Self {
        Self::slowed(cfgs, code, 1)
    }

    /// A bus `slow` times slower than asked.
    fn slowed(cfgs: [ChipConfig; N], code: u16, slow: u64) -> Self {
        let w: Shared = Rc::new(RefCell::new(World {
            ns: 0,
            event: None,
            sck: true,
            mosi: false,
            slaves: (0..N).map(|_| Slave::new(code)).collect(),
            accel: None,
            edge: None,
            half_ns: [u64::MAX; 2],
        }));
        let pin = |l| Pin(w.clone(), l);
        let spi = SoftSpi::new(
            pin(Line::Sck),
            pin(Line::Mosi),
            pin(Line::Miso),
            Delay(w.clone(), slow),
            HALF_PERIOD_NS,
        );
        let cs = core::array::from_fn(|i| pin(Line::Cs(i)));
        Rig {
            bus: SoftBus::new(spi, cs),
            chips: cfgs.map(Chip::new),
            seen: Seen {
                w: w.clone(),
                raw: Vec::new(),
                last: 0,
                notes: Vec::new(),
            },
            w,
        }
    }

    /// One cycle; what was published in it.
    fn cycle(&mut self) -> Vec<(usize, u16)> {
        {
            let mut f = core::pin::pin!(cycle(
                &mut self.bus,
                Time(&self.w),
                &mut self.chips,
                &mut self.seen
            ));
            let mut cx = Context::from_waker(Waker::noop());
            let done = (0..1_000).any(|_| f.as_mut().poll(&mut cx) == Poll::Ready(()));
            assert!(done, "the cycle does not end");
        }
        core::mem::take(&mut self.seen.raw)
    }

    fn slave(&self, i: usize, f: impl FnOnce(&mut Slave)) {
        f(&mut self.w.borrow_mut().slaves[i]);
    }
}

const TWO_50: ChipConfig = ChipConfig {
    three_wire: false,
    hz_50: true,
};
const THREE_60: ChipConfig = ChipConfig {
    three_wire: true,
    hz_50: false,
};

#[test]
fn reads_and_stays_under_83_ms() {
    for (cfg, base) in [(TWO_50, 0x81), (THREE_60, 0x90)] {
        let mut r = Rig::new([cfg], 8_000);
        assert_eq!(r.cycle(), [], "the set-up cycle publishes nothing");
        for code in [8_000, 8_001, 10_000] {
            r.slave(0, |s| s.code = code);
            let t0 = r.w.borrow().ns;
            assert_eq!(r.cycle(), [(0, code * 2)]);
            let ms = (r.w.borrow().ns - t0) as f64 / 1e6;
            assert!(ms < 83.0, "{ms} ms");
            r.slave(0, |s| assert_eq!(s.regs[0], base));
        }
        assert_eq!(r.seen.notes, [(0, State::Good)]);
    }
}

/// Two chips of different settings: each its own value, one waits for the
/// other's longer conversion, and one's fault does not touch the other.
#[test]
fn chips_on_one_bus_are_independent() {
    let mut r = Rig::new([TWO_50, THREE_60], 7_000);
    r.slave(1, |s| s.code = 9_000);
    r.cycle();
    assert_eq!(r.cycle(), [(0, 14_000), (1, 18_000)]);
    r.slave(0, |s| s.ill = Ill::Open);
    let t0 = r.w.borrow().ns;
    assert_eq!(r.cycle(), [(1, 18_000)]);
    assert!(r.w.borrow().ns - t0 < 83_000_000);
    assert_eq!(r.cycle(), [(0, RAW_FULL), (1, 18_000)]);
    r.slave(0, |s| s.ill = Ill::Absent(true));
    assert_eq!(r.cycle(), [(1, 18_000)]);
}

/// Open, shorted and overvoltage: nothing for one cycle, then the end of
/// the scale; good again at once when the fault goes.
#[test]
fn chip_faults_become_the_end_of_the_scale() {
    for (ill, raw, bits) in [
        (Ill::Open, RAW_FULL, 0x20),
        (Ill::Short, 0, 0x40),
        (Ill::Overvoltage, RAW_FULL, 0x04),
    ] {
        let mut r = Rig::new([TWO_50], 8_000);
        r.cycle();
        assert_eq!(r.cycle(), [(0, 16_000)]);
        r.slave(0, |s| s.ill = ill);
        assert_eq!(r.cycle(), [], "{ill:?}: one faulted cycle");
        for _ in 0..3 {
            assert_eq!(r.cycle(), [(0, raw)], "{ill:?}");
        }
        r.slave(0, |s| s.ill = Ill::Fine);
        assert_eq!(r.cycle(), [(0, 16_000)], "{ill:?}: back");
        assert_eq!(
            r.seen.notes,
            [(0, State::Good), (0, State::Fault(bits)), (0, State::Good)],
            "{ill:?}: told once"
        );
        // A single faulted cycle between good ones is never published.
        r.slave(0, |s| s.ill = ill);
        assert_eq!(r.cycle(), []);
        r.slave(0, |s| s.ill = Ill::Fine);
        assert_eq!(r.cycle(), [(0, 16_000)]);
    }
}

/// Four chips and a clock three times slower than asked (what the busy wait
/// makes of it on a Cortex-M0+ or M4) still fit the cycle.
#[test]
fn a_full_slow_bus_stays_under_83_ms() {
    let mut r = Rig::slowed([TWO_50; 4], 8_000, 3);
    for cycle in 0..3 {
        let t0 = r.w.borrow().ns;
        assert_eq!(r.cycle().len(), if cycle == 0 { 0 } else { 4 });
        let ms = (r.w.borrow().ns - t0) as f64 / 1e6;
        assert!(ms < 83.0, "{ms} ms");
    }
}

/// MOSI dead from the start: every write is lost, and nothing is ever
/// published.
#[test]
fn a_mosi_wire_dead_from_the_start_gives_nothing() {
    for level in [false, true] {
        let mut r = Rig::new([TWO_50], 8_000);
        r.slave(0, |s| s.ill = Ill::Mosi(level));
        for _ in 0..20 {
            assert_eq!(r.cycle(), [], "MOSI {level}");
        }
        assert_eq!(r.seen.notes, [(0, State::Lost)], "MOSI {level}");
    }
}

/// MOSI dying while the chip reads, or the chip falling silent, at any
/// moment of a cycle: nothing is published later than 1 ms after it, so
/// `SensorStale` comes as after any other last reading. The sensor heats
/// on, and the old value never comes back; the wire mended, it reads again.
#[test]
fn a_wire_that_dies_while_heating_gives_nothing_from_then_on() {
    for ill in [
        Ill::Mosi(false),
        Ill::Mosi(true),
        Ill::Absent(false),
        Ill::Absent(true),
    ] {
        for at_us in (0..84_000).step_by(250) {
            let mut r = Rig::new([TWO_50], 8_000);
            r.cycle();
            assert_eq!(r.cycle(), [(0, 16_000)]);
            let at = r.w.borrow().ns + at_us * 1_000;
            r.w.borrow_mut().event = Some((at, ill));
            for step in 1..=10 {
                r.slave(0, |s| s.code = 8_000 + 100 * step);
                r.cycle();
            }
            let late = r.seen.last.saturating_sub(at);
            assert!(late < 1_000_000, "{ill:?} at {at_us} us: {late} ns");
            assert_eq!(r.seen.notes.last(), Some(&(0, State::Lost)));
            r.slave(0, |s| s.ill = Ill::Fine);
            let back: Vec<_> = (0..3).flat_map(|_| r.cycle()).collect();
            assert_eq!(back.last(), Some(&(0, 18_000)), "{ill:?} at {at_us} us");
        }
    }
}

/// Only the first half of the fault detection is lost: the detection may not
/// have run, so the cycle publishes nothing, although every later write
/// arrives and the registers read back right.
#[test]
fn a_lost_detection_start_is_not_a_reading() {
    let mut r = Rig::new([TWO_50], 8_000);
    r.cycle();
    assert_eq!(r.cycle(), [(0, 16_000)]);
    r.slave(0, |s| s.ill = Ill::NoDetect);
    for _ in 0..3 {
        assert_eq!(r.cycle(), []);
    }
    assert_eq!(r.seen.notes, [(0, State::Good), (0, State::Lost)]);
    r.slave(0, |s| s.ill = Ill::Fine);
    let back: Vec<_> = (0..3).flat_map(|_| r.cycle()).collect();
    assert_eq!(back.last(), Some(&(0, 16_000)));
}

/// A remainder docs/thermal.md states: a lost start of one conversion
/// repeats one reading, and the next cycle reads anew.
#[test]
fn one_lost_conversion_start_repeats_one_reading() {
    let mut r = Rig::new([TWO_50], 8_000);
    r.cycle();
    assert_eq!(r.cycle(), [(0, 16_000)]);
    r.slave(0, |s| {
        s.code = 9_000;
        s.ill = Ill::NoOneShot;
    });
    assert_eq!(r.cycle(), [(0, 16_000)]);
    r.slave(0, |s| s.ill = Ill::Fine);
    assert_eq!(r.cycle(), [(0, 18_000)]);
}

/// Nothing that answers as configured: never a value, back after one
/// set-up cycle.
#[test]
fn a_lost_chip_publishes_nothing() {
    for ill in [Ill::Absent(true), Ill::Absent(false), Ill::Dead] {
        let mut r = Rig::new([THREE_60], 8_000);
        r.cycle();
        assert_eq!(r.cycle(), [(0, 16_000)]);
        r.slave(0, |s| s.ill = ill);
        for _ in 0..5 {
            assert_eq!(r.cycle(), [], "{ill:?}");
        }
        r.slave(0, |s| {
            s.ill = Ill::Fine;
            s.reset();
        });
        let mut n = 0;
        while r.cycle().is_empty() {
            n += 1;
            assert!(n <= 2, "{ill:?}: not back");
        }
        assert_eq!(r.seen.notes.len(), 3, "{ill:?}: {:?}", r.seen.notes);
    }
}

/// A chip that was reset (power dip): its cycle and the set-up cycle give
/// nothing, then it reads again.
#[test]
fn a_reset_chip_is_set_up_again() {
    let mut r = Rig::new([TWO_50], 8_000);
    r.cycle();
    assert_eq!(r.cycle(), [(0, 16_000)]);
    r.slave(0, Slave::reset);
    assert_eq!(r.cycle(), []);
    assert_eq!(r.cycle(), []);
    assert_eq!(r.cycle(), [(0, 16_000)]);
}

/// Any single wrong bit in the configuration or a threshold read back, or
/// the reading's fault bit alone, is not a reading.
#[test]
fn a_bit_error_is_not_a_reading() {
    let mut r = Rig::new([TWO_50], 8_000);
    r.cycle();
    r.slave(0, |s| s.config_error = 0x10);
    assert_eq!(r.cycle(), []);
    let good = [0x81, 0x3E, 0x80, 0xFF, 0x00, 0x01, 0x00, 0x00];
    assert_eq!(check(TWO_50, THRESHOLDS[0], &good), Check::Good(8_000));
    for byte in [0, 3, 4, 5, 6] {
        for bit in 0..8 {
            let mut b = good;
            b[byte] ^= 1 << bit;
            assert_eq!(
                check(TWO_50, THRESHOLDS[0], &b),
                Check::Lost,
                "byte {byte} bit {bit}"
            );
        }
    }
    let mut b = good;
    b[2] |= 1;
    assert_eq!(check(TWO_50, THRESHOLDS[0], &b), Check::Lost);
    for bit in 0..8 {
        let mut b = good;
        b[7] = 1 << bit;
        assert_eq!(check(TWO_50, THRESHOLDS[0], &b), Check::Fault(1 << bit));
    }
    for all in [0x00, 0xFF] {
        assert_eq!(check(TWO_50, THRESHOLDS[0], &[all; 8]), Check::Lost);
        assert_eq!(check(THREE_60, THRESHOLDS[0], &[all; 8]), Check::Lost);
    }
}

#[test]
fn raw_values_stay_on_the_report_scale() {
    assert_eq!(raw(0), 0);
    assert_eq!(raw(10_000), 20_000);
    assert_eq!(raw(0x7FFF), RAW_FULL);
}
