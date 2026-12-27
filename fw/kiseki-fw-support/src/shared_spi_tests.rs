// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! A MAX31865 and a LIS2DW12 on the same three wires, both at pin level:
//! the converters' cycle and the accelerometer's sampling task, as the
//! firmware runs them, joined on one executor over one shared master. The
//! pins assert on every edge that at most one chip select is low.

use super::*;
use crate::accel_task::{AccelLink, Own, Run, run_timed};
use crate::lis2dw12::{self as chip, Lis2dw12};
use crate::soft_spi::{SoftSpiDevice, half_period_ns};
use core::future::poll_fn;
use kiseki_proto::{AccelConfig, AccelConfigResult, AccelKind, AccelRange, AccelRate, AccelStatus};
use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::task::Wake;

/// What is wrong with the accelerometer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum AccelIll {
    Fine,
    /// While selected MISO stays at this level (no chip: high, the pull-up).
    Level(bool),
    /// Every byte read is noise.
    Garbage,
    /// It answers, and never has a sample.
    Silent,
    /// It drives MISO at this level, selected or not.
    Jams(bool),
}

/// The LIS2DW12: registers, FIFO and shift state.
pub(super) struct Accel {
    regs: [u8; 0x40],
    ill: AccelIll,
    pub(super) cs: bool,
    bits: u32,
    shift: u8,
    cmd: u8,
    addr: u8,
    out: u8,
    line: bool,
    noise: u32,
    fifo: VecDeque<u16>,
    next: Option<u64>,
    made: u16,
    transactions: u32,
}

impl Accel {
    fn new(ill: AccelIll) -> Self {
        let mut regs = [0; 0x40];
        regs[0x0F] = kiseki_proto::lis2dw12::WHO_AM_I;
        regs[usize::from(chip::REG_CTRL2)] = 0x04;
        Accel {
            regs,
            ill,
            cs: true,
            bits: 0,
            shift: 0,
            cmd: 0,
            addr: 0,
            out: 0,
            line: true,
            noise: 0x1234_5678,
            fifo: VecDeque::new(),
            next: None,
            made: 0,
            transactions: 0,
        }
    }

    /// The level it drives MISO to, if it does.
    pub(super) fn miso(&self) -> Option<bool> {
        match self.ill {
            AccelIll::Jams(level) => Some(level),
            _ if self.cs => None,
            AccelIll::Level(level) => Some(level),
            _ => Some(self.line),
        }
    }

    fn period(&self) -> Option<u64> {
        match self.regs[usize::from(chip::REG_CTRL1)] >> 4 {
            0b1000 => Some(1_250_000),
            0b1001 => Some(625_000),
            _ => None,
        }
    }

    pub(super) fn time(&mut self, now: u64) {
        while let (Some(t), Some(p)) = (self.next.filter(|t| *t <= now), self.period()) {
            if self.ill != AccelIll::Silent {
                self.fifo.push_back(self.made);
                if self.fifo.len() > 32 {
                    self.fifo.pop_front();
                }
            }
            self.made = self.made.wrapping_add(1);
            self.next = Some(t + p);
        }
    }

    pub(super) fn select(&mut self, high: bool) {
        if self.cs && !high {
            self.bits = 0;
            self.transactions += 1;
        }
        self.cs = high;
    }

    fn read(&mut self, a: u8) -> u8 {
        if self.ill == AccelIll::Garbage {
            self.noise ^= self.noise << 13;
            self.noise ^= self.noise >> 17;
            self.noise ^= self.noise << 5;
            return self.noise as u8;
        }
        let k = self.fifo.front().copied().unwrap_or(0x3FFF) << 2;
        match a {
            0x28 => k as u8,
            0x29 => (k >> 8) as u8,
            0x2A..=0x2D => 0,
            chip::REG_FIFO_SAMPLES => self.fifo.len() as u8,
            a => self.regs[usize::from(a & 0x3F)],
        }
    }

    pub(super) fn clock(&mut self, high: bool, mosi: bool, now: u64) {
        if !high {
            self.line = self.out & 0x80 != 0;
            self.out <<= 1;
            return;
        }
        self.shift = self.shift << 1 | u8::from(mosi);
        self.bits += 1;
        if self.bits % 8 != 0 {
            return;
        }
        let reading = self.cmd & 0x80 != 0;
        if self.bits == 8 {
            self.cmd = self.shift;
            self.addr = self.cmd & 0x7F;
        } else {
            if !reading {
                let was = self.period();
                self.regs[usize::from(self.addr & 0x3F)] = self.shift;
                if self.addr == chip::REG_FIFO_CTRL && self.shift >> 5 == 0 {
                    self.fifo.clear();
                }
                if was != self.period() {
                    self.next = self.period().map(|p| now + p);
                }
            } else if self.addr == 0x2D {
                self.fifo.pop_front();
            }
            self.addr += 1;
        }
        if self.cmd & 0x80 != 0 {
            self.out = self.read(self.addr);
        }
    }
}

/// The world's clock for joined tasks: a wait is pending, and the executor
/// moves time to the nearest one when no task can run.
#[derive(Clone, Copy)]
struct Joined<'a> {
    w: &'a RefCell<World>,
    next: &'a RefCell<Option<u64>>,
}

impl TaskTime for Joined<'_> {
    type Late = ();
    type Instant = u64;
    fn now(self) -> u64 {
        self.w.borrow().ns
    }
    fn after(t: u64, us: u64) -> u64 {
        t + us * 1000
    }
    async fn until(self, t: u64) {
        poll_fn(|_| {
            if self.now() >= t {
                return Poll::Ready(());
            }
            let mut n = self.next.borrow_mut();
            *n = Some(n.map_or(t, |n| n.min(t)));
            Poll::Pending
        })
        .await;
    }
    /// As embassy-time's `with_timeout`: the future first, then the timer.
    async fn bounded<F: Future>(self, us: u64, f: F) -> Result<F::Output, ()> {
        let end = Self::after(self.now(), us);
        let mut f = core::pin::pin!(f);
        poll_fn(|cx| match f.as_mut().poll(cx) {
            Poll::Ready(v) => Poll::Ready(Ok(v)),
            Poll::Pending if self.now() >= end => Poll::Ready(Err(())),
            Poll::Pending => Poll::Pending,
        })
        .await
    }
}

/// fw-core and a host that never gives up: whatever ended the stream, it is
/// configured and started again at once.
struct Restless {
    rate: AccelRate,
    configure: bool,
    run: u32,
    runs: bool,
    pushed: Vec<u16>,
    events: Vec<AccelStatus>,
    results: Vec<AccelConfigResult>,
}

impl Restless {
    fn cfg(&self) -> AccelConfig {
        AccelConfig {
            accel: 0,
            kind: AccelKind::Lis2dw12,
            rate: self.rate,
            range: AccelRange::G16,
        }
    }
}

struct Core(Rc<RefCell<Restless>>);

impl AccelLink for Core {
    fn take_job(&mut self) -> Option<AccelConfig> {
        let mut c = self.0.borrow_mut();
        core::mem::take(&mut c.configure).then(|| c.cfg())
    }
    fn run(&mut self) -> Option<Run> {
        let c = self.0.borrow();
        c.runs.then(|| Run {
            cfg: c.cfg(),
            run: c.run,
        })
    }
    fn tick(&mut self) -> u32 {
        0
    }
    fn push(&mut self, _tick: u32, _left: u8, raw: [u8; 6]) {
        let k = u16::from_le_bytes([raw[0], raw[1]]) >> 2;
        self.0.borrow_mut().pushed.push(k);
    }
    fn event(&mut self, status: AccelStatus) {
        let mut c = self.0.borrow_mut();
        c.events.push(status);
        if status != AccelStatus::Overflow {
            (c.runs, c.configure) = (false, true);
        }
    }
    async fn finish(&mut self, r: AccelConfigResult) {
        let mut c = self.0.borrow_mut();
        c.results.push(r);
        // A failed configuration is tried again without a pause, and a
        // stream is started all the same.
        c.configure = r.is_err() && c.results.len() % 2 == 0;
        c.runs = !c.configure;
        c.run += 1;
    }
}

struct Woken(AtomicBool);
impl Wake for Woken {
    fn wake(self: Arc<Self>) {
        self.0.store(true, Ordering::Relaxed);
    }
}

/// What the converters' side gave: each value with its time, ns.
struct Values {
    w: Shared,
    raw: Vec<(u64, u16)>,
    notes: Vec<State>,
    last: usize,
}

impl Sink for &RefCell<Values> {
    fn publish(&mut self, chip: usize, raw: u16) {
        let mut v = self.borrow_mut();
        let now = v.w.borrow().ns;
        if chip == v.last {
            v.raw.push((now, raw));
        }
    }
    fn note(&mut self, chip: usize, state: State) {
        let mut v = self.borrow_mut();
        if chip == v.last {
            v.notes.push(state);
        }
    }
}

struct Outcome {
    raw: Vec<(u64, u16)>,
    notes: Vec<State>,
    accel: Restless,
    transactions: u32,
    /// Shortest SCK half period asked for, ns: converters, accelerometer.
    half_ns: [u64; 2],
}

impl Outcome {
    /// Longest time without a new value, from the first to the end, ms.
    fn longest_gap(&self, end_ms: u64) -> f64 {
        let end = core::iter::once(end_ms * 1_000_000);
        let times: Vec<u64> = self.raw.iter().map(|r| r.0).chain(end).collect();
        let gaps = times.windows(2).map(|w| w[1].saturating_sub(w[0]));
        gaps.max().unwrap_or(u64::MAX) as f64 / 1e6
    }
}

const CODE: u16 = 8_000;
/// Busy waits take this many times what is asked. With it a bit takes 1.5 µs
/// for the accelerometer and 6 µs for the converter; from the disassembly it
/// is about 1.6 and 3.8 µs on the RP2040 at 125 MHz.
const SLOW: u64 = 6;

/// Run both for `ms`; `others` ns pass at every executor round (the other
/// tasks), `at` changes the world once at its time (ms).
fn run_both(
    ill: AccelIll,
    rtd: Ill,
    rate: AccelRate,
    ms: u64,
    others: u64,
    at: Option<(u64, fn(&mut World))>,
) -> Outcome {
    run_with::<1>(ill, rtd, rate, ms, others, at)
}

/// [`run_both`] with `N` converters; what is kept is the last one's.
fn run_with<const N: usize>(
    ill: AccelIll,
    rtd: Ill,
    rate: AccelRate,
    ms: u64,
    others: u64,
    mut at: Option<(u64, fn(&mut World))>,
) -> Outcome {
    let slave = || {
        let mut s = Slave::new(CODE);
        s.ill = rtd;
        s
    };
    let w: Shared = Rc::new(RefCell::new(World {
        ns: 0,
        event: None,
        sck: true,
        mosi: false,
        slaves: (0..N).map(|_| slave()).collect(),
        accel: Some(Accel::new(ill)),
        edge: None,
        half_ns: [u64::MAX; 2],
    }));
    let pin = |l| Pin(w.clone(), l);
    let wires = RefCell::new(SoftSpi::new(
        pin(Line::Sck),
        pin(Line::Mosi),
        pin(Line::Miso),
        Delay(w.clone(), SLOW),
        HALF_PERIOD_NS,
    ));
    let next = RefCell::new(None);
    let time = Joined { w: &w, next: &next };
    let seen = RefCell::new(Values {
        w: w.clone(),
        raw: Vec::new(),
        notes: Vec::new(),
        last: N - 1,
    });
    let core = Rc::new(RefCell::new(Restless {
        rate,
        configure: true,
        run: 0,
        runs: false,
        pushed: Vec::new(),
        events: Vec::new(),
        results: Vec::new(),
    }));
    {
        let mut bus = SoftBus::new(
            &wires,
            core::array::from_fn::<_, N, _>(|i| pin(Line::Cs(i))),
        );
        let mut chips = [Chip::new(TWO_50); N];
        let mut sink = &seen;
        let converters = async {
            loop {
                cycle(&mut bus, time, &mut chips, &mut sink).await;
            }
        };
        let half = half_period_ns(4_000_000);
        let mut port = Own(SoftSpiDevice::new(&wires, pin(Line::AccelCs), half));
        let mut link = Core(core.clone());
        let sampling = run_timed::<Lis2dw12, _, _, _>(&mut port, &mut link, time);
        let mut converters = core::pin::pin!(converters);
        let mut sampling = core::pin::pin!(sampling);
        let woken = Arc::new(Woken(AtomicBool::new(false)));
        let waker = Waker::from(woken.clone());
        let mut cx = Context::from_waker(&waker);
        // Every round moves time, by a transaction or to the next wait.
        for _ in 0..4_000_000u32 {
            if let Some((_, f)) = at.take_if(|(t, _)| w.borrow().ns >= *t * 1_000_000) {
                f(&mut w.borrow_mut());
            }
            if w.borrow().ns >= ms * 1_000_000 {
                break;
            }
            next.borrow_mut().take();
            woken.0.store(false, Ordering::Relaxed);
            let _: Poll<()> = converters.as_mut().poll(&mut cx);
            let _ = sampling.as_mut().poll(&mut cx).is_ready();
            w.borrow_mut().pass(others);
            if !woken.0.load(Ordering::Relaxed) {
                let t = next.borrow().expect("a task waits for nothing");
                let d = t.saturating_sub(w.borrow().ns);
                w.borrow_mut().pass(d);
            }
        }
        assert!(w.borrow().ns >= ms * 1_000_000, "time stands still");
    }
    let transactions = w.borrow().accel.as_ref().unwrap().transactions;
    let half_ns = w.borrow().half_ns.map(|ns| ns / SLOW);
    let Values { raw, notes, .. } = seen.into_inner();
    Outcome {
        raw,
        notes,
        accel: Rc::into_inner(core).unwrap().into_inner(),
        transactions,
        half_ns,
    }
}

/// Both read at once, the accelerometer at its highest rate: every reading
/// right, no sample lost or changed, the converter's period still under its
/// 83 ms.
#[test]
fn both_are_read_at_1600_hz() {
    let o = run_both(AccelIll::Fine, Ill::Fine, AccelRate::Hz1600, 3_000, 0, None);
    assert!(o.raw.iter().all(|r| r.1 == raw(CODE)), "{:?}", o.raw);
    assert_eq!(o.notes, [State::Good]);
    let gap = o.longest_gap(3_000);
    assert!(gap < 83.0, "{gap} ms");
    assert_eq!(o.accel.events, []);
    assert!(o.accel.pushed.len() > 4_700, "{}", o.accel.pushed.len());
    assert!(o.accel.pushed.windows(2).all(|w| w[1] == w[0] + 1));
}

/// Each user of the wires clocks at its own rate: 1 MHz for the converter,
/// 4 MHz for the accelerometer.
#[test]
fn each_chip_is_clocked_at_its_own_rate() {
    let o = run_both(AccelIll::Fine, Ill::Fine, AccelRate::Hz1600, 500, 0, None);
    let [converter, accel] = o.half_ns;
    assert!(converter >= 500, "{converter} ns");
    assert_eq!(accel, 125);
}

/// The most converters a report has room for: their cycle grows by less than
/// 10 ms, far under the 250 ms of a report, and no sample is lost.
#[test]
fn four_converters_and_the_accelerometer() {
    for ill in [AccelIll::Fine, AccelIll::Garbage] {
        let o = run_with::<4>(ill, Ill::Fine, AccelRate::Hz1600, 3_000, 0, None);
        assert!(o.raw.iter().all(|r| r.1 == raw(CODE)), "{ill:?}");
        assert_eq!(o.notes, [State::Good], "{ill:?}");
        let gap = o.longest_gap(3_000);
        assert!(gap < 93.0, "{ill:?}: {gap} ms");
        if ill == AccelIll::Fine {
            assert_eq!(o.accel.events, []);
            assert!(o.accel.pushed.windows(2).all(|w| w[1] == w[0] + 1));
        }
    }
}

/// Whatever is wrong with the accelerometer, and however often it is
/// configured and started again, the converter's readings stay right and
/// on time and it never reports a fault.
#[test]
fn a_faulty_accelerometer_does_not_touch_the_readings() {
    for ill in [
        AccelIll::Level(true),
        AccelIll::Level(false),
        AccelIll::Garbage,
        AccelIll::Silent,
    ] {
        let o = run_both(ill, Ill::Fine, AccelRate::Hz1600, 2_000, 0, None);
        assert!(o.raw.iter().all(|r| r.1 == raw(CODE)), "{ill:?}");
        assert_eq!(o.notes, [State::Good], "{ill:?}");
        let gap = o.longest_gap(2_000);
        assert!(gap < 83.0, "{ill:?}: {gap} ms");
        assert!(o.transactions > 1_000, "{ill:?}: {}", o.transactions);
        let failed = o.accel.results.iter().any(Result::is_err);
        assert!(failed || !o.accel.events.is_empty(), "{ill:?}: unnoticed");
    }
}

/// The accelerometer breaks and jams MISO, its chip select high or not: the
/// converter gives nothing (its channel goes stale) and says so, no wrong
/// value; when the wire is free it reads again.
#[test]
fn a_jammed_wire_is_a_converter_fault_and_no_value() {
    for level in [false, true] {
        let jam: fn(&mut World) = if level {
            |w| w.accel.as_mut().unwrap().ill = AccelIll::Jams(true)
        } else {
            |w| w.accel.as_mut().unwrap().ill = AccelIll::Jams(false)
        };
        let o = run_both(
            AccelIll::Fine,
            Ill::Fine,
            AccelRate::Hz1600,
            2_000,
            0,
            Some((1_000, jam)),
        );
        assert!(o.raw.iter().all(|r| r.1 == raw(CODE)), "{level}");
        assert!(o.raw.last().unwrap().0 <= 1_000_000_000, "{level}");
        assert_eq!(o.notes, [State::Good, State::Lost], "{level}");
        let free: fn(&mut World) = |w| w.accel.as_mut().unwrap().ill = AccelIll::Fine;
        let o = run_both(
            AccelIll::Jams(level),
            Ill::Fine,
            AccelRate::Hz1600,
            2_000,
            0,
            Some((1_000, free)),
        );
        assert!(o.raw[0].0 > 1_000_000_000, "{level}");
        assert!(o.raw.iter().all(|r| r.1 == raw(CODE)), "{level}");
        assert_eq!(o.notes, [State::Lost, State::Good], "{level}");
    }
}

/// A converter that does not answer costs the accelerometer nothing.
#[test]
fn a_faulty_converter_does_not_touch_the_samples() {
    for ill in [Ill::Absent(true), Ill::Absent(false), Ill::Dead, Ill::Open] {
        let o = run_both(AccelIll::Fine, ill, AccelRate::Hz1600, 1_000, 0, None);
        assert_eq!(o.accel.events, [], "{ill:?}");
        assert!(o.accel.pushed.len() > 1_500, "{ill:?}");
        assert!(o.accel.pushed.windows(2).all(|w| w[1] == w[0] + 1));
        assert!(o.raw.iter().all(|r| r.1 == RAW_FULL), "{ill:?}");
    }
}

/// Other tasks that hold the executor for twice the accelerometer's
/// transfer timeout between any two transactions: samples may be lost, but
/// no wait for the bus counts as a failed transfer, and the readings stay
/// far under the 750 ms after which a channel is stale.
#[test]
fn waiting_for_the_executor_is_no_bus_error() {
    let others = 2_000_000;
    let o = run_both(
        AccelIll::Fine,
        Ill::Fine,
        AccelRate::Hz800,
        3_000,
        others,
        None,
    );
    assert!(o.accel.events.iter().all(|e| *e == AccelStatus::Overflow));
    assert!(o.accel.results.iter().all(Result::is_ok));
    assert!(o.raw.iter().all(|r| r.1 == raw(CODE)));
    let gap = o.longest_gap(3_000);
    assert!(gap < 150.0, "{gap} ms");
}
