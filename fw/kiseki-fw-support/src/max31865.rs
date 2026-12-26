// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! MAX31865 RTD converters on one bit-banged SPI bus: the measuring cycle
//! ([`Chip`], pure) and the task that runs it for every chip of the bus
//! ([`cycle`]).
//!
//! Sources: the Maxim data sheet 19-6478 Rev 3 (Chinese edition) and the
//! English one of the second-source part (LCSC C54823944), "Detailed
//! Description", "Register Map" and Tables 2 and 3.
//!
//! One cycle, every wait shared by all chips of the bus:
//!
//! A chip not yet set up (at start, or after it did not answer as
//! configured) gets its configuration and thresholds and sits that cycle
//! out: the bias needs up to 10.5 ms to settle (electrical characteristics,
//! note 1), and a reading before that would be wrong.
//!
//! 1. the configuration (bias on, wires, filter) with the fault bits
//!    cleared, then the first half of the manual fault detection (D3:2 =
//!    10) and the configuration read back with those bits set, which shows
//!    that writes reach the chip and the detection began; [`SETTLE_US`];
//!    the second half (11); [`SETTLE_US`]. The
//!    automatic detection leaves the sensor's RC 100 µs, too little for a
//!    PT1000 with 100 nF across it;
//! 2. every register read back: the configuration as written (its
//!    self-clearing bits 0: the detection has ended), the thresholds as
//!    written, no fault;
//! 3. one conversion ([`ChipConfig::conversion_us`]), then the thresholds
//!    written with the other of their two patterns and every register read
//!    back again, in the one burst that also carries the reading. The new
//!    pattern shows that writes still arrive: with MOSI dead since step 1
//!    the conversion never started, and the chip holds an old reading.
//!
//! What a cycle gives is published only when all of that holds. Registers
//! that are not what was written (nothing on the bus, a wire broken, a chip
//! that was reset, a conversion that never ended) give nothing, and the
//! next cycle writes the thresholds again: the channel goes stale. Fault
//! bits give nothing once, and from the second cycle in a row the end of
//! the scale ([`RAW_FULL`], or 0 for a sensor that reads shorted), which is
//! outside every heater's range. A failure that lasts never becomes a
//! plausible value. What is left: if only the write that starts a
//! conversion is lost, that cycle publishes the chip's last reading again,
//! and so does every later cycle that loses it. The 1-shot bit is not read
//! back while it converts, because the data sheets do not agree on when it
//! clears. Nor are two chips told apart whose chip selects are shorted
//! together (docs/thermal.md "RTD converters").

use crate::accel_task::TaskTime;
use crate::soft_spi::{DelayNs, ErrorKind, InputPin, OutputPin, SoftSpi, SpiBus, yield_once};

/// Wait after each half of the fault detection, µs: 5 time constants of a
/// 4.3 kΩ reference with 0.1 µF across the sensor (2.15 ms) and some.
pub const SETTLE_US: u64 = 2_200;

/// Largest value published (16 x 4095: an ADC channel's full scale).
pub const RAW_FULL: u16 = 65_520;

/// Faulted cycles in a row from which the end of the scale is published.
pub const FAULT_CYCLES: u8 = 2;

/// High and low fault thresholds as the registers 03h..06h hold them: two
/// patterns, written in turn, so that reading one back shows that the last
/// write arrived. Neither is the reset value (FFFFh, 0000h), so a chip that
/// was reset does not read back right. Both lie outside every reading a
/// config allows (98 % of the reference is FAE1h).
const THRESHOLDS: [[u8; 4]; 2] = [[0xFF, 0x00, 0x01, 0x00], [0xFE, 0x00, 0x02, 0x00]];

/// Register address bit of a write.
const WRITE: u8 = 0x80;
/// Configuration: bias on.
const VBIAS: u8 = 0x80;
/// Configuration: start one conversion.
const ONE_SHOT: u8 = 0x20;
/// Configuration: 3-wire sensor.
const THREE_WIRE: u8 = 0x10;
/// Configuration: fault detection with manual delay, first half.
const DETECT_1: u8 = 0x08;
/// Its second half.
const DETECT_2: u8 = 0x0C;
/// Configuration: clear the fault bits.
const FAULT_CLEAR: u8 = 0x02;
/// Configuration: 50 Hz filter.
const HZ_50: u8 = 0x01;
/// Fault status: reading below the low threshold, alone a shorted sensor.
const RTD_LOW: u8 = 0x40;

/// Bytes of the burst read: the address and registers 00h..07h.
pub const BURST: usize = 9;

/// How a chip's sensor is wired and filtered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipConfig {
    /// 3 wires (2 and 4 are measured alike).
    pub three_wire: bool,
    /// Mains filter at 50 Hz, else 60 Hz.
    pub hz_50: bool,
}

impl ChipConfig {
    /// The configuration register between commands.
    const fn base(self) -> u8 {
        let mut b = VBIAS;
        if self.three_wire {
            b |= THREE_WIRE;
        }
        if self.hz_50 {
            b |= HZ_50;
        }
        b
    }

    /// Wait for one conversion, µs: the data sheet's longest (67.5 ms at
    /// 50 Hz, 56 ms at 60 Hz) and some.
    pub const fn conversion_us(self) -> u64 {
        if self.hz_50 { 72_000 } else { 60_000 }
    }
}

/// What a read-back shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Check {
    /// Everything as written, no fault; the 15-bit code.
    Good(u16),
    /// The chip answers and reports these fault bits.
    Fault(u8),
    /// The registers are not what was written.
    Lost,
}

/// Judge the registers 00h..07h read from a chip configured as `cfg` whose
/// thresholds are `thresholds`.
pub fn check(cfg: ChipConfig, thresholds: [u8; 4], regs: &[u8; 8]) -> Check {
    let [config, msb, lsb, th0, th1, th2, th3, status] = *regs;
    if config != cfg.base() || [th0, th1, th2, th3] != thresholds {
        return Check::Lost;
    }
    if status != 0 {
        return Check::Fault(status);
    }
    // The reading's own fault bit without a fault: one of the two is wrong.
    if lsb & 1 != 0 {
        return Check::Lost;
    }
    Check::Good(u16::from_be_bytes([msb, lsb]) >> 1)
}

/// The published value of a 15-bit code.
pub fn raw(code: u16) -> u16 {
    code.saturating_mul(2).min(RAW_FULL)
}

/// The state of one chip across cycles.
#[derive(Debug, Clone, Copy)]
pub struct Chip {
    cfg: ChipConfig,
    /// Bias and thresholds were written and not found wrong since.
    set_up: bool,
    /// The thresholds last written are the second pattern.
    second: bool,
    /// Faulted cycles since the last good one.
    faults: u8,
    /// This cycle still runs (no failure so far).
    running: bool,
    /// Last state told to the log.
    told: Option<State>,
}

/// A chip's state for the log.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Reading.
    Good,
    /// Fault status bits.
    Fault(u8),
    /// No chip that answers as configured.
    Lost,
}

impl Chip {
    /// A chip not talked to yet.
    pub const fn new(cfg: ChipConfig) -> Self {
        Self {
            cfg,
            set_up: false,
            second: false,
            faults: 0,
            running: false,
            told: None,
        }
    }

    /// The thresholds last written.
    fn thresholds(&self) -> [u8; 4] {
        let [first, second] = THRESHOLDS;
        if self.second { second } else { first }
    }

    /// The write of the thresholds, registers 03h..06h.
    fn thresholds_write(&self) -> [u8; 5] {
        let [a, b, c, d] = self.thresholds();
        [WRITE | 3, a, b, c, d]
    }

    /// Take a failed read-back: ends this cycle; the value to publish.
    fn fail(&mut self, c: Check) -> Option<u16> {
        self.running = false;
        match c {
            Check::Good(_) => None,
            Check::Lost => {
                self.set_up = false;
                None
            }
            Check::Fault(status) => {
                self.faults = self.faults.saturating_add(1);
                (self.faults >= FAULT_CYCLES).then_some(if status == RTD_LOW {
                    0
                } else {
                    RAW_FULL
                })
            }
        }
    }

    /// Take the read-back after the conversion; the value to publish.
    fn finish(&mut self, c: Check) -> Option<u16> {
        match c {
            Check::Good(code) => {
                self.running = false;
                self.faults = 0;
                Some(raw(code))
            }
            c => self.fail(c),
        }
    }

    /// `c` as a state, if it is not the last one told.
    fn news(&mut self, c: Check) -> Option<State> {
        let s = match c {
            Check::Good(_) => State::Good,
            Check::Fault(b) => State::Fault(b),
            Check::Lost => State::Lost,
        };
        (self.told.replace(s) != Some(s)).then_some(s)
    }
}

/// The chips' bus: one transaction with the chip select of `chip` low.
pub trait ChipBus {
    /// Shift `buf` out and what the chip answers in. Other tasks run
    /// between two transactions.
    fn transfer(
        &mut self,
        chip: usize,
        buf: &mut [u8],
    ) -> impl Future<Output = Result<(), ErrorKind>>;
}

/// Where the task's results go.
pub trait Sink {
    /// A new value of `chip`.
    fn publish(&mut self, chip: usize, raw: u16);
    /// `chip` changed state.
    fn note(&mut self, chip: usize, state: State);
}

/// A [`SoftSpi`] with one chip select per chip.
pub struct SoftBus<Sck, Mosi, Miso, Cs, D, const N: usize> {
    spi: SoftSpi<Sck, Mosi, Miso, D>,
    cs: [Cs; N],
    delay: D,
}

impl<Sck, Mosi, Miso, Cs, D, const N: usize> SoftBus<Sck, Mosi, Miso, Cs, D, N>
where
    Sck: OutputPin,
    Mosi: OutputPin,
    Miso: InputPin,
    Cs: OutputPin,
    D: DelayNs,
{
    /// The bus; every chip select is driven high at once.
    pub fn new(spi: SoftSpi<Sck, Mosi, Miso, D>, mut cs: [Cs; N], delay: D) -> Self {
        for c in cs.iter_mut() {
            let _ = c.set_high();
        }
        Self { spi, cs, delay }
    }
}

impl<Sck, Mosi, Miso, Cs, D, const N: usize> ChipBus for SoftBus<Sck, Mosi, Miso, Cs, D, N>
where
    Sck: OutputPin,
    Mosi: OutputPin,
    Miso: InputPin,
    Cs: OutputPin,
    D: DelayNs,
{
    async fn transfer(&mut self, chip: usize, buf: &mut [u8]) -> Result<(), ErrorKind> {
        let cs = self.cs.get_mut(chip).ok_or(ErrorKind::Other)?;
        // Chip select to clock and the time between transactions: 400 ns at
        // least each (SPI timing table), here a whole microsecond.
        let r = match cs.set_low() {
            Ok(()) => {
                self.delay.delay_ns(crate::soft_spi::CS_HIGH_NS);
                self.spi.transfer_in_place(buf)
            }
            Err(_) => Err(ErrorKind::ChipSelectFault),
        };
        let up = cs.set_high();
        self.delay.delay_ns(crate::soft_spi::CS_HIGH_NS);
        yield_once().await;
        r.and(up.map_err(|_| ErrorKind::ChipSelectFault))
    }
}

/// Write the configuration register of every chip still in this cycle.
async fn command<B: ChipBus>(bus: &mut B, chips: &mut [Chip], bits: u8) {
    for (i, c) in chips.iter_mut().enumerate().filter(|(_, c)| c.running) {
        if bus
            .transfer(i, &mut [WRITE, c.cfg.base() | bits])
            .await
            .is_err()
        {
            c.fail(Check::Lost);
        }
    }
}

/// Read the configuration back after the first half of the fault detection:
/// its bits stay set until the second half is written (LCSC data sheet,
/// Table 2; Maxim 19-6478 Rev 3, p. 14), so a chip that shows anything else
/// did not get the write.
async fn detection_began<B: ChipBus, S: Sink>(bus: &mut B, chips: &mut [Chip], sink: &mut S) {
    for (i, c) in chips.iter_mut().enumerate().filter(|(_, c)| c.running) {
        let mut buf = [0u8; 2];
        let r = bus.transfer(i, &mut buf).await;
        let [_, config] = buf;
        if r.is_err() || config != c.cfg.base() | DETECT_1 {
            c.fail(Check::Lost);
            if let Some(s) = c.news(Check::Lost) {
                sink.note(i, s);
            }
        }
    }
}

/// Read registers 00h..07h of `chip`, the bus's `i`, and judge them.
async fn read_back<B: ChipBus>(bus: &mut B, i: usize, chip: &Chip) -> Check {
    let mut buf = [0u8; BURST];
    let r = bus.transfer(i, &mut buf).await;
    match (r, buf) {
        (Ok(()), [_, regs @ ..]) => check(chip.cfg, chip.thresholds(), &regs),
        _ => Check::Lost,
    }
}

/// One cycle of every chip. Under 83 ms ([`SETTLE_US`] twice, the longest
/// conversion wait and a few transactions), so a 250 ms report always has
/// at least three readings.
pub async fn cycle<B: ChipBus, T: TaskTime, S: Sink>(
    bus: &mut B,
    time: T,
    chips: &mut [Chip],
    sink: &mut S,
) {
    for (i, c) in chips.iter_mut().enumerate() {
        c.running = c.set_up;
        if !c.set_up {
            let ok = bus.transfer(i, &mut [WRITE, c.cfg.base()]).await.is_ok()
                && bus.transfer(i, &mut c.thresholds_write()).await.is_ok();
            c.set_up = ok;
        }
    }
    command(bus, chips, FAULT_CLEAR).await;
    command(bus, chips, DETECT_1).await;
    detection_began(bus, chips, sink).await;
    time.until(T::after(time.now(), SETTLE_US)).await;
    command(bus, chips, DETECT_2).await;
    time.until(T::after(time.now(), SETTLE_US)).await;
    for (i, c) in chips.iter_mut().enumerate().filter(|(_, c)| c.running) {
        let r = read_back(bus, i, c).await;
        if !matches!(r, Check::Good(_)) {
            if let Some(v) = c.fail(r) {
                sink.publish(i, v);
            }
            if let Some(s) = c.news(r) {
                sink.note(i, s);
            }
        }
    }
    command(bus, chips, ONE_SHOT).await;
    let wait = chips
        .iter()
        .map(|c| c.cfg.conversion_us())
        .max()
        .unwrap_or(SETTLE_US);
    time.until(T::after(time.now(), wait)).await;
    for (i, c) in chips.iter_mut().enumerate().filter(|(_, c)| c.running) {
        c.second = !c.second;
        let r = match bus.transfer(i, &mut c.thresholds_write()).await {
            Ok(()) => read_back(bus, i, c).await,
            Err(_) => Check::Lost,
        };
        if let Some(v) = c.finish(r) {
            sink.publish(i, v);
        }
        if let Some(s) = c.news(r) {
            sink.note(i, s);
        }
    }
}

#[cfg(test)]
#[path = "max31865_tests.rs"]
mod tests;
