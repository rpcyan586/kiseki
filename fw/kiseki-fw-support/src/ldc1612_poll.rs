// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The LDC1612 session for a firmware that is one loop, without an
//! executor (`docs/eddy-probe.md` "Sensor-only devices").
//!
//! [`EddyPoll::step`] does what the task of [`crate::ldc1612_task`] does
//! between two of its waits, with the same rules and the same parts
//! ([`crate::ldc1612`], [`crate::i2c`]): bus check before any traffic, mode
//! switch without a pause, chip ids and reset before the registers, one poll
//! per period with an idle gap after it, a `Bus` reading and a pause of
//! [`bus::RETRY_US`] after a failed transfer, then a cleared bus, a new
//! driver and the configuration written again before the next reading.
//!
//! Transfers block the loop, each for at most
//! [`bus::transaction_timeout_us`]; the caller receives its link in an
//! interrupt or in hardware meanwhile.
//!
//! Times are device ticks (`u32`, wrapping); no wait here comes near half
//! their range.

use crate::i2c::{self as bus, BuiltBus};
use crate::ldc1612::{self as ldc, StatusAction, StatusLatch};
use kiseki_proto::{
    EddyProbeBusMode, EddyProbeChipId, EddyProbeConfig, EddyProbeConfigResult, EddyProbeError,
    EddyProbeReading, tick_diff,
};

/// A failed transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Failed {
    /// The address or a byte was not acknowledged (anything else, a
    /// timeout included, is not).
    pub nack: bool,
}

/// The chip's bus and the clock.
pub trait PollBus {
    /// Device ticks per microsecond.
    const TICKS_PER_US: u32;
    /// The device tick.
    fn now(&mut self) -> u32;
    /// `ticks` in microseconds, for the poll statistics.
    fn micros(ticks: u32) -> u32 {
        ticks.checked_div(Self::TICKS_PER_US).unwrap_or(0)
    }
    /// No driver: the pins as released open-drain GPIOs, with the internal
    /// pull-ups as asked.
    fn release(&mut self, internal_pull_ups: bool);
    /// Clear the bus ([`bus::recover`]) and start a peripheral that keeps
    /// nothing of an earlier transfer, at `mode`.
    fn open(&mut self, mode: EddyProbeBusMode);
    /// Write `w`, then read `r` after a repeated START (no read when `r` is
    /// empty); given up after `timeout_us`.
    fn transfer(&mut self, addr: u8, w: &[u8], r: &mut [u8], timeout_us: u32)
    -> Result<(), Failed>;
}

/// The device logic's side.
pub trait PollLink {
    /// A configuration job, if one waits and its reply has room.
    fn take_job(&mut self) -> Option<EddyProbeConfig>;
    /// The configuration in force (`None`: do not sample).
    fn config(&self) -> Option<EddyProbeConfig>;
    /// A reading, stamped with the tick read now; `poll` = the poll's
    /// duration and the longest interval between poll starts, µs, when it
    /// read DATA.
    fn push(&mut self, reading: EddyProbeReading, poll: Option<(u32, u32)>);
    /// The taken job's result.
    fn finish(&mut self, r: EddyProbeConfigResult);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// No driver: open one at `next`.
    Closed,
    Open,
}

/// The session's state.
#[derive(Debug)]
pub struct EddyPoll {
    state: State,
    mode: EddyProbeBusMode,
    /// The bus failed since the chip was last written: write the
    /// configuration again before a reading counts.
    restore: bool,
    latch: StatusLatch,
    /// Scheduled start of the next poll (or of the next attempt).
    next: u32,
    last_start: Option<u32>,
    interval_max: u32,
}

fn wait_us<B: PollBus>(b: &mut B, us: u32) {
    let t = b.now();
    let ticks = us.saturating_mul(B::TICKS_PER_US);
    while b.now().wrapping_sub(t) <= ticks {}
}

/// The bus timing of a mode, µs: poll period, least gap after a poll,
/// longest transfer. A table, as the chip this is for has no divider.
struct Timing {
    poll: u32,
    gap: u32,
    transfer: u32,
}

const fn timing_at(khz: u16) -> Timing {
    Timing {
        poll: ldc::poll_us(khz),
        gap: ldc::poll_gap_us(khz),
        transfer: bus::transaction_timeout_us(khz),
    }
}

/// The two clocks [`EddyProbeBusMode`] has.
const fn timing(m: EddyProbeBusMode) -> &'static Timing {
    if m.khz >= 400 {
        const { &timing_at(400) }
    } else {
        const { &timing_at(100) }
    }
}

/// 16-bit register access at one address.
struct Regs<'a, B> {
    bus: &'a mut B,
    addr: u8,
    timeout_us: u32,
}

impl<B: PollBus> Regs<'_, B> {
    #[inline(never)]
    fn read(&mut self, r: u8) -> Result<u16, Failed> {
        let mut b = [0u8; 2];
        self.bus
            .transfer(self.addr, &[r], &mut b, self.timeout_us)?;
        Ok(bus::read_value(b))
    }

    #[inline(never)]
    fn write(&mut self, r: u8, v: u16) -> Result<(), Failed> {
        let f = bus::write_frame(r, v);
        self.bus.transfer(self.addr, &f, &mut [], self.timeout_us)
    }

    /// Ids, reset, registers (sleep first, wake last).
    #[inline(never)]
    fn configure(&mut self, c: &EddyProbeConfig) -> Result<EddyProbeChipId, EddyProbeError> {
        let e = |f: Failed| bus::config_error(f.nack);
        let m = self.read(ldc::reg::MANUFACTURER_ID).map_err(e)?;
        let d = self.read(ldc::reg::DEVICE_ID).map_err(e)?;
        let id = ldc::check_ids(m, d)?;
        self.write(ldc::reg::RESET_DEV, ldc::RESET_VALUE)
            .map_err(e)?;
        wait_us(self.bus, ldc::RESET_DELAY_US);
        for (r, v) in ldc::init_writes(c) {
            self.write(r, v).map_err(e)?;
        }
        Ok(id)
    }
}

impl EddyPoll {
    /// No driver yet; the first step at or after `now` opens the bus at
    /// the power-on default mode.
    pub fn new(now: u32) -> Self {
        Self {
            state: State::Closed,
            mode: EddyProbeBusMode::DEFAULT,
            restore: false,
            latch: StatusLatch::default(),
            next: now,
            last_start: None,
            interval_max: 0,
        }
    }

    /// One pass of the loop: nothing before the next poll is due.
    #[inline(never)]
    pub fn step<B: PollBus, L: PollLink>(&mut self, b: &mut B, link: &mut L, built: &BuiltBus) {
        if tick_diff(b.now(), self.next) < 0 {
            return;
        }
        if self.state == State::Closed {
            self.open(b);
        }
        if let Some(c) = link.take_job() {
            let r = match bus::check_bus(built, c.bus, c.bus_mode) {
                // No bus traffic, and nothing to recover from.
                Err(e) => Err(e),
                Ok(m) => {
                    if m != self.mode {
                        self.mode = m;
                        self.open(b);
                    }
                    let r = self.regs(b, &c).configure(&c);
                    self.fresh(b);
                    self.restore = matches!(r, Err(EddyProbeError::Bus));
                    if self.restore {
                        self.close(b);
                    }
                    r
                }
            };
            return link.finish(r);
        }
        let Some(c) = link.config() else {
            // Not sampling: look for a job every period.
            self.last_start = None;
            self.interval_max = 0;
            return self.schedule(b, 0);
        };
        if self.restore {
            // A chip that lost power is in its reset state.
            if self.regs(b, &c).configure(&c).is_err() {
                return self.fail(b, link);
            }
            self.restore = false;
        }
        if self.poll(b, link, &c).is_err() {
            return self.fail(b, link);
        }
        self.schedule(b, timing(self.mode).gap);
    }

    fn regs<'a, B: PollBus>(&self, b: &'a mut B, c: &EddyProbeConfig) -> Regs<'a, B> {
        Regs {
            bus: b,
            addr: c.address,
            timeout_us: timing(self.mode).transfer,
        }
    }

    /// Nothing latched, no poll timed, the next poll now.
    fn fresh<B: PollBus>(&mut self, b: &mut B) {
        self.latch = StatusLatch::default();
        self.last_start = None;
        self.interval_max = 0;
        self.next = b.now();
    }

    #[inline(never)]
    fn open<B: PollBus>(&mut self, b: &mut B) {
        b.open(self.mode);
        self.state = State::Open;
        self.fresh(b);
    }

    #[inline(never)]
    fn close<B: PollBus>(&mut self, b: &mut B) {
        b.release(self.mode.internal_pull_ups);
        self.state = State::Closed;
        let pause = bus::RETRY_US.saturating_mul(B::TICKS_PER_US);
        self.next = b.now().wrapping_add(pause);
    }

    fn fail<B: PollBus, L: PollLink>(&mut self, b: &mut B, link: &mut L) {
        link.push(EddyProbeReading::Bus, None);
        self.restore = true;
        self.close(b);
    }

    /// One period after the scheduled start, and at least `gap_us` after
    /// now (a slow poll stretches the period).
    fn schedule<B: PollBus>(&mut self, b: &mut B, gap_us: u32) {
        let ticks = |us: u32| us.saturating_mul(B::TICKS_PER_US);
        let due = self.next.wrapping_add(ticks(timing(self.mode).poll));
        let least = b.now().wrapping_add(ticks(gap_us));
        self.next = if tick_diff(due, least) > 0 {
            due
        } else {
            least
        };
    }

    fn poll<B: PollBus, L: PollLink>(
        &mut self,
        b: &mut B,
        link: &mut L,
        c: &EddyProbeConfig,
    ) -> Result<(), Failed> {
        let start = b.now();
        if let Some(prev) = self.last_start {
            self.interval_max = self.interval_max.max(start.wrapping_sub(prev));
        }
        self.last_start = Some(start);
        let mut regs = self.regs(b, c);
        let s = regs.read(ldc::reg::STATUS)?;
        match self.latch.on_status(s, c.channel, c.far_status) {
            StatusAction::Idle => {}
            StatusAction::Error(r) => link.push(r, None),
            StatusAction::ReadData => {
                let msb = regs.read(ldc::reg::data_msb(c.channel))?;
                let lsb = regs.read(ldc::reg::data_lsb(c.channel))?;
                let dur = b.now().wrapping_sub(start);
                let t = (B::micros(dur), B::micros(self.interval_max));
                self.interval_max = 0;
                link.push(self.latch.reading(msb, lsb), Some(t));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
#[path = "ldc1612_poll_tests.rs"]
mod tests;
