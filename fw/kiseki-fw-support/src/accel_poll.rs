// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The accelerometer session for a firmware that is one loop, without an
//! executor (`docs/eddy-probe.md` "Sensor-only devices").
//!
//! [`AccelPoll::step`] does what the task of `accel_task` does
//! between two of its waits, for any [`AccelChip`], with the same rules and
//! the same SPI transactions in the same order: standby at start and at the
//! end of a stream; a configuration job with its id check and read-back; a
//! stream start with its read-back; a poll every
//! [`crate::accel_chip::POLL_SAMPLES`] sample periods; the check of a chip
//! that delivers too little.
//!
//! One thing differs: a pass reads at most [`ENTRIES_PER_PASS`] FIFO entries
//! and the next pass goes on, so that a full FIFO does not hold the loop.
//!
//! Times are device ticks (`u32`, wrapping).

use crate::accel_chip::{AccelChip, Regs, Run, STALL_ENTRIES, STALL_POLLS, check_id, poll_us};
use core::marker::PhantomData;
use kiseki_proto::{
    AccelChipId, AccelConfig, AccelConfigResult, AccelError, AccelStatus, tick_diff,
};

/// Most FIFO entries read in one pass: a quarter of the ADXL345's FIFO.
pub const ENTRIES_PER_PASS: u8 = 8;

/// A failed transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Failed;

/// The chip's bus and the clock.
pub trait AccelBus {
    /// Device ticks per microsecond.
    const TICKS_PER_US: u32;
    /// The device tick.
    fn now(&mut self) -> u32;
    /// Exchange `buf` in one transaction (chip select low throughout), in
    /// bounded time.
    fn transfer(&mut self, buf: &mut [u8]) -> Result<(), Failed>;
}

/// The device logic's side.
pub trait AccelPollLink {
    /// A configuration job, if one waits and its reply has room.
    fn take_job(&mut self) -> Option<AccelConfig>;
    /// The running stream, `None` when none runs.
    fn run(&mut self) -> Option<Run>;
    /// One FIFO entry: the tick at which its read started, the entries
    /// after it, the raw X, Y, Z bytes.
    fn push(&mut self, tick: u32, left: u8, raw: [u8; 6]);
    /// A FIFO overflow, or the end of the stream.
    fn event(&mut self, status: AccelStatus);
    /// The taken job's result.
    fn finish(&mut self, r: AccelConfigResult);
}

/// The session's state.
#[derive(Debug)]
pub struct AccelPoll<C> {
    /// The chip may be measuring though no stream runs: stop it.
    standby: bool,
    /// The stream being served (its run).
    serving: Option<u32>,
    /// Scheduled start of the next poll, while serving.
    next: u32,
    /// Entries of the current poll still to be read.
    left: u8,
    /// End of the last entry read, for the pop gap.
    popped: Option<u32>,
    /// Polls and samples since the chip last delivered enough.
    polls: u8,
    got: u8,
    /// Entries of the stream still to be read and dropped.
    discard: u8,
    chip: PhantomData<C>,
}

impl<C: AccelChip> Default for AccelPoll<C> {
    fn default() -> Self {
        Self::new()
    }
}

#[inline(never)]
fn read<C: AccelChip, B: AccelBus>(b: &mut B, reg: u8) -> Result<u8, Failed> {
    let mut f = [C::read_cmd(reg), 0];
    b.transfer(&mut f)?;
    let [_, v] = f;
    Ok(v)
}

/// Whether every register reads back as `want`.
#[inline(never)]
fn holds<C: AccelChip, B: AccelBus>(b: &mut B, want: &Regs) -> Result<bool, Failed> {
    for &(reg, v) in want.as_slice() {
        if read::<C, B>(b, reg)? != v {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Write `w`, then whether every register of `check` reads back.
#[inline(never)]
fn apply<C: AccelChip, B: AccelBus>(b: &mut B, w: &Regs, check: &Regs) -> Result<bool, Failed> {
    for &(reg, v) in w.as_slice() {
        b.transfer(&mut C::write_frame(reg, v))?;
    }
    holds::<C, B>(b, check)
}

/// The configuration job (the chip left not measuring).
#[inline(never)]
fn configure<C: AccelChip, B: AccelBus>(b: &mut B, cfg: &AccelConfig) -> AccelConfigResult {
    let id = read::<C, B>(b, C::ID_REG).map_err(|_| AccelError::Bus)?;
    check_id(id, C::KIND.chip_id())?;
    if cfg.kind != C::KIND {
        return Err(AccelError::WrongChip(id));
    }
    if !C::KIND.has_rate(cfg.rate) {
        return Err(AccelError::NoSuchAccel);
    }
    match apply::<C, B>(b, &C::config_writes(cfg), &C::config_check(cfg)) {
        Ok(true) => Ok(AccelChipId { devid: id }),
        _ => Err(AccelError::Bus),
    }
}

/// Configure, FIFO and measuring on, read back.
#[inline(never)]
fn start<C: AccelChip, B: AccelBus>(b: &mut B, cfg: &AccelConfig) -> Result<(), AccelStatus> {
    match apply::<C, B>(b, &C::start_writes(cfg), &C::start_check(cfg)) {
        Ok(true) => Ok(()),
        Ok(false) => Err(AccelStatus::NotConfigured),
        Err(Failed) => Err(AccelStatus::Bus),
    }
}

/// A chip that delivered too little: why.
#[inline(never)]
fn stalled<C: AccelChip, B: AccelBus>(b: &mut B, cfg: &AccelConfig) -> AccelStatus {
    if read::<C, B>(b, C::ID_REG) != Ok(C::KIND.chip_id()) {
        return AccelStatus::Bus;
    }
    match holds::<C, B>(b, &C::stall_check(cfg)) {
        Ok(false) => AccelStatus::NotConfigured,
        _ => AccelStatus::Bus,
    }
}

impl<C: AccelChip> AccelPoll<C> {
    /// The first step stops a chip that a reset left measuring.
    pub const fn new() -> Self {
        Self {
            standby: true,
            serving: None,
            next: 0,
            left: 0,
            popped: None,
            polls: 0,
            got: 0,
            discard: 0,
            chip: PhantomData,
        }
    }

    /// One pass of the loop.
    #[inline(never)]
    pub fn step<B: AccelBus, L: AccelPollLink>(&mut self, b: &mut B, link: &mut L) {
        if core::mem::take(&mut self.standby) {
            let (reg, v) = C::STANDBY;
            let _ = b.transfer(&mut C::write_frame(reg, v));
        }
        if let Some(cfg) = link.take_job() {
            // No job is taken while a stream runs.
            self.serving = None;
            let r = configure::<C, B>(b, &cfg);
            return link.finish(r);
        }
        let Some(run) = link.run() else {
            self.standby = self.serving.take().is_some();
            return;
        };
        let period = poll_us(run.cfg.rate).saturating_mul(B::TICKS_PER_US);
        if self.serving != Some(run.run) {
            *self = Self::new();
            self.standby = false;
            self.serving = Some(run.run);
            self.discard = C::START_DISCARD;
            if let Err(st) = start::<C, B>(b, &run.cfg) {
                link.event(st);
            }
            self.next = b.now().wrapping_add(period);
            return;
        }
        if self.left == 0 && tick_diff(b.now(), self.next) < 0 {
            return;
        }
        if let Err(st) = self.poll(b, link, &run.cfg) {
            // The stream is over: the next step finds none.
            return link.event(st);
        }
        if self.left > 0 {
            return;
        }
        // One period after the scheduled start, but at least a quarter
        // period from now (`accel_task::next_poll`).
        let due = self.next.wrapping_add(period);
        let least = b.now().wrapping_add(period >> 2);
        self.next = if tick_diff(due, least) > 0 {
            due
        } else {
            least
        };
    }

    /// A new poll or the rest of one.
    fn poll<B: AccelBus, L: AccelPollLink>(
        &mut self,
        b: &mut B,
        link: &mut L,
        cfg: &AccelConfig,
    ) -> Result<(), AccelStatus> {
        if self.left == 0 {
            self.pop_gap(b);
            let s = read::<C, B>(b, C::FIFO_STATUS_REG).map_err(|_| AccelStatus::Bus)?;
            let (n, overflow) = C::fifo(s).ok_or(AccelStatus::Bus)?;
            if overflow {
                link.event(AccelStatus::Overflow);
            }
            self.left = n;
            self.polls = self.polls.saturating_add(1);
            self.got = self.got.saturating_add(n);
        }
        for _ in 0..self.left.min(ENTRIES_PER_PASS) {
            self.pop_gap(b);
            let tick = b.now();
            let mut f = C::entry_frame();
            let r = b.transfer(&mut f);
            self.popped = Some(b.now());
            r.map_err(|_| AccelStatus::Bus)?;
            self.left = self.left.saturating_sub(1);
            let [_, raw @ ..] = f;
            if self.discard > 0 {
                self.discard = self.discard.saturating_sub(1);
            } else {
                link.push(tick, self.left, raw);
            }
        }
        if self.left > 0 {
            return Ok(());
        }
        if self.got >= STALL_ENTRIES {
            (self.polls, self.got) = (0, 0);
        } else if self.polls >= STALL_POLLS {
            return Err(stalled::<C, B>(b, cfg));
        }
        Ok(())
    }

    /// Wait out the FIFO pop time after the last entry read, one µs more
    /// than the chip's.
    fn pop_gap<B: AccelBus>(&mut self, b: &mut B) {
        if let Some(t) = self.popped.take() {
            let gap = C::FIFO_POP_US
                .saturating_add(1)
                .saturating_mul(B::TICKS_PER_US);
            while b.now().wrapping_sub(t) < gap {}
        }
    }
}

#[cfg(test)]
#[path = "accel_poll_tests.rs"]
mod tests;
