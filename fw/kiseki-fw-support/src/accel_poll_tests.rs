// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The stepped session put in the place of the sampling task, for the tests
//! of the ADXL345 task (`adxl345_task_tests.rs`, run here a second time):
//! the same chip, the same faults, the same transactions expected.

#![allow(clippy::arithmetic_side_effects, clippy::indexing_slicing)]

extern crate std;

use super::*;
use crate::accel_task::{AccelLink, EmbassyTime, next_poll};
use crate::adxl345::Adxl345;
use core::pin::pin;
use core::task::{Context, Poll, Waker};
use embassy_time::MockDriver;
use embedded_hal_async::spi::SpiDevice;

// What the task's tests take from their parent.
use crate::adxl345 as chip;
use embassy_time::{Duration, Instant, Timer};
use embedded_hal_async::spi::Operation;
use kiseki_proto::{AccelRate, adxl345 as dev};

/// As the image's transfer (`kiseki-fw-f042`, `spi.rs`).
const TRANSFER_TIMEOUT_US: u64 = 100;
/// A pass of the loop.
const PASS_US: u64 = 50;

/// `f` run to its end here, as a blocking driver does: the mock time goes on
/// with it, for at most `us`.
fn block<F: Future>(us: u64, f: F) -> Option<F::Output> {
    let mut f = pin!(f);
    let mut cx = Context::from_waker(Waker::noop());
    for _ in 0..=us {
        if let Poll::Ready(r) = f.as_mut().poll(&mut cx) {
            return Some(r);
        }
        MockDriver::get().advance(Duration::from_micros(1));
    }
    None
}

struct Blocking<'a, S>(&'a mut S);

impl<S: SpiDevice> AccelBus for Blocking<'_, S> {
    const TICKS_PER_US: u32 = 1;
    /// Reading the clock takes time, or a wait for it would not end.
    fn now(&mut self) -> u32 {
        MockDriver::get().advance(Duration::from_micros(1));
        Instant::now().as_micros() as u32
    }
    fn transfer(&mut self, buf: &mut [u8]) -> Result<(), Failed> {
        let mut ops = [Operation::TransferInPlace(buf)];
        match block(TRANSFER_TIMEOUT_US, self.0.transaction(&mut ops)) {
            Some(Ok(())) => Ok(()),
            _ => Err(Failed),
        }
    }
}

struct Core<'a, L>(&'a mut L);

impl<L: AccelLink> AccelPollLink for Core<'_, L> {
    fn take_job(&mut self) -> Option<AccelConfig> {
        self.0.take_job()
    }
    fn run(&mut self) -> Option<Run> {
        self.0.run()
    }
    fn push(&mut self, tick: u32, left: u8, raw: [u8; 6]) {
        self.0.push(tick, left, raw);
    }
    fn event(&mut self, status: AccelStatus) {
        self.0.event(status);
    }
    fn finish(&mut self, r: AccelConfigResult) {
        assert!(block(0, self.0.finish(r)).is_some());
    }
}

/// The loop: a step every pass.
async fn run<S: SpiDevice, L: AccelLink>(spi: &mut S, link: &mut L) -> ! {
    let mut p = AccelPoll::<Adxl345>::new();
    loop {
        p.step(&mut Blocking(spi), &mut Core(link));
        Timer::after_micros(PASS_US).await;
    }
}

#[path = "adxl345_task_tests.rs"]
mod as_the_task;

/// A chip that answers as configured, its FIFO always at `entries`; what
/// was read and written in a step.
struct Full {
    tick: u32,
    regs: [u8; 64],
    entries: u8,
    reads: u8,
    emptied: u8,
    /// When each entry's transfer began.
    began: std::vec::Vec<u32>,
}

impl Full {
    fn new() -> Self {
        Self {
            tick: 0,
            regs: [0; 64],
            entries: 0,
            reads: 0,
            emptied: 0,
            began: std::vec::Vec::new(),
        }
    }
}

impl AccelBus for Full {
    const TICKS_PER_US: u32 = 1;
    fn now(&mut self) -> u32 {
        self.tick += 1;
        self.tick
    }
    fn transfer(&mut self, buf: &mut [u8]) -> Result<(), Failed> {
        let (read, reg) = (buf[0] & 0x80 != 0, buf[0] & 0x3F);
        match (read, reg) {
            (true, dev::REG_DATAX0) => {
                self.reads += 1;
                self.began.push(self.tick);
            }
            (true, dev::REG_FIFO_STATUS) => buf[1] = self.entries,
            (true, _) => buf[1] = self.regs[usize::from(reg)],
            (false, _) => {
                self.emptied += u8::from(reg == dev::REG_FIFO_CTL && buf[1] == 0);
                self.regs[usize::from(reg)] = buf[1];
            }
        }
        self.tick += 20;
        Ok(())
    }
}

/// A stream that runs, and the tick and `left` of every entry pushed.
struct Runs(u32, std::vec::Vec<(u32, u8)>);

impl AccelPollLink for Runs {
    fn take_job(&mut self) -> Option<AccelConfig> {
        None
    }
    fn run(&mut self) -> Option<Run> {
        Some(Run {
            cfg: AccelConfig {
                accel: 0,
                kind: kiseki_proto::AccelKind::Adxl345,
                rate: AccelRate::Hz3200,
                range: kiseki_proto::AccelRange::G16,
            },
            run: self.0,
        })
    }
    fn push(&mut self, tick: u32, left: u8, _: [u8; 6]) {
        self.1.push((tick, left));
    }
    fn event(&mut self, status: AccelStatus) {
        assert_eq!(status, AccelStatus::Overflow);
    }
    fn finish(&mut self, _: AccelConfigResult) {}
}

/// The loop has the probe to look after: a full FIFO takes several passes,
/// and its entries keep their order and count. Each has the tick from before
/// its transfer, which the host's fit of the sample times counts on.
#[test]
fn a_full_fifo_is_read_over_several_passes() {
    let (mut b, mut l) = (Full::new(), Runs(1, std::vec::Vec::new()));
    let mut p = AccelPoll::<Adxl345>::new();
    p.step(&mut b, &mut l);
    b.entries = 32;
    b.tick += 10_000;
    for pass in 1..=4 {
        p.step(&mut b, &mut l);
        assert_eq!(b.reads, pass * ENTRIES_PER_PASS);
    }
    assert!(l.1.iter().map(|e| e.1).eq((0..32).rev()));
    assert!(l.1.iter().map(|e| e.0).eq(b.began.iter().copied()));
    p.step(&mut b, &mut l);
    assert_eq!(b.reads, 32, "the next poll is not due");
}

/// A stream stopped and started between two passes is a new one: the FIFO
/// is emptied, though no pass saw the first one's end.
#[test]
fn a_new_run_starts_again() {
    let (mut b, mut l) = (Full::new(), Runs(1, std::vec::Vec::new()));
    let mut p = AccelPoll::<Adxl345>::new();
    p.step(&mut b, &mut l);
    p.step(&mut b, &mut l);
    assert_eq!(b.emptied, 1);
    l.0 = 2;
    p.step(&mut b, &mut l);
    assert_eq!(b.emptied, 2);
}
