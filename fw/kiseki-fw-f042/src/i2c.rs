// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! I2C1 as the eddy probe's bus: blocking transfers, each bounded.

use crate::chip::{TICKS_PER_US, now};
use kiseki_fw_support::i2c::{self as bus, OpenDrainPair};
use kiseki_fw_support::ldc1612_poll::{Failed, PollBus};
use kiseki_proto::EddyProbeBusMode;
use pac::gpio::vals::{Moder, Ot, Pupdr};
use pac::i2c::vals::{Autoend, Dir};
use stm32_metapac as pac;

const PORT: pac::gpio::Gpio = pac::GPIOB;
const SCL: usize = 6;
const SDA: usize = 7;
const AF: u8 = 1;

/// TIMINGR at 48 MHz for 400 and 100 kHz (RM0091 Rev 10, Table 95).
const TIMING_400: u32 = 0x5033_0309;
const TIMING_100: u32 = 0xB042_0F13;

/// The bus. A transfer holds the loop up; what must go on meanwhile is `.0`,
/// called while it waits. The controller holds the clock low when it is served
/// late, so a call delays the transfer and loses nothing (RM0091 Rev 10,
/// 26.4.8, pp. 642 to 643).
pub struct I2c<F>(pub F);

/// The pins as GPIOs since tick `.0`: times count from there, so that no
/// wait sees the tick wrap.
struct Lines(u32);

fn level(n: usize, release: bool) {
    PORT.bsrr().write(|w| {
        if release {
            w.set_bs(n, true);
        } else {
            w.set_br(n, true);
        }
    });
}

impl OpenDrainPair for Lines {
    fn scl(&mut self, release: bool) {
        level(SCL, release);
    }
    fn sda(&mut self, release: bool) {
        level(SDA, release);
    }
    fn scl_high(&mut self) -> bool {
        PORT.idr().read().0 & (1 << SCL) != 0
    }
    fn sda_high(&mut self) -> bool {
        PORT.idr().read().0 & (1 << SDA) != 0
    }
    /// Counts of 64 ticks, a third longer than a microsecond: every wait
    /// is a lower bound, and the core has no divider.
    fn now_us(&mut self) -> u64 {
        u64::from(now().wrapping_sub(self.0) >> 6)
    }
}

fn mode(m: Moder) {
    PORT.moder().modify(|w| {
        w.set_moder(SCL, m);
        w.set_moder(SDA, m);
    });
}

impl<F: FnMut()> PollBus for I2c<F> {
    const TICKS_PER_US: u32 = TICKS_PER_US;

    fn now(&mut self) -> u32 {
        now()
    }

    /// Without a division: exact to 1 µs, and at most 62 ms.
    fn micros(ticks: u32) -> u32 {
        const { assert!(TICKS_PER_US == 48) };
        ((ticks.min(3_000_000) >> 4) * 21_846) >> 16
    }

    fn release(&mut self, internal_pull_ups: bool) {
        let pull = if internal_pull_ups {
            Pupdr::PULL_UP
        } else {
            Pupdr::FLOATING
        };
        level(SCL, true);
        level(SDA, true);
        PORT.otyper().modify(|w| {
            w.set_ot(SCL, Ot::OPEN_DRAIN);
            w.set_ot(SDA, Ot::OPEN_DRAIN);
        });
        PORT.pupdr().modify(|w| {
            w.set_pupdr(SCL, pull);
            w.set_pupdr(SDA, pull);
        });
        PORT.afr(0).modify(|w| {
            w.set_afr(SCL, AF);
            w.set_afr(SDA, AF);
        });
        mode(Moder::OUTPUT);
        pac::I2C1.cr1().write(|_| {});
    }

    fn open(&mut self, m: EddyProbeBusMode) {
        self.release(m.internal_pull_ups);
        let _ = bus::recover(&mut Lines(now()));
        pac::RCC.apb1rstr().modify(|w| w.set_i2c1rst(true));
        pac::RCC.apb1rstr().modify(|w| w.set_i2c1rst(false));
        mode(Moder::ALTERNATE);
        let t = if m.khz >= 400 { TIMING_400 } else { TIMING_100 };
        pac::I2C1.timingr().write_value(pac::i2c::regs::Timingr(t));
        pac::I2C1.cr1().write(|w| w.set_pe(true));
    }

    fn transfer(
        &mut self,
        addr: u8,
        w: &[u8],
        r: &mut [u8],
        timeout_us: u32,
    ) -> Result<(), Failed> {
        let i2c = pac::I2C1;
        let start = |n: usize, dir: Dir, end: Autoend| {
            i2c.cr2().write(|c| {
                c.set_sadd(u16::from(addr) << 1);
                c.set_nbytes(n as u8);
                c.set_dir(dir);
                c.set_autoend(end);
                c.set_start(true);
            });
        };
        i2c.icr().write_value(pac::i2c::regs::Icr(u32::MAX));
        let last = if r.is_empty() {
            Autoend::AUTOMATIC
        } else {
            Autoend::SOFTWARE
        };
        start(w.len(), Dir::WRITE, last);
        let limit = timeout_us * TICKS_PER_US;
        let t = now();
        let (mut out, mut into) = (w.iter(), r.iter_mut());
        let mut reading = false;
        let mut nack = false;
        loop {
            // BERR is not looked at: in master mode it can come for nothing
            // and says nothing about the transfer (ES0243 Rev 4, 2.10.4).
            let s = i2c.isr().read();
            if s.rxne() {
                let d = i2c.rxdr().read().rxdata();
                if let Some(x) = into.next() {
                    *x = d;
                }
            }
            // The peripheral sends the STOP after a NACK by itself.
            nack |= s.nackf();
            if s.stopf() {
                let whole = out.next().is_none() && into.next().is_none();
                return if nack || !whole {
                    Err(Failed { nack })
                } else {
                    Ok(())
                };
            }
            if s.arlo() || now().wrapping_sub(t) > limit {
                return Err(Failed { nack: false });
            }
            if s.txis() {
                if let Some(d) = out.next() {
                    i2c.txdr().write(|x| x.set_txdata(*d));
                }
            } else if s.tc() && !reading {
                reading = true;
                start(into.len(), Dir::READ, Autoend::AUTOMATIC);
            } else {
                (self.0)();
            }
        }
    }
}
