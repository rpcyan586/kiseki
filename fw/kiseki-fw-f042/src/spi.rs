// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! SPI1 as the ADXL345's bus: blocking transfers, each bounded.
//!
//! SCK, MISO and MOSI are PA5, PA6 and PA7, alternate function 0 (datasheet
//! DocID025832 Rev 5, Tables 13 and 14, pp. 33 and 37). The chip select is
//! the board file's.

use crate::board::ACCEL_CS;
use crate::chip::{TICKS_PER_US, alternate, now, output_pin};
use kiseki_fw_support::accel_poll::{AccelBus, Failed};
use kiseki_fw_support::adxl345::SPI_MAX_HZ;
use pac::spi::vals::{Br, Cpha, Cpol, Ds, Frxth, Mstr};
use stm32_metapac as pac;

/// The clock divided by 16: 3 MHz. By 8 it is above the chip's maximum.
const BAUD: Br = Br::DIV16;
const _: () = assert!(crate::chip::TICK_HZ / 16 <= SPI_MAX_HZ);
const _: () = assert!(crate::chip::TICK_HZ / 8 > SPI_MAX_HZ);

/// Longest transfer, µs. The master makes the clock, so nothing on the bus
/// can hold one up: the longest, 7 bytes, is 19 µs of clock. Only a dead
/// peripheral reaches this.
const LIMIT_US: u32 = 100;

/// Chip select high for at least 250 ns between transfers (ADXL345 Rev. 0,
/// Table 9, p. 8, `tCS,DIS`), in core cycles.
const DESELECT_CYCLES: u32 = 12;

/// The bus.
pub struct Spi;

/// Chip select high, before anything else moves on the pins: with it low
/// the chip would take edges on the other three for a transfer.
pub fn deselect() {
    output_pin(ACCEL_CS, true);
}

impl Spi {
    /// The peripheral and its pins, with the chip deselected.
    pub fn new() -> Self {
        use pac::gpio::vals::Pupdr;
        deselect();
        pac::RCC.apb2enr().modify(|w| w.set_spi1en(true));
        Self::reset();
        // Without a chip MISO reads as ones, which no ADXL345 sends.
        pac::GPIOA
            .pupdr()
            .modify(|w| w.set_pupdr(6, Pupdr::PULL_UP));
        for n in 5..=7 {
            alternate(pac::GPIOA, n, 0);
        }
        Self
    }

    /// SPI1 from its reset state: master, mode 3, 8 bits, chip select by
    /// software (RM0091 Rev 10, 28.9.1 and 28.9.2, pp. 814 to 818).
    fn reset() {
        let r = pac::RCC.apb2rstr();
        r.modify(|w| w.set_spi1rst(true));
        r.modify(|w| w.set_spi1rst(false));
        let s = pac::SPI1;
        s.cr2().write(|w| {
            w.set_ds(Ds::BITS8);
            w.set_frxth(Frxth::QUARTER);
        });
        s.cr1().write(|w| {
            w.set_cpol(Cpol::IDLE_HIGH);
            w.set_cpha(Cpha::SECOND_EDGE);
            w.set_mstr(Mstr::MASTER);
            w.set_br(BAUD);
            w.set_ssm(true);
            w.set_ssi(true);
            w.set_spe(true);
        });
    }
}

impl AccelBus for Spi {
    const TICKS_PER_US: u32 = TICKS_PER_US;

    fn now(&mut self) -> u32 {
        now()
    }

    #[inline(never)]
    fn transfer(&mut self, buf: &mut [u8]) -> Result<(), Failed> {
        let s = pac::SPI1;
        let t = now();
        let late = || now().wrapping_sub(t) > LIMIT_US * TICKS_PER_US;
        output_pin(ACCEL_CS, false);
        let mut r = Ok(());
        // One byte at a time: its answer is there before the next goes out,
        // so nothing overruns however late the loop is.
        'bytes: for b in buf {
            s.dr8().write_value(*b);
            while !s.sr().read().rxne() {
                if late() {
                    r = Err(Failed);
                    break 'bytes;
                }
            }
            *b = s.dr8().read();
        }
        // The last bit's clock edge is back at its idle level.
        while r.is_ok() && s.sr().read().bsy() {
            if late() {
                r = Err(Failed);
            }
        }
        output_pin(ACCEL_CS, true);
        if r.is_err() {
            Self::reset();
        }
        cortex_m::asm::delay(DESELECT_CYCLES);
        r
    }
}
