// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! RTD converters (MAX31865) on a bit-banged SPI bus (docs/thermal.md "RTD
//! converters").
//!
//! Shared source: `kiseki-fw-rp` includes this file by `#[path]`.
//!
//! A thread-mode task runs `kiseki_fw_support::max31865::cycle` for ever,
//! about 78 ms a cycle. Each reading goes to the motion interrupt as the
//! thermistors' do (`adc.rs`): with a sequence number in [`LATEST`], taken once by
//! `Thermal::adc_read`. A converter that gives nothing leaves its slot as
//! it was, so its channel goes stale. The core clocks every bit, at 1 MHz at
//! most (about a third of that on a Cortex-M0+ or M4, [`Wait`]); interrupts
//! only stretch a clock phase, and other tasks run between transactions.

use crate::board;
use core::sync::atomic::{AtomicU32, Ordering};
use kiseki_fw_support::accel_task::EmbassyTime;
use kiseki_fw_support::adc_latest as latest;
use kiseki_fw_support::max31865::{Chip, Sink, SoftBus, State, cycle};
use kiseki_fw_support::soft_spi::{DelayNs, HALF_PERIOD_NS, InputPin, OutputPin, SoftSpi};

const N: usize = board::RTD.len();

/// Per converter: `seq << 16 | value` of the latest reading (`seq` 0 = none
/// yet). Plain loads and stores, one writer.
static LATEST: [AtomicU32; N] = [const { AtomicU32::new(0) }; N];

/// Core clock cycles of at least `ns`.
const fn cycles(ns: u32) -> u32 {
    let c = (ns as u64 * crate::chip::SYSCLK_HZ as u64).div_ceil(1_000_000_000);
    if c == 0 { 1 } else { c as u32 }
}

/// A busy wait of at least the time asked: a pass of the loop counts as one
/// cycle, and takes one on a Cortex-M7 but about three on the others. The bus asks for half a clock
/// period and for its chip select time, a microsecond: constants, not a
/// division each time.
#[derive(Clone, Copy)]
struct Wait;

impl DelayNs for Wait {
    fn delay_ns(&mut self, ns: u32) {
        cortex_m::asm::delay(match ns {
            0..=HALF_PERIOD_NS => const { cycles(HALF_PERIOD_NS) },
            _ => const { cycles(1_000) }.saturating_mul(ns.div_ceil(1_000)),
        });
    }
}

struct Publish;

impl Sink for Publish {
    fn publish(&mut self, chip: usize, raw: u16) {
        if let Some(slot) = LATEST.get(chip) {
            let seq = latest::next_seq(slot.load(Ordering::Relaxed) >> 16);
            slot.store(latest::pack16(seq, raw), Ordering::Relaxed);
        }
    }

    fn note(&mut self, chip: usize, state: State) {
        let name = board::RTD_NAMES.get(chip).copied().unwrap_or("?");
        match state {
            State::Good => defmt::info!("rtd {=str}: reading", name),
            State::Fault(bits) => defmt::warn!("rtd {=str}: fault status {=u8:#04x}", name, bits),
            State::Lost => defmt::warn!("rtd {=str}: does not answer as configured", name),
        }
        let _ = name;
    }
}

/// The task (never returns): SCK, MOSI, MISO, the converters' chip selects
/// and those of the other chips on the wires, held high (`board::rtd_pins!`).
pub async fn run<O: OutputPin, I: InputPin, H>((sck, mosi, miso, cs, _idle): (O, O, I, [O; N], H)) {
    let spi = SoftSpi::new(sck, mosi, miso, Wait, HALF_PERIOD_NS);
    let mut bus = SoftBus::new(spi, cs, Wait);
    let mut chips = board::RTD.map(Chip::new);
    loop {
        cycle(&mut bus, EmbassyTime, &mut chips, &mut Publish).await;
    }
}

/// The latest reading of converter `i` if it is newer than `seen` (updated).
pub fn take(i: usize, seen: &mut u16) -> Option<u16> {
    latest::take(LATEST.get(i)?.load(Ordering::Relaxed), seen)
}
