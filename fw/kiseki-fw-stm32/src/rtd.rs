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
//!
//! With the accelerometer on the same wires (`cfg(accel_on_rtd_bus)`) both
//! tasks run here, joined over one master: a transaction of one runs from
//! chip select low to high without waiting, so the other waits for at most
//! one (`soft_spi::Wires`, tested in `shared_spi_tests.rs`).

use crate::board;
use core::sync::atomic::{AtomicU32, Ordering};
use kiseki_fw_support::accel_task::EmbassyTime;
use kiseki_fw_support::adc_latest as latest;
use kiseki_fw_support::max31865::{Chip, Sink, SoftBus, State, cycle};
use kiseki_fw_support::soft_spi::{
    self, DelayNs, HALF_PERIOD_NS, InputPin, OutputPin, SoftSpi, Wires,
};

const N: usize = board::RTD.len();

/// Per converter: `seq << 16 | value` of the latest reading (`seq` 0 = none
/// yet). Plain loads and stores, one writer.
static LATEST: [AtomicU32; N] = [const { AtomicU32::new(0) }; N];

/// Core clock cycles of at least `ns`.
const fn cycles(ns: u32) -> u32 {
    soft_spi::cycles(ns, crate::chip::SYSCLK_HZ)
}

/// Half a clock period of the accelerometer's transactions, ns.
#[cfg(accel_on_rtd_bus)]
const ACCEL_HALF_NS: u32 = soft_spi::half_period_ns(
    <board::AccelChip as kiseki_fw_support::accel_chip::AccelChip>::SPI_HZ,
);

/// A busy wait of at least the time asked: a pass of the loop counts as one
/// cycle, and takes one on a Cortex-M7 but about three on the others. The bus asks for half a clock
/// period and for its chip select time, a microsecond: constants, not a
/// division each time.
#[derive(Clone, Copy)]
struct Wait;

impl DelayNs for Wait {
    fn delay_ns(&mut self, ns: u32) {
        cortex_m::asm::delay(match ns {
            #[cfg(accel_on_rtd_bus)]
            ACCEL_HALF_NS => const { cycles(ACCEL_HALF_NS) },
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

/// SCK, MOSI, MISO, the converters' chip selects and those of the chips on
/// the wires that nothing reads, held high (`board::rtd_pins!`).
type Pins<O, I, H> = (O, O, I, [O; N], H);

/// The task (never returns).
#[cfg(not(accel_on_rtd_bus))]
pub async fn run<O: OutputPin, I: InputPin, H>((sck, mosi, miso, cs, _idle): Pins<O, I, H>) {
    read(SoftSpi::new(sck, mosi, miso, Wait, HALF_PERIOD_NS), cs).await
}

/// The task and the accelerometer's, whose chip select is `accel_cs`
/// (`board::accel_cs!`), on one master (never returns).
#[cfg(accel_on_rtd_bus)]
pub async fn run<O: OutputPin, I: InputPin, H>(
    (sck, mosi, miso, cs, _idle): Pins<O, I, H>,
    accel_cs: O,
) {
    let wires = core::cell::RefCell::new(SoftSpi::new(sck, mosi, miso, Wait, HALF_PERIOD_NS));
    let mut accel = soft_spi::SoftSpiDevice::new(&wires, accel_cs, ACCEL_HALF_NS);
    embassy_futures::join::join(read(&wires, cs), crate::accel::run(&mut accel)).await;
}

/// Read the converters for ever.
async fn read<W: Wires, O: OutputPin>(wires: W, cs: [O; N]) {
    let mut bus = SoftBus::new(wires, cs);
    let mut chips = board::RTD.map(Chip::new);
    loop {
        cycle(&mut bus, EmbassyTime, &mut chips, &mut Publish).await;
    }
}

/// The latest reading of converter `i` if it is newer than `seen` (updated).
pub fn take(i: usize, seen: &mut u16) -> Option<u16> {
    latest::take(LATEST.get(i)?.load(Ordering::Relaxed), seen)
}
