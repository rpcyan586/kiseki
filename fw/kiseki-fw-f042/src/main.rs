// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
//! Kiseki sensor-only firmware for the STM32F042: one loop, no executor.
//!
//! The device logic is `kiseki_fw_core::sensor_only`, the eddy probe's
//! session `kiseki_fw_support::ldc1612_poll`; this crate is the chip: the
//! clocks and guards ([`chip`]), the bus ([`i2c`]) and one link (`can` or
//! `usb`). `docs/eddy-probe.md` "Sensor-only devices" describes the whole.
#![no_std]
#![no_main]
#![deny(unsafe_code)]

mod chip;
mod i2c;
#[cfg(link_can)]
#[path = "can.rs"]
mod link;
#[cfg(link_usb)]
#[path = "usb.rs"]
mod link;
mod mem;
mod outbox;

use chip::{TICK_HZ, TICKS_PER_US, now};
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, Ordering};
use kiseki_fw_core::sensor_only::{SensorDevice, SensorHal, SensorIdentity};
use kiseki_fw_core::{BOOTLOADER_REBOOT_DELAY_MS, Config};
use kiseki_fw_support::i2c::BuiltBus;
use kiseki_fw_support::ldc1612_poll::{EddyPoll, PollLink};
use kiseki_proto::*;
use link::Link;
use outbox::TxQueue;
use stm32_metapac as pac;

/// Where the image starts.
const VECTORS_IN_FLASH: usize = 0x0800_2000;

/// The image's id, stamped into the ELF after the link.
#[used]
static IMAGE_ID: AtomicU32 = AtomicU32::new(0);

const BUILT_BUS: BuiltBus = BuiltBus {
    board_index: Some(0),
    scl: 0x16,
    sda: 0x17,
};

/// Longest time the LDC1612 needs from leaving shutdown to answering, with
/// margin (SNOSCY9A, 6.5: tWAKEUP 2 ms at most).
const WAKE_UP_US: u32 = 3_000;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    chip::halt()
}

#[allow(unsafe_code)]
#[cortex_m_rt::exception]
unsafe fn HardFault(_: &cortex_m_rt::ExceptionFrame) -> ! {
    chip::halt()
}

/// The crystal stopped (clock security system): the tick and the eddy
/// probe's reference are wrong from here on. The next boot finds out
/// whether it runs again.
#[allow(unsafe_code)]
#[cortex_m_rt::exception]
unsafe fn NonMaskableInt() -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

struct Hal {
    counters: LinkStats,
}

impl SensorHal for Hal {
    fn now(&self) -> Tick {
        now()
    }
    fn link_counters(&self) -> LinkStats {
        self.counters
    }
}

struct Eddy<'a> {
    dev: &'a mut SensorDevice,
    out: &'a mut TxQueue,
}

impl PollLink for Eddy<'_> {
    fn take_job(&mut self) -> Option<EddyProbeConfig> {
        if self.out.free() == 0 {
            return None;
        }
        self.dev.take_job()
    }
    fn config(&self) -> Option<EddyProbeConfig> {
        self.dev.config()
    }
    fn push(&mut self, reading: EddyProbeReading, poll: Option<(u32, u32)>) {
        self.dev.sample(now(), reading, poll);
    }
    fn finish(&mut self, r: EddyProbeConfigResult) {
        self.dev.finish_job(r, self.out);
    }
}

#[cortex_m_rt::entry]
fn main() -> ! {
    // The state lives in statics: held by value it would be most of the
    // stack. `start` writes the first two, once.
    static mut DEVICE: MaybeUninit<SensorDevice> = MaybeUninit::uninit();
    static mut LINK: MaybeUninit<Link> = MaybeUninit::uninit();
    static mut QUEUE: TxQueue = TxQueue::new();

    let (dev, link) = start(DEVICE, LINK);
    run(dev, link, QUEUE)
}

/// Bring the chip up and build the state in place. Its own function, so
/// that its frame is gone when the loop runs.
#[inline(never)]
fn start(
    dev: &'static mut MaybeUninit<SensorDevice>,
    link: &'static mut MaybeUninit<Link>,
) -> (&'static mut SensorDevice, &'static mut Link) {
    chip::watchdog_start();
    chip::vectors_to_ram();
    let reset_cause = chip::reset_cause();
    let clock = chip::clocks();
    // The reference before the chip that needs it.
    chip::reference_clock();
    chip::output(pac::GPIOA, 15, false);
    chip::wait_us(WAKE_UP_US);

    let uid = chip::uid();
    let device_id = identity::derive_device_id(&uid);
    let id = SensorIdentity {
        uid,
        device_id,
        firmware: FirmwareVersion::new(env!("CARGO_PKG_VERSION")).unwrap_or_default(),
        image_id: ImageId::from_u32(core::hint::black_box(&IMAGE_ID).load(Ordering::Relaxed)),
    };
    let cfg = Config {
        board_hash: 0x1122_3344_5566_7788,
        link: if cfg!(link_can) {
            LinkKind::Can
        } else {
            LinkKind::Usb
        },
        tick_rate_hz: TICK_HZ,
        motion_tick_ticks: TICK_HZ / 20_000,
        max_segment_order: 3,
        max_message: 255,
        max_steps_per_tick: 1,
        bootloader: BootloaderKind::Katapult,
        reset_cause,
        watchdog: true,
        bench: false,
    };
    let dev = dev.write(SensorDevice::new(cfg, id, now()));
    if let Err(f) = clock {
        dev.lock_out(Fault {
            source: FaultSource::System,
            code: FaultCode::BootCheck,
            severity: Severity::Shutdown,
            tick: now(),
            detail: f.detail(),
        });
    }
    let link = new_link(link, &uid, &id);
    link.start();
    (dev, link)
}

/// The loop.
fn run(dev: &mut SensorDevice, link: &mut Link, out: &mut TxQueue) -> ! {
    let mut hal = Hal {
        counters: LinkStats::default(),
    };
    let mut bus = i2c::I2c;
    let mut eddy = EddyPoll::new(now());
    let mut reboot_at = None;

    loop {
        if !chip::stack_ok() {
            chip::halt();
        }
        chip::watchdog_feed();
        // A request waits for a free slot, so its reply is never dropped.
        if out.free() > 0 {
            hal.counters = link.counters();
            let active = dev.host_active();
            let ended = link.receive(active, |m, tick| dev.handle(m, tick, &hal, out));
            if ended {
                dev.host_link_lost();
                out.clear();
            }
        }
        eddy.step(&mut bus, &mut Eddy { dev, out }, &BUILT_BUS);
        dev.poll(now(), out);
        link.transmit(out);
        if dev.bootloader_pending() {
            let t = *reboot_at.get_or_insert(now());
            if now().wrapping_sub(t) > u32::from(BOOTLOADER_REBOOT_DELAY_MS) * 1000 * TICKS_PER_US {
                chip::reboot_to_bootloader();
            }
        }
    }
}

/// The CAN node in its place, answering discovery with this image's
/// identity.
#[cfg(link_can)]
#[inline(never)]
fn new_link(
    place: &'static mut MaybeUninit<Link>,
    uid: &[u8; 12],
    id: &SensorIdentity,
) -> &'static mut Link {
    // The crystal's and the watchdog oscillator's start-up times against
    // the internal oscillator: what tells two boards with one unique id
    // apart.
    let mut noise = kiseki_fw_support::entropy::Entropy::new();
    noise.add(now());
    noise.add_bytes(uid);
    let key = identity::discovery_key(uid, &id.device_id);
    let link = place.write(Link::new(key, noise.finish()));
    link.set_identity(&Identity {
        protocol_version: PROTOCOL_VERSION,
        schema_hash: SCHEMA_HASH,
        build_hash: 0x1122_3344_5566_7788,
        device_id: id.device_id,
        firmware: id.firmware,
        image_id: id.image_id,
    });
    link
}

/// The USB link in its place.
#[cfg(link_usb)]
#[inline(never)]
fn new_link(
    place: &'static mut MaybeUninit<Link>,
    _uid: &[u8; 12],
    id: &SensorIdentity,
) -> &'static mut Link {
    place.write(Link::new(id.device_id))
}
