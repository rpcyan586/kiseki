// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The USB link: the full-speed device block by registers under
//! [`Port`], polled from the loop. The hardware answers NAK until the
//! loop comes round, so nothing is lost while the eddy probe is read.
//!
//! The interrupt only notes when a data packet arrived, for the clock
//! answer; the loop unmasks it again.

use crate::chip::{now, wait_us};
use crate::outbox::TxQueue;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use kiseki_fw_support::usb_cdc::{
    BusFlags, Control, EP_DATA, EP_NOTIFY, Endpoint0, PACKET, Port, Reply, UsbChip,
};
use kiseki_link::cobs::{self, Decoder};
use kiseki_proto::{DeviceId, LinkStats, MIN_LINK_MESSAGE};
use pac::interrupt;
use pac::usb::regs::{Epr, Istr};
use stm32_metapac as pac;

/// Largest message taken from the host.
const MESSAGE: usize = 255;
/// How long the pull-up stays off, for the host to see a new device after
/// the bootloader's.
const DETACH_US: u32 = 10_000;

/// Packet memory: the buffer table (3 entries of 8 bytes), then a buffer
/// per direction.
const TX0: u16 = 0x40;
const RX0: u16 = 0x80;
const TX1: u16 = 0xC0;
const RX1: u16 = 0x100;
const TX2: u16 = 0x140;
/// COUNTn_RX for a 64-byte buffer: BL_SIZE and one more block of 32.
const COUNT_64: u16 = 0x8400;

/// EPnR bits that a write must repeat, and the two flags a 1 leaves alone.
const KEEP: u32 = 0x070F;
const CTR: u32 = 0x8080;
const CTR_RX: u32 = 0x8000;
const CTR_TX: u32 = 0x0080;
const SETUP: u32 = 0x0800;
/// The bits a 1 toggles: data toggles and states.
const RX_STATE: u32 = 0x3000;
const RX_VALID: u32 = 0x3000;
const RX_STALL: u32 = 0x1000;
const TX_STATE: u32 = 0x0030;
const TX_VALID: u32 = 0x0030;
const TX_NAK: u32 = 0x0020;
const TX_STALL: u32 = 0x0010;
const RX_TOGGLE: u32 = 0x4000;
const TX_TOGGLE: u32 = 0x0040;

const DATA: usize = EP_DATA as usize;
const NOTIFY: usize = EP_NOTIFY as usize;

static ARRIVED: AtomicU32 = AtomicU32::new(0);
static STAMPED: AtomicBool = AtomicBool::new(false);

#[interrupt]
fn USB() {
    let tick = now();
    if epr(DATA) & CTR_RX != 0 && !STAMPED.load(Ordering::Relaxed) {
        ARRIVED.store(tick, Ordering::Relaxed);
        STAMPED.store(true, Ordering::Relaxed);
    }
    pac::USB.cntr().write(|_| {});
}

fn epr(n: usize) -> u32 {
    pac::USB.epr(n & 7).read().0
}

fn epr_write(n: usize, v: u32) {
    pac::USB.epr(n & 7).write_value(Epr(v as _));
}

/// Bring the toggled bits in `mask` to `want`; not on endpoint 0 while a
/// packet waits there. A SETUP sets both directions to NAK, and they stay so
/// until it is served, or it would get the answer to the one before. One
/// that comes between this read and this write still gets it: the register
/// has no atomic change.
#[inline(never)]
fn set(n: usize, mask: u32, want: u32) {
    let e = epr(n);
    if n == 0 && e & CTR_RX != 0 {
        return;
    }
    epr_write(n, (e & KEEP) | CTR | ((e ^ want) & mask));
}

/// Clear one of the CTR flags.
fn clear(n: usize, flag: u32) {
    epr_write(n, (epr(n) & KEEP) | (CTR & !flag));
}

fn mem_write(at: u16, v: u16) {
    pac::USBRAM.mem(usize::from(at / 2) & 511).write_value(v);
}

fn mem_read(at: u16) -> u16 {
    pac::USBRAM.mem(usize::from(at / 2) & 511).read()
}

/// Fills a transmit buffer byte by byte.
struct Fill {
    at: u16,
    n: u16,
    low: u8,
}

impl Fill {
    fn new(at: u16) -> Self {
        Self { at, n: 0, low: 0 }
    }
    #[inline(never)]
    fn put(&mut self, b: u8) {
        if self.n.is_multiple_of(2) {
            self.low = b;
        }
        let word = if self.n.is_multiple_of(2) {
            u16::from(b)
        } else {
            u16::from(b) << 8 | u16::from(self.low)
        };
        mem_write(self.at + (self.n & !1), word);
        self.n += 1;
    }
    /// The packet is whole: its length to endpoint `n`.
    fn done(self, n: usize) {
        mem_write(n as u16 * 8 + 2, self.n);
    }
}

/// A received packet's bytes; the length.
#[inline(never)]
fn read(n: usize, at: u16, out: &mut [u8; PACKET]) -> usize {
    let len = usize::from(mem_read(n as u16 * 8 + 6) & 0x3FF).min(PACKET);
    for (i, o) in out.iter_mut().enumerate().take(len) {
        let [lo, hi] = mem_read(at + (i as u16 & !1)).to_le_bytes();
        *o = if i.is_multiple_of(2) { lo } else { hi };
    }
    len
}

/// The registers, for [`Port`].
struct Regs;

impl UsbChip for Regs {
    fn flags(&mut self) -> BusFlags {
        let istr = pac::USB.istr();
        let s = istr.read();
        let (reset, suspend) = (s.reset(), s.susp());
        // Flags are cleared by writing 0; a 1 leaves them.
        if reset {
            istr.write_value(Istr(!(1 << 10)));
        }
        if suspend {
            istr.write_value(Istr(!(1 << 11)));
        }
        BusFlags {
            reset,
            suspend,
            traffic: s.ctr(),
        }
    }

    fn bus_reset(&mut self) {
        for (n, tx, rx) in [(0, TX0, RX0), (DATA, TX1, RX1), (NOTIFY, TX2, TX2)] {
            let at = n as u16 * 8;
            mem_write(at, tx);
            mem_write(at + 2, 0);
            mem_write(at + 4, rx);
            mem_write(at + 6, COUNT_64);
        }
        // Types: control, bulk, interrupt. The reset cleared the rest.
        for (n, kind) in [(0, 0x0200), (DATA, 0x0000), (NOTIFY, 0x0600)] {
            epr_write(n, kind | n as u32);
        }
        // No packet waits any more, so neither does its tick.
        STAMPED.store(false, Ordering::Relaxed);
        set(0, TX_STATE | RX_STATE, TX_NAK | RX_VALID);
        self.address(0);
    }

    #[inline(never)]
    fn endpoint0(&mut self, packet: &mut [u8; PACKET]) -> Endpoint0 {
        let e = epr(0);
        let sent = e & CTR_TX != 0;
        if sent {
            clear(0, CTR_TX);
        }
        let got = (e & CTR_RX != 0).then(|| {
            let n = read(0, RX0, packet);
            clear(0, CTR_RX);
            (e & SETUP != 0, n)
        });
        Endpoint0 { sent, got }
    }

    fn address(&mut self, a: u8) {
        pac::USB.daddr().write(|w| {
            w.set_ef(true);
            w.set_add(a);
        });
    }

    fn answer(&mut self, c: &mut Control, r: Reply) {
        let (mask, want) = match r {
            Reply::None => (RX_STATE, RX_VALID),
            Reply::Send => {
                let mut f = Fill::new(TX0);
                c.packet(|b| f.put(b));
                f.done(0);
                (TX_STATE | RX_STATE, TX_VALID | RX_VALID)
            }
            Reply::Stall => (TX_STATE | RX_STATE, TX_STALL | RX_STALL),
        };
        set(0, mask, want);
    }

    fn start_data(&mut self) {
        set(
            DATA,
            TX_STATE | RX_STATE | TX_TOGGLE | RX_TOGGLE,
            TX_NAK | RX_VALID,
        );
        set(NOTIFY, TX_STATE | TX_TOGGLE, TX_NAK);
    }

    fn end_data(&mut self, configured: bool) {
        if configured {
            clear(DATA, CTR_RX);
            STAMPED.store(false, Ordering::Relaxed);
            set(DATA, TX_STATE | RX_STATE, TX_NAK | RX_VALID);
        }
    }

    fn clear_halt(&mut self, endpoint: u8) {
        // Nothing is ever halted: only the data toggle starts again.
        let toggle = if endpoint & 0x80 != 0 {
            TX_TOGGLE
        } else {
            RX_TOGGLE
        };
        set(usize::from(endpoint & 3), toggle, 0);
    }

    fn take_data(&mut self, packet: &mut [u8; PACKET]) -> Option<(usize, u32)> {
        if epr(DATA) & CTR_RX == 0 {
            return None;
        }
        let len = read(DATA, RX1, packet);
        let tick = if STAMPED.load(Ordering::Relaxed) {
            ARRIVED.load(Ordering::Relaxed)
        } else {
            now()
        };
        clear(DATA, CTR_RX);
        STAMPED.store(false, Ordering::Relaxed);
        Some((len, tick))
    }

    #[inline(never)]
    fn receive_data(&mut self) {
        set(DATA, RX_STATE, RX_VALID);
    }

    fn data_sent(&mut self) -> bool {
        let sent = epr(DATA) & CTR_TX != 0;
        if sent {
            clear(DATA, CTR_TX);
        }
        sent
    }

    fn send_data(&mut self, p: &[u8]) {
        let mut f = Fill::new(TX1);
        for b in p {
            f.put(*b);
        }
        f.done(DATA);
        set(DATA, TX_STATE, TX_VALID);
    }

    fn bootloader(&mut self) {
        crate::chip::reboot_to_bootloader()
    }
}

/// No bus to share.
#[cfg(accelerometer)]
pub const BIT_RATE: u32 = 0;

/// The link.
pub struct Link {
    port: Port<{ cobs::max_frame_len(MIN_LINK_MESSAGE) }>,
    decoder: Decoder<{ cobs::decoder_capacity(MESSAGE) }>,
    bad: u32,
}

impl Link {
    /// The link's state; the bus sees nothing before [`Link::start`].
    pub fn new(_uid: &[u8; 12], serial: &DeviceId) -> Self {
        Self {
            port: Port::new(*serial),
            decoder: Decoder::new(MESSAGE),
            bad: 0,
        }
    }

    /// The CAN transceiver off, the USB block on, the pull-up on.
    pub fn start(&mut self) {
        crate::chip::hold(crate::board::LINK_HOLD);
        // PA11 and PA12 on the package's PA9 and PA10 pins.
        pac::SYSCFG.cfgr1().modify(|w| w.set_pa11_pa12_rmp(true));
        let u = pac::USB;
        // Out of power-down, then out of reset (tSTARTUP 1 us).
        u.cntr().write(|w| w.set_fres(true));
        wait_us(DETACH_US);
        u.cntr().write(|_| {});
        u.istr().write_value(Istr(0));
        u.btable().write(|_| {});
        u.bcdr().write(|w| w.set_dppu(true));
        // SAFETY: the handler shares only atomics with the loop, and writes
        // CNTR, which the loop then only writes whole.
        #[allow(unsafe_code)]
        unsafe {
            cortex_m::peripheral::NVIC::unmask(pac::Interrupt::USB);
        }
    }

    /// Serve the bus and, with `room` for a reply, the data; a message goes
    /// to `handle` with its arrival tick. `true`: the session ended.
    pub fn receive(
        &mut self,
        _host_active: bool,
        room: bool,
        mut handle: impl FnMut(&[u8], u32),
    ) -> bool {
        let Self { port, decoder, bad } = self;
        let ended = port.receive(&mut Regs, room, |b, tick| match decoder.push(b) {
            Some(Ok(m)) => {
                handle(m, tick);
                true
            }
            Some(Err(_)) => {
                *bad = bad.wrapping_add(1);
                false
            }
            None => false,
        });
        if ended {
            decoder.reset();
        }
        // Note the next arrival.
        pac::USB.cntr().write(|w| w.set_ctrm(true));
        ended
    }

    /// Hand the next packet to the hardware.
    #[inline(never)]
    pub fn transmit(&mut self, q: &mut TxQueue) {
        self.port.transmit(&mut Regs, |f| {
            let n = cobs::encode(q.front()?, f).ok();
            q.pop();
            n
        });
    }

    /// The link's part of `kiseki/link/stats`.
    pub fn counters(&self) -> LinkStats {
        LinkStats {
            frames_dropped: self.bad,
            ..Default::default()
        }
    }
}
