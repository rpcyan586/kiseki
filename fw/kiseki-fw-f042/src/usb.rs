// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The USB link: the full-speed device block by registers under
//! [`Control`], polled from the loop. The hardware answers NAK until the
//! loop comes round, so nothing is lost while the eddy probe is read.
//!
//! The interrupt only notes when a data packet arrived, for the clock
//! answer; the loop unmasks it again.

use crate::chip::{now, wait_us};
use crate::outbox::TxQueue;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use kiseki_fw_support::usb_cdc::{Control, EP_DATA, EP_NOTIFY, PACKET, Reply, TxFrame};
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

/// Bring the toggled bits in `mask` to `want`.
#[inline(never)]
fn set(n: usize, mask: u32, want: u32) {
    let e = epr(n);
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
    /// Hand the packet to endpoint `n`.
    fn send(self, n: usize) {
        mem_write(n as u16 * 8 + 2, self.n);
        set(n, TX_STATE, TX_VALID);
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

/// The link.
pub struct Link {
    control: Control,
    decoder: Decoder<{ cobs::decoder_capacity(MESSAGE) }>,
    packet: [u8; PACKET],
    len: usize,
    pos: usize,
    tick: u32,
    frame: TxFrame<{ cobs::max_frame_len(MIN_LINK_MESSAGE) }>,
    /// A data packet waits for the host to take it.
    sending: bool,
    bad: u32,
}

impl Link {
    /// The link's state; the bus sees nothing before [`Link::start`].
    pub fn new(_uid: &[u8; 12], serial: &DeviceId) -> Self {
        Self {
            control: Control::new(*serial),
            decoder: Decoder::new(MESSAGE),
            packet: [0; PACKET],
            len: 0,
            pos: 0,
            tick: 0,
            frame: TxFrame::new(),
            sending: false,
            bad: 0,
        }
    }

    /// The CAN transceiver off, the USB block on, the pull-up on.
    pub fn start(&mut self) {
        crate::chip::output(pac::GPIOA, 1, false);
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
        set(0, TX_STATE | RX_STATE, TX_NAK | RX_VALID);
        pac::USB.daddr().write(|w| w.set_ef(true));
        self.control.reset();
    }

    fn reply(&mut self, r: Reply) {
        match r {
            Reply::None => {}
            Reply::Send => {
                let mut f = Fill::new(TX0);
                self.control.packet(|b| f.put(b));
                f.send(0);
            }
            Reply::Stall => return set(0, TX_STATE | RX_STATE, TX_STALL | RX_STALL),
        }
        set(0, RX_STATE, RX_VALID);
    }

    #[inline(never)]
    fn control_pipe(&mut self) {
        let e = epr(0);
        if e & CTR_TX != 0 {
            clear(0, CTR_TX);
            let (r, address) = self.control.sent();
            if let Some(a) = address {
                pac::USB.daddr().write(|w| {
                    w.set_ef(true);
                    w.set_add(a);
                });
            }
            if r == Reply::Send {
                self.reply(r);
            }
        }
        if e & CTR_RX != 0 {
            let mut b = [0; PACKET];
            let n = read(0, RX0, &mut b);
            clear(0, CTR_RX);
            let r = match b.first_chunk::<8>() {
                Some(s) if e & SETUP != 0 => self.control.setup(*s),
                _ => self.control.out(b.get(..n).unwrap_or(&[])),
            };
            self.reply(r);
        }
    }

    /// Start (or restart after a cleared halt) the endpoints in `both`:
    /// first packet DATA0.
    fn start_endpoints(&mut self) {
        set(
            DATA,
            TX_STATE | RX_STATE | TX_TOGGLE | RX_TOGGLE,
            TX_NAK | RX_VALID,
        );
        set(NOTIFY, TX_STATE | TX_TOGGLE, TX_NAK);
    }

    /// Serve the bus; a message goes to `handle` with its arrival tick.
    /// `true`: the session ended.
    pub fn receive(&mut self, _host_active: bool, mut handle: impl FnMut(&[u8], u32)) -> bool {
        let u = pac::USB;
        let s = u.istr().read();
        // Flags are cleared by writing 0; a 1 leaves them.
        if s.reset() {
            u.istr().write_value(Istr(!(1 << 10)));
            self.bus_reset();
        }
        if s.susp() {
            u.istr().write_value(Istr(!(1 << 11)));
            self.control.suspend();
        }
        if s.ctr() {
            self.control.resume();
        }
        self.control_pipe();
        let ev = self.control.take_events();
        if ev.bootloader {
            crate::chip::reboot_to_bootloader();
        }
        if ev.ended {
            self.decoder.reset();
            self.frame.clear();
            // What the host had not taken belongs to the old session.
            set(DATA, TX_STATE, TX_NAK);
            self.sending = false;
            if self.len != 0 && self.control.configured() {
                set(DATA, RX_STATE, RX_VALID);
            }
            self.len = 0;
        }
        if ev.start {
            self.start_endpoints();
        }
        if let Some(e) = ev.clear_halt {
            // Nothing is ever halted: only the data toggle starts again.
            let toggle = if e & 0x80 != 0 { TX_TOGGLE } else { RX_TOGGLE };
            set(usize::from(e & 3), toggle, 0);
        }
        if self.len == 0 && epr(DATA) & CTR_RX != 0 {
            self.len = read(DATA, RX1, &mut self.packet);
            self.pos = 0;
            self.tick = if STAMPED.load(Ordering::Relaxed) {
                ARRIVED.load(Ordering::Relaxed)
            } else {
                now()
            };
            clear(DATA, CTR_RX);
            STAMPED.store(false, Ordering::Relaxed);
            if self.len == 0 {
                set(DATA, RX_STATE, RX_VALID);
            }
        }
        while let Some(b) = self.packet.get(self.pos..self.len).and_then(|p| p.first()) {
            self.pos += 1;
            if self.pos >= self.len {
                self.len = 0;
            }
            let whole = self.len == 0;
            if whole {
                set(DATA, RX_STATE, RX_VALID);
            }
            match self.decoder.push(*b) {
                Some(Ok(m)) => {
                    handle(m, self.tick);
                    break;
                }
                Some(Err(_)) => self.bad = self.bad.wrapping_add(1),
                None => {}
            }
        }
        // Note the next arrival.
        u.cntr().write(|w| w.set_ctrm(true));
        ev.ended
    }

    /// Hand the next packet to the hardware.
    #[inline(never)]
    pub fn transmit(&mut self, q: &mut TxQueue) {
        if epr(DATA) & CTR_TX != 0 {
            clear(DATA, CTR_TX);
            self.sending = false;
        }
        if self.sending || !self.control.open() {
            return;
        }
        if self.frame.is_free()
            && let Some(m) = q.front()
        {
            self.frame.load(|f| cobs::encode(m, f).ok());
            q.pop();
        }
        if let Some(p) = self.frame.next_packet() {
            let mut f = Fill::new(TX1);
            for b in p {
                f.put(*b);
            }
            f.send(DATA);
            self.sending = true;
        }
    }

    /// The link's part of `kiseki/link/stats`.
    pub fn counters(&self) -> LinkStats {
        LinkStats {
            frames_dropped: self.bad,
            ..Default::default()
        }
    }
}
