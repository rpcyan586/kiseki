// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
//! The CAN link: bxCAN by registers under [`CanPort`].
//!
//! The receive interrupt moves frames from both FIFOs into a ring with the
//! tick they were read at, since the loop can be busy with the eddy probe
//! for more than a FIFO's worth of frames. One transmit mailbox is used, as
//! the port hands out one frame at a time.

use crate::chip::{TICKS_PER_US, now, within};
use crate::outbox::TxQueue;
use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use kiseki_fw_core::can_port::{CanPort, PortRx, Queued, TX_TIMEOUT_US};
use kiseki_fw_core::sensor_codec::identity_reply;
use kiseki_fw_support::can_timing::{BitTiming, nominal_bxcan};
use kiseki_fw_support::entropy::Entropy;
use kiseki_link::can::CanFrame;
use kiseki_proto::{DeviceId, Identity, LinkStats, MIN_LINK_MESSAGE, identity};
use pac::can::regs;
use pac::interrupt;
use stm32_metapac as pac;

const TIMING: BitTiming = match nominal_bxcan(crate::chip::TICK_HZ, crate::board::CAN_BITRATE) {
    Ok(t) => t,
    Err(_) => panic!("no CAN timing"),
};

/// Frames between the interrupt and the loop: at 1 Mbit/s with full frames
/// only, 3.6 ms of traffic. A poll of a healthy eddy probe holds the loop
/// for 1.4 ms at most; one on a failing bus, or a configuration, can hold it
/// longer. The filters pass only this node's and discovery frames, and a
/// lost frame is counted ([`LOST`]).
const FRAMES: usize = 32;

/// The bit rate of the bus.
#[cfg(accelerometer)]
pub const BIT_RATE: u32 = crate::board::CAN_BITRATE;

/// One received frame.
struct Slot {
    /// Identifier (31:21) and length (3:0).
    head: AtomicU32,
    data: [AtomicU32; 2],
    tick: AtomicU32,
}

static RING: [Slot; FRAMES] = [const {
    Slot {
        head: AtomicU32::new(0),
        data: [AtomicU32::new(0), AtomicU32::new(0)],
        tick: AtomicU32::new(0),
    }
}; FRAMES];
/// Frames ever written (by the interrupt) and read (by the loop).
static WRITTEN: AtomicUsize = AtomicUsize::new(0);
static READ: AtomicUsize = AtomicUsize::new(0);
/// Frames lost in a FIFO or for want of a slot (written by the interrupt).
static LOST: AtomicU32 = AtomicU32::new(0);

fn count(c: &AtomicU32) {
    c.store(c.load(Ordering::Relaxed).wrapping_add(1), Ordering::Relaxed);
}

#[interrupt]
fn CEC_CAN() {
    let c = pac::CAN;
    let tick = now();
    for f in 0..2 {
        loop {
            let s = c.rfr(f).read();
            if s.fovr() {
                count(&LOST);
                c.rfr(f).write(|w| w.set_fovr(true));
            }
            if s.fmp() == 0 {
                break;
            }
            let m = c.rx(f);
            let w = WRITTEN.load(Ordering::Relaxed);
            if w.wrapping_sub(READ.load(Ordering::Acquire)) < FRAMES
                && let Some(slot) = RING.get(w % FRAMES)
            {
                let head = (m.rir().read().0 & 0xFFE0_0000) | (m.rdtr().read().0 & 0xF);
                slot.head.store(head, Ordering::Relaxed);
                let [lo, hi] = &slot.data;
                lo.store(m.rdlr().read().0, Ordering::Relaxed);
                hi.store(m.rdhr().read().0, Ordering::Relaxed);
                slot.tick.store(tick, Ordering::Relaxed);
                WRITTEN.store(w.wrapping_add(1), Ordering::Release);
            } else {
                count(&LOST);
            }
            c.rfr(f).write(|w| w.set_rfom(true));
            while c.rfr(f).read().rfom() {}
        }
    }
}

fn receive() -> Option<(CanFrame, u32)> {
    let r = READ.load(Ordering::Relaxed);
    if r == WRITTEN.load(Ordering::Acquire) {
        return None;
    }
    let slot = RING.get(r % FRAMES)?;
    let head = slot.head.load(Ordering::Relaxed);
    let mut data = [0; 8];
    for (d, w) in data.chunks_mut(4).zip(&slot.data) {
        d.copy_from_slice(&w.load(Ordering::Relaxed).to_le_bytes());
    }
    let tick = slot.tick.load(Ordering::Relaxed);
    READ.store(r.wrapping_add(1), Ordering::Release);
    let f = CanFrame {
        id: head >> 21,
        // Length codes above 8 mean 8.
        len: (head & 0xF).min(8) as u8,
        data,
    };
    Some((f, tick))
}

/// What [`CanPort::new`] takes. The nonce: the crystal's and the watchdog
/// oscillator's start-up times against the internal oscillator tell two
/// boards with one unique id apart.
#[inline(never)]
fn key_and_nonce(uid: &[u8; 12], id: &DeviceId) -> (u64, u32) {
    let mut noise = Entropy::new();
    noise.add(now());
    noise.add_bytes(uid);
    (identity::discovery_key(uid, id), noise.finish())
}

/// The link.
pub struct Link {
    port: CanPort,
    /// When the frame in the mailbox was put there.
    sending: Option<u32>,
    aborted: bool,
    bus_off: bool,
    lost: u32,
}

impl Link {
    /// The link's state; nothing is sent or taken before [`Link::start`].
    pub fn new(uid: &[u8; 12], id: &DeviceId) -> Self {
        let (key, nonce) = key_and_nonce(uid, id);
        Self {
            port: CanPort::new(key, nonce),
            sending: None,
            aborted: false,
            bus_off: false,
            lost: 0,
        }
    }

    /// Who the node is, for discovery.
    #[inline(never)]
    pub fn set_identity(&mut self, id: &Identity) {
        let mut b = [0; MIN_LINK_MESSAGE];
        let n = identity_reply(id, &mut b);
        self.port.set_identity(b.get(..n).unwrap_or(&[]));
    }

    /// The transceiver on, the controller on the bus, listening for the
    /// discovery id.
    pub fn start(&mut self) {
        // PA11 and PA12 on the package's PA9 and PA10 pins. The controller
        // sends recessive until it is on the bus, and the transceiver goes
        // on only once its TXD is driven so.
        pac::SYSCFG.cfgr1().modify(|w| w.set_pa11_pa12_rmp(true));
        crate::chip::alternate(pac::GPIOA, 11, 4);
        crate::chip::alternate(pac::GPIOA, 12, 4);
        crate::chip::hold(crate::board::LINK_HOLD);
        let c = pac::CAN;
        c.mcr().write(|w| w.set_inrq(true));
        let _ = within(1_000, || c.msr().read().inak());
        // Bus-off ends by itself; retransmission stays on.
        c.mcr().write(|w| {
            w.set_inrq(true);
            w.set_abom(true);
        });
        c.btr().write_value(regs::Btr(
            (TIMING.prescaler as u32 - 1)
                | (TIMING.seg1 as u32 - 1) << 16
                | (TIMING.seg2 as u32 - 1) << 20
                | (TIMING.sjw as u32 - 1) << 24,
        ));
        c.ier().write(|w| {
            w.set_fmpie(0, true);
            w.set_fmpie(1, true);
        });
        self.filters();
        c.mcr().modify(|w| w.set_inrq(false));
        // SAFETY: the handler shares only atomics with the loop.
        #[allow(unsafe_code)]
        unsafe {
            cortex_m::peripheral::NVIC::unmask(pac::Interrupt::CEC_CAN);
        }
    }

    /// One identifier-list bank per id: discovery to FIFO 1, the node's to
    /// FIFO 0, so that neither can fill the other's.
    #[inline(never)]
    fn filters(&self) {
        let c = pac::CAN;
        let ids = self.port.accept_ids();
        c.fmr().modify(|w| w.set_finit(true));
        c.fa1r().write(|_| {});
        c.fm1r().write_value(regs::Fm1r(3));
        c.fs1r().write_value(regs::Fs1r(3));
        c.ffa1r().write_value(regs::Ffa1r(1));
        let mut active = 0;
        for (i, id) in [Some(ids.discovery), ids.node].into_iter().enumerate() {
            if let Some(id) = id {
                c.fb(i).fr1().write_value(regs::Fr1(id << 21));
                c.fb(i).fr2().write_value(regs::Fr2(id << 21));
                active |= 1 << i;
            }
        }
        c.fa1r().write_value(regs::Fa1r(active));
        c.fmr().modify(|w| w.set_finit(false));
    }

    /// Out of line: a reset of the reassembly needs a frame the size of its
    /// buffer, which must not lie under the request handler.
    #[inline(never)]
    fn on_frame(&mut self, f: &CanFrame, host_active: bool) -> PortRx {
        let r = self.port.on_frame(f, host_active);
        if r.filters_changed {
            self.filters();
        }
        r
    }

    /// Take at most one frame, and none without `room` for a reply; a message it completes goes to `handle` with
    /// its arrival tick. `true`: the session ended.
    pub fn receive(
        &mut self,
        host_active: bool,
        room: bool,
        mut handle: impl FnMut(&[u8], u32),
    ) -> bool {
        let Some((f, tick)) = room.then(receive).flatten() else {
            return false;
        };
        let r = self.on_frame(&f, host_active);
        if let Some(m) = r.message.and_then(|n| self.port.message().get(..n)) {
            handle(m, tick);
        }
        r.forgotten
    }

    /// Move the transmit side: the mailbox, then the next frame, then the
    /// next datagram.
    #[inline(never)]
    pub fn transmit(&mut self, q: &mut TxQueue) {
        let c = pac::CAN;
        let lost = LOST.load(Ordering::Relaxed);
        self.port.note_rx_lost(lost.wrapping_sub(self.lost));
        self.lost = lost;
        let off = c.esr().read().boff();
        if off && !self.bus_off {
            self.port.note_bus_off();
        }
        self.bus_off = off;
        if let Some(since) = self.sending {
            let s = c.tsr().read();
            if s.tme(0) {
                if s.txok(0) {
                    self.port.tx_done();
                } else {
                    self.port.tx_failed();
                }
                self.sending = None;
            } else if !self.aborted
                && (self.port.in_flight_is_stale()
                    || now().wrapping_sub(since) > TX_TIMEOUT_US * TICKS_PER_US)
            {
                c.tsr().write(|w| w.set_abrq(0, true));
                self.aborted = true;
            }
        }
        if self.sending.is_some() {
            return;
        }
        if self.port.can_queue()
            && let Some(m) = q.front()
            && self.port.queue_message(m) != Queued::Busy
        {
            q.pop();
        }
        if let Some(f) = self.port.next_frame() {
            let mut words = [0u32; 2];
            for (w, b) in words.iter_mut().zip(f.data.chunks(4)) {
                *w = u32::from_le_bytes(b.try_into().unwrap_or_default());
            }
            let [lo, hi] = words;
            let m = c.tx(0);
            m.tdtr().write(|w| w.set_dlc(f.len));
            m.tdlr().write_value(regs::Tdlr(lo));
            m.tdhr().write_value(regs::Tdhr(hi));
            // The identifier and TXRQ.
            m.tir().write_value(regs::Tir(f.id << 21 | 1));
            self.sending = Some(now());
            self.aborted = false;
        }
    }

    /// The link's part of `kiseki/link/stats`.
    pub fn counters(&self) -> LinkStats {
        let c = self.port.counters();
        LinkStats {
            rx_overruns: c.rx_lost,
            frames_dropped: c.rx_gaps,
            ..Default::default()
        }
    }
}
