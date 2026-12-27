// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! A USB full-speed CDC-ACM device without the hardware: the control pipe
//! ([`Control`]), the packets of one outgoing frame ([`TxFrame`]) and the
//! port made of them ([`Port`]), for a firmware that drives the USB block by
//! registers ([`UsbChip`]; the others use embassy-usb).
//!
//! On the bus it looks like the other Kiseki devices: the same ids, strings
//! and serial number (`docs/protocol.md`), one serial port, endpoint 1 for
//! the data and endpoint 2 for notifications, which are never sent.
//!
//! A SETUP packet goes to [`Control::setup`], the data of an OUT transfer to
//! [`Control::out`], and after an IN packet left [`Control::sent`]; each
//! answers with the [`Reply`] to give endpoint 0. What concerns the rest of
//! the device is collected in [`Control::take_events`].

use crate::boot::TouchDetector;
use kiseki_proto::DeviceId;

/// Packet size of every endpoint but the notification one.
pub const PACKET: usize = 64;
/// The data endpoint (bulk IN and OUT).
pub const EP_DATA: u8 = 1;
/// The notification endpoint (interrupt IN).
pub const EP_NOTIFY: u8 = 2;
/// Packet size of the notification endpoint.
pub const NOTIFY_PACKET: usize = 8;

/// Class EF/02/01 (interface association), 1209:0001 (pid.codes' test id, as
/// the other images), strings 1 to 3.
const DEVICE: [u8; 18] = [
    18, 1, 0x00, 0x02, 0xEF, 2, 1, 64, 0x09, 0x12, 0x01, 0x00, 0x10, 0x00, 1, 2, 3, 1,
];
/// Bus powered, 100 mA. The ACM capabilities are line coding and control
/// line state only (no break).
const CONFIGURATION: [u8; 75] = [
    9, 2, 75, 0, 2, 1, 0, 0x80, 50, // configuration
    8, 11, 0, 2, 2, 2, 0, 0, // interface association
    9, 4, 0, 0, 1, 2, 2, 0, 0, // interface 0: communication
    5, 0x24, 0, 0x10, 0x01, // header, CDC 1.10
    5, 0x24, 1, 0, 1, // call management: none, data interface 1
    4, 0x24, 2, 2, // ACM
    5, 0x24, 6, 0, 1, // union
    7, 5, 0x82, 3, 8, 0, 255, // notification endpoint
    9, 4, 1, 0, 2, 10, 0, 0, 0, // interface 1: data
    7, 5, 0x81, 2, 64, 0, 0, // bulk IN
    7, 5, 0x01, 2, 64, 0, 0, // bulk OUT
];
const LANGUAGES: [u8; 4] = [4, 3, 0x09, 0x04];
const MANUFACTURER: &str = "Kiseki";
const PRODUCT: &str = "Kiseki device";

/// What endpoint 0 does next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub enum Reply {
    /// Nothing to send; receive the next packet.
    None,
    /// Send the packet [`Control::packet`] fills (it may be empty).
    Send,
    /// Refuse the request (STALL both directions; the next SETUP clears it).
    Stall,
}

/// What happened on the control pipe since the last
/// [`Control::take_events`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Events {
    /// The host session ended (reset, suspend, configuration, DTR change):
    /// run the host-loss path and drop what is queued.
    pub ended: bool,
    /// The device was configured: start the data endpoints.
    pub start: bool,
    /// The endpoint address whose halt was cleared: its data toggle starts
    /// at DATA0 again.
    pub clear_halt: Option<u8>,
    /// The host asked for the bootloader (1200-baud touch).
    pub bootloader: bool,
}

/// The data of an IN transfer.
#[derive(Debug, Clone, Copy)]
enum Source {
    Bytes(&'static [u8]),
    /// A string descriptor by index.
    Text(u8),
    /// The line coding.
    Coding,
    /// One value, low byte first.
    Value(u8),
}

/// The control pipe.
#[derive(Debug)]
pub struct Control {
    serial: DeviceId,
    source: Source,
    pos: u16,
    len: u16,
    /// A transfer shorter than asked for that ends on a full packet needs
    /// an empty one.
    zero: bool,
    /// The status stage of SET_ADDRESS is on its way: the address to take
    /// once it left.
    address: Option<u8>,
    configured: bool,
    /// `SET_LINE_CODING`'s data is awaited.
    coding_due: bool,
    coding: [u8; 7],
    dtr: bool,
    suspended: bool,
    touch: TouchDetector,
    events: Events,
}

impl Control {
    /// Before the first bus reset. `serial`: the device id.
    pub const fn new(serial: DeviceId) -> Self {
        Self {
            serial,
            source: Source::Value(0),
            pos: 0,
            len: 0,
            zero: false,
            address: None,
            configured: false,
            coding_due: false,
            // 115200 8N1.
            coding: [0x00, 0xC2, 0x01, 0x00, 0, 0, 8],
            dtr: false,
            suspended: false,
            touch: TouchDetector::new(),
            events: Events {
                ended: false,
                start: false,
                clear_halt: None,
                bootloader: false,
            },
        }
    }

    /// Whether the data endpoints run.
    pub fn configured(&self) -> bool {
        self.configured
    }

    /// Whether a host has the port open and the bus is awake.
    pub fn open(&self) -> bool {
        self.configured && self.dtr && !self.suspended
    }

    /// What happened since the last call.
    pub fn take_events(&mut self) -> Events {
        core::mem::take(&mut self.events)
    }

    /// Bus reset: unconfigured, port closed (never a bootloader request).
    pub fn reset(&mut self) {
        self.idle();
        self.address = None;
        self.configured = false;
        self.dtr = false;
        self.suspended = false;
        self.touch.reset();
        self.events = Events {
            ended: true,
            ..Events::default()
        };
    }

    /// The bus has been idle for 3 ms: with no VBUS sensing this is also
    /// how a pulled cable looks. Ends the session once per suspend.
    pub fn suspend(&mut self) {
        if !self.suspended {
            self.suspended = true;
            self.events.ended = true;
        }
    }

    /// Traffic again. The ended session stays ended.
    pub fn resume(&mut self) {
        self.suspended = false;
    }

    /// No transfer in progress.
    fn idle(&mut self) {
        self.pos = 0;
        self.len = 0;
        self.zero = false;
        self.coding_due = false;
    }

    /// An IN transfer of `source`, cut to what the host asked for.
    fn send(&mut self, source: Source, want: u16) -> Reply {
        let have = match source {
            Source::Bytes(b) => b.len() as u16,
            Source::Text(i) => (self.text(i).len() as u16).wrapping_mul(2).wrapping_add(2),
            Source::Coding => 7,
            Source::Value(_) => 2,
        };
        self.source = source;
        self.pos = 0;
        self.len = have.min(want);
        self.zero = have < want && have.is_multiple_of(PACKET as u16);
        Reply::Send
    }

    /// The empty packet that ends a request without IN data.
    fn done(&mut self) -> Reply {
        self.idle();
        Reply::Send
    }

    fn text(&self, i: u8) -> &str {
        match i {
            1 => MANUFACTURER,
            2 => PRODUCT,
            _ => self.serial.as_str(),
        }
    }

    fn byte(&self, i: u16) -> u8 {
        let i = usize::from(i);
        let b = match self.source {
            Source::Bytes(b) => b.get(i),
            Source::Coding => self.coding.get(i),
            Source::Value(v) => return if i == 0 { v } else { 0 },
            Source::Text(t) => {
                let s = self.text(t).as_bytes();
                return match i {
                    0 => (s.len() as u8).wrapping_mul(2).wrapping_add(2),
                    1 => 3,
                    // ASCII as UTF-16LE.
                    _ if i.is_multiple_of(2) => {
                        s.get((i / 2).wrapping_sub(1)).copied().unwrap_or(0)
                    }
                    _ => 0,
                };
            }
        };
        b.copied().unwrap_or(0)
    }

    /// The next packet of the transfer, a byte at a time; the length.
    pub fn packet(&mut self, mut put: impl FnMut(u8)) -> usize {
        let n = self.len.saturating_sub(self.pos).min(PACKET as u16);
        for i in self.pos..self.pos.saturating_add(n) {
            put(self.byte(i));
        }
        self.pos = self.pos.saturating_add(n);
        if n == 0 {
            self.zero = false;
        }
        usize::from(n)
    }

    /// An IN packet left. The address to answer at from now on, if it was
    /// the status stage of SET_ADDRESS.
    pub fn sent(&mut self) -> (Reply, Option<u8>) {
        let more = self.pos < self.len || self.zero;
        let r = if more { Reply::Send } else { Reply::None };
        (r, self.address.take())
    }

    /// A SETUP packet; whatever transfer was in progress is over.
    pub fn setup(&mut self, p: [u8; 8]) -> Reply {
        let [kind, request, v0, v1, i0, _, l0, l1] = p;
        let want = u16::from_le_bytes([l0, l1]);
        self.idle();
        self.address = None;
        match (kind, request) {
            // GET_DESCRIPTOR
            (0x80, 6) => match (v1, v0) {
                (1, _) => self.send(Source::Bytes(&DEVICE), want),
                (2, 0) => self.send(Source::Bytes(&CONFIGURATION), want),
                (3, 0) => self.send(Source::Bytes(&LANGUAGES), want),
                (3, 1..=3) => self.send(Source::Text(v0), want),
                _ => Reply::Stall,
            },
            // SET_ADDRESS, in force after its status stage
            (0x00, 5) => {
                self.address = Some(v0 & 0x7F);
                self.done()
            }
            // SET_CONFIGURATION
            (0x00, 9) if v0 <= 1 => {
                self.configured = v0 == 1;
                self.events.start = self.configured;
                self.dtr = false;
                self.touch.reset();
                self.events.ended = true;
                self.done()
            }
            // GET_CONFIGURATION, GET_INTERFACE
            (0x80, 8) => self.send(Source::Value(self.configured.into()), want.min(1)),
            (0x81, 10) => self.send(Source::Value(0), want.min(1)),
            // GET_STATUS: bus powered, no endpoint is ever halted
            (0x80..=0x82, 0) => self.send(Source::Value(0), want),
            // SET_INTERFACE: the only setting there is
            (0x01, 11) if v0 == 0 => self.done(),
            // CLEAR_FEATURE(ENDPOINT_HALT)
            (0x02, 1) if v0 == 0 => {
                self.events.clear_halt = Some(i0);
                self.done()
            }
            // SET_LINE_CODING, GET_LINE_CODING, SET_CONTROL_LINE_STATE
            (0x21, 0x20) if want == 7 => {
                self.coding_due = true;
                Reply::None
            }
            (0xA1, 0x21) => self.send(Source::Coding, want),
            (0x21, 0x22) => {
                self.line(v0 & 1 != 0);
                self.done()
            }
            _ => Reply::Stall,
        }
    }

    /// The data of an OUT transfer, or the empty packet that ends an IN
    /// one.
    pub fn out(&mut self, data: &[u8]) -> Reply {
        if !core::mem::take(&mut self.coding_due) {
            return Reply::None;
        }
        let Ok(coding) = <[u8; 7]>::try_from(data) else {
            return Reply::Stall;
        };
        self.coding = coding;
        self.line(self.dtr);
        self.done()
    }

    fn line(&mut self, dtr: bool) {
        self.dtr = dtr;
        let [a, b, c, d, ..] = self.coding;
        let ev = self.touch.update(u32::from_le_bytes([a, b, c, d]), dtr);
        self.events.ended |= ev.session_changed;
        self.events.bootloader |= ev.bootloader_request;
    }
}

/// One frame going out as full packets and a short, possibly empty, last
/// one, so the host hands the bytes up at once.
#[derive(Debug)]
pub struct TxFrame<const N: usize> {
    buf: [u8; N],
    len: usize,
    pos: usize,
    active: bool,
}

impl<const N: usize> Default for TxFrame<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> TxFrame<N> {
    /// No frame.
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
            pos: 0,
            active: false,
        }
    }

    /// Whether every packet of the last frame was handed out.
    pub fn is_free(&self) -> bool {
        !self.active
    }

    /// Drop the frame (its session ended).
    pub fn clear(&mut self) {
        self.active = false;
    }

    /// Load a frame: `f` writes it and returns its length (`None`: no
    /// frame after all).
    pub fn load(&mut self, f: impl FnOnce(&mut [u8]) -> Option<usize>) {
        if let Some(n) = f(&mut self.buf) {
            self.len = n.min(N);
            self.pos = 0;
            self.active = true;
        }
    }

    /// The next packet, once the one before has left.
    pub fn next_packet(&mut self) -> Option<&[u8]> {
        if !self.active {
            return None;
        }
        let from = self.pos;
        let to = self.len.min(from.saturating_add(PACKET));
        self.pos = to;
        // A short packet ends the transfer.
        self.active = to.saturating_sub(from) == PACKET;
        self.buf.get(from..to)
    }
}

/// What the bus did since the last look.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BusFlags {
    /// A bus reset.
    pub reset: bool,
    /// The bus went idle.
    pub suspend: bool,
    /// A packet passed on some endpoint.
    pub traffic: bool,
}

/// What endpoint 0 did since the last look.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Endpoint0 {
    /// An IN packet left.
    pub sent: bool,
    /// A packet came: whether it is a SETUP, and its length.
    pub got: Option<(bool, usize)>,
}

/// The USB block, for [`Port`].
pub trait UsbChip {
    /// Read and clear the bus's flags.
    fn flags(&mut self) -> BusFlags;
    /// After a bus reset: address 0, endpoint 0 waiting for a SETUP, the
    /// other endpoints off with nothing pending.
    fn bus_reset(&mut self);
    /// Read and clear endpoint 0's flags, and copy its packet.
    fn endpoint0(&mut self, packet: &mut [u8; PACKET]) -> Endpoint0;
    /// Answer at this address from now on.
    fn address(&mut self, a: u8);
    /// Give endpoint 0 its answer, unless another packet came for it
    /// meanwhile.
    fn answer(&mut self, c: &mut Control, r: Reply);
    /// The device was configured: both data directions start at DATA0.
    fn start_data(&mut self);
    /// The session ended: take back the packet the host has not fetched and
    /// drop the one not read; receive again if `configured`.
    fn end_data(&mut self, configured: bool);
    /// The endpoint's next packet is DATA0.
    fn clear_halt(&mut self, endpoint: u8);
    /// The data packet that came: its length and arrival tick. The next one
    /// is held off until [`UsbChip::receive_data`].
    fn take_data(&mut self, packet: &mut [u8; PACKET]) -> Option<(usize, u32)>;
    /// Take the next data packet.
    fn receive_data(&mut self);
    /// Whether the data packet left (asked once).
    fn data_sent(&mut self) -> bool;
    /// Send a data packet.
    fn send_data(&mut self, p: &[u8]);
    /// Reset into the bootloader.
    fn bootloader(&mut self);
}

/// The serial port on a [`UsbChip`], polled from one loop. `N`: the longest
/// outgoing frame.
#[derive(Debug)]
pub struct Port<const N: usize> {
    control: Control,
    packet: [u8; PACKET],
    len: usize,
    pos: usize,
    tick: u32,
    frame: TxFrame<N>,
    /// A data packet waits for the host to take it.
    sending: bool,
}

impl<const N: usize> Port<N> {
    /// Before the first bus reset. `serial`: the device id.
    pub const fn new(serial: DeviceId) -> Self {
        Self {
            control: Control::new(serial),
            packet: [0; PACKET],
            len: 0,
            pos: 0,
            tick: 0,
            frame: TxFrame::new(),
            sending: false,
        }
    }

    /// One pass. The bus and endpoint 0 are served in every one: with the
    /// transmit queue full, they are the only way a host that is gone, or
    /// comes back, can end the session and so free the queue. Only the data
    /// waits for `room` for a reply: its bytes go to `byte` with their
    /// packet's arrival tick until that returns `true` (a message was
    /// handled). `true`: the session ended; the caller drops its queue.
    pub fn receive<C: UsbChip>(
        &mut self,
        chip: &mut C,
        room: bool,
        mut byte: impl FnMut(u8, u32) -> bool,
    ) -> bool {
        if self.serve(chip) {
            return true;
        }
        if !room {
            return false;
        }
        if self.len == 0
            && let Some((len, tick)) = chip.take_data(&mut self.packet)
        {
            (self.len, self.pos, self.tick) = (len, 0, tick);
            if len == 0 {
                chip.receive_data();
            }
        }
        while let Some(b) = self.packet.get(self.pos..self.len).and_then(|p| p.first()) {
            self.pos = self.pos.saturating_add(1);
            if self.pos >= self.len {
                self.len = 0;
                chip.receive_data();
            }
            if byte(*b, self.tick) {
                break;
            }
        }
        false
    }

    /// The bus and endpoint 0. `true`: the session ended.
    #[inline(never)]
    fn serve<C: UsbChip>(&mut self, chip: &mut C) -> bool {
        let f = chip.flags();
        if f.reset {
            chip.bus_reset();
            self.control.reset();
        }
        if f.suspend {
            self.control.suspend();
        }
        let mut b = [0; PACKET];
        let e = chip.endpoint0(&mut b);
        // A packet that came after the flags were read counts as well.
        if f.traffic || e != Endpoint0::default() {
            self.control.resume();
        }
        if e.sent {
            let (r, address) = self.control.sent();
            if let Some(a) = address {
                chip.address(a);
            }
            // A packet from the host ends the transfer.
            if r == Reply::Send && e.got.is_none() {
                chip.answer(&mut self.control, r);
            }
        }
        if let Some((setup, n)) = e.got {
            let r = match b.first_chunk::<8>() {
                Some(s) if setup => self.control.setup(*s),
                _ => self.control.out(b.get(..n).unwrap_or(&[])),
            };
            chip.answer(&mut self.control, r);
        }
        let ev = self.control.take_events();
        if ev.bootloader {
            chip.bootloader();
        }
        if ev.ended {
            // What the host had not taken belongs to the old session.
            self.frame.clear();
            self.sending = false;
            self.len = 0;
            chip.end_data(self.control.configured());
        }
        if ev.start {
            chip.start_data();
        }
        if let Some(e) = ev.clear_halt {
            chip.clear_halt(e);
        }
        ev.ended
    }

    /// Hand the next packet to the hardware; `next` writes the next frame
    /// and returns its length (`None`: there is none).
    pub fn transmit<C: UsbChip>(
        &mut self,
        chip: &mut C,
        next: impl FnOnce(&mut [u8]) -> Option<usize>,
    ) {
        if chip.data_sent() {
            self.sending = false;
        }
        if self.sending || !self.control.open() {
            return;
        }
        if self.frame.is_free() {
            self.frame.load(next);
        }
        if let Some(p) = self.frame.next_packet() {
            chip.send_data(p);
            self.sending = true;
        }
    }
}

#[cfg(test)]
#[path = "usb_cdc_tests.rs"]
mod tests;
