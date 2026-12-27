// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
//! Host tests of the CDC-ACM control pipe and the frame packets.

#![allow(clippy::indexing_slicing, clippy::arithmetic_side_effects)]

extern crate std;

use super::*;
use std::vec::Vec;

fn dev() -> Control {
    Control::new(DeviceId::new("abc123").unwrap_or_default())
}

/// A whole IN transfer: its data and how many packets it took.
fn get(c: &mut Control, kind: u8, req: u8, value: u16, len: u16) -> Option<(Vec<u8>, usize)> {
    let [v0, v1] = value.to_le_bytes();
    let [l0, l1] = len.to_le_bytes();
    let mut r = c.setup([kind, req, v0, v1, 0, 0, l0, l1]);
    if r == Reply::Stall {
        return None;
    }
    let (mut all, mut packets) = (Vec::new(), 0);
    while r == Reply::Send {
        c.packet(|b| all.push(b));
        packets += 1;
        r = c.sent().0;
        assert!(packets < 10);
    }
    // The host's status packet.
    assert_eq!(c.out(&[]), Reply::None);
    Some((all, packets))
}

fn dtr(c: &mut Control, on: bool) -> Events {
    assert_eq!(c.setup([0x21, 0x22, on.into(), 0, 0, 0, 0, 0]), Reply::Send);
    assert_eq!(c.packet(|_| ()), 0);
    assert_eq!(c.sent(), (Reply::None, None));
    c.take_events()
}

fn baud(c: &mut Control, baud: u32) {
    assert_eq!(c.setup([0x21, 0x20, 0, 0, 0, 0, 7, 0]), Reply::None);
    let mut d = [0, 0, 0, 0, 0, 0, 8];
    d[..4].copy_from_slice(&baud.to_le_bytes());
    assert_eq!(c.out(&d), Reply::Send);
}

fn configure(c: &mut Control) {
    c.reset();
    assert_eq!(c.setup([0, 9, 1, 0, 0, 0, 0, 0]), Reply::Send);
    let e = c.take_events();
    assert!(e.start && e.ended && c.configured());
}

#[test]
fn descriptors_are_well_formed_and_cut_to_the_request() {
    let mut c = dev();
    let (d, _) = get(&mut c, 0x80, 6, 0x0100, 64).unwrap_or_default();
    assert_eq!((d.len(), d[0], d[1]), (18, 18, 1));
    assert_eq!(get(&mut c, 0x80, 6, 0x0100, 8).map(|x| x.0.len()), Some(8));
    let (d, packets) = get(&mut c, 0x80, 6, 0x0200, 255).unwrap_or_default();
    assert_eq!((d.len(), packets), (75, 2));
    assert_eq!(usize::from(u16::from_le_bytes([d[2], d[3]])), d.len());
    // The descriptors' lengths chain to the end; 2 interfaces, 3 endpoints.
    let (mut i, mut kinds) = (0, Vec::new());
    while i < d.len() {
        kinds.push(d[i + 1]);
        i += usize::from(d[i]);
    }
    assert_eq!(i, d.len());
    assert_eq!(kinds.iter().filter(|k| **k == 4).count(), 2);
    assert_eq!(kinds.iter().filter(|k| **k == 5).count(), 3);
    let (s, _) = get(&mut c, 0x80, 6, 0x0303, 255).unwrap_or_default();
    assert_eq!(s, b"\x0e\x03a\0b\0c\x001\x002\x003\0");
    // Other speed, a string that is not there: refused.
    assert_eq!(get(&mut c, 0x80, 6, 0x0600, 10), None);
    assert_eq!(get(&mut c, 0x80, 6, 0x0304, 255), None);
}

#[test]
fn a_transfer_ending_on_a_full_packet_gets_an_empty_one() {
    let mut c = Control::new(DeviceId::default());
    assert_eq!(c.send(Source::Bytes(&[7; 64]), 255), Reply::Send);
    assert_eq!(c.packet(|_| ()), 64);
    assert_eq!(c.sent().0, Reply::Send);
    assert_eq!(c.packet(|_| ()), 0);
    assert_eq!(c.sent().0, Reply::None);
    // Not when the host asked for exactly that much.
    assert_eq!(c.send(Source::Bytes(&[7; 64]), 64), Reply::Send);
    assert_eq!(c.packet(|_| ()), 64);
    assert_eq!(c.sent().0, Reply::None);
}

#[test]
fn the_address_is_taken_after_its_status_stage() {
    let mut c = dev();
    assert_eq!(c.setup([0, 5, 42, 0, 0, 0, 0, 0]), Reply::Send);
    assert_eq!(c.packet(|_| ()), 0);
    assert_eq!(c.sent(), (Reply::None, Some(42)));
    assert_eq!(c.sent(), (Reply::None, None));
}

#[test]
fn sessions_end_on_dtr_suspend_reset_and_configuration() {
    let mut c = dev();
    configure(&mut c);
    assert!(!c.open());
    assert!(dtr(&mut c, true).ended && c.open());
    // The same line state again ends nothing.
    assert_eq!(dtr(&mut c, true), Events::default());
    c.suspend();
    assert!(c.take_events().ended && !c.open());
    c.suspend();
    assert!(!c.take_events().ended, "once per suspend");
    c.resume();
    assert!(!c.take_events().ended && c.open());
    assert!(dtr(&mut c, false).ended && !c.open());
    dtr(&mut c, true);
    c.reset();
    assert!(c.take_events().ended && !c.configured() && !c.open());
}

#[test]
fn only_a_closed_port_at_1200_baud_asks_for_the_bootloader() {
    let mut c = dev();
    configure(&mut c);
    baud(&mut c, 1200);
    assert!(!dtr(&mut c, true).bootloader);
    assert!(dtr(&mut c, false).bootloader);
    // Not at another rate, and not by a reset.
    baud(&mut c, 115_200);
    dtr(&mut c, true);
    assert!(!dtr(&mut c, false).bootloader);
    baud(&mut c, 1200);
    dtr(&mut c, true);
    c.reset();
    assert!(!c.take_events().bootloader);
}

/// What a host's touch puts on the wire, to the request Katapult reads. The
/// image resets on the event at once: the status stage of the line state
/// request may be lost, which hosts tolerate on a device that goes away.
#[test]
fn a_touch_stores_katapults_request() {
    use core::sync::atomic::AtomicU32;
    let slot = [const { AtomicU32::new(0) }; 2];
    let mut c = dev();
    configure(&mut c);
    let mut pass = |e: Events| {
        if e.bootloader {
            crate::boot::store_katapult_request(&slot);
        }
        slot.each_ref()
            .map(|w| w.load(core::sync::atomic::Ordering::Relaxed))
    };
    // Open at the usual rate, change to 1200 while open, close.
    assert_eq!(pass(dtr(&mut c, true)), [0, 0]);
    baud(&mut c, 1200);
    assert_eq!(pass(c.take_events()), [0, 0]);
    let [lo, hi] = pass(dtr(&mut c, false));
    assert_eq!(
        u64::from(hi) << 32 | u64::from(lo),
        crate::boot::KATAPULT_REQUEST
    );
}

#[test]
fn a_setup_drops_the_transfer_before_it() {
    let mut c = dev();
    // SET_LINE_CODING whose data never came: a later OUT is not taken as it.
    assert_eq!(c.setup([0x21, 0x20, 0, 0, 0, 0, 7, 0]), Reply::None);
    let (d, _) = get(&mut c, 0xA1, 0x21, 0, 7).unwrap_or_default();
    assert_eq!(d, [0x00, 0xC2, 0x01, 0, 0, 0, 8]);
    assert_eq!(c.out(&[1; 7]), Reply::None);
    assert_eq!(get(&mut c, 0xA1, 0x21, 0, 7).map(|x| x.0), Some(d));
}

#[test]
fn any_setup_packet_gets_a_bounded_answer() {
    let mut c = dev();
    for kind in 0..=255 {
        for req in 0..=255 {
            let r = c.setup([kind, req, 3, 3, 1, 0, 255, 255]);
            let mut n = 0;
            let mut more = r == Reply::Send;
            while more {
                assert!(c.packet(|_| ()) <= PACKET);
                more = c.sent().0 == Reply::Send;
                n += 1;
                assert!(n < 4);
            }
            let _ = c.out(&[0; 9]);
        }
    }
}

#[test]
fn frames_end_with_a_short_packet() {
    for (len, want) in [(0, &[0][..]), (10, &[10]), (64, &[64, 0]), (70, &[64, 6])] {
        let mut f = TxFrame::<100>::new();
        f.load(|_| Some(len));
        let mut got = Vec::new();
        while let Some(p) = f.next_packet() {
            got.push(p.len());
        }
        assert_eq!(got, want);
        assert!(f.is_free());
    }
    let mut f = TxFrame::<100>::new();
    f.load(|_| Some(70));
    f.clear();
    assert!(f.next_packet().is_none());
}

/// The registers' behaviour that [`Port`] depends on: what comes from the
/// host waits, a bus reset takes everything back.
#[derive(Default)]
struct Chip {
    flags: BusFlags,
    ep0_sent: bool,
    ep0_got: Option<(bool, Vec<u8>)>,
    /// A SETUP that comes while the one before is answered.
    late: Option<Vec<u8>>,
    answers: Vec<Reply>,
    address: u8,
    data: Option<Vec<u8>>,
    receiving: bool,
    in_flight: Option<Vec<u8>>,
    left: bool,
    resets: u32,
}

impl UsbChip for Chip {
    fn flags(&mut self) -> BusFlags {
        core::mem::take(&mut self.flags)
    }
    fn bus_reset(&mut self) {
        self.resets += 1;
        self.address = 0;
        (self.in_flight, self.left) = (None, false);
        (self.data, self.receiving) = (None, false);
        (self.ep0_sent, self.ep0_got) = (false, None);
    }
    fn endpoint0(&mut self, packet: &mut [u8; PACKET]) -> Endpoint0 {
        let got = self.ep0_got.take().map(|(setup, p)| {
            packet[..p.len()].copy_from_slice(&p);
            (setup, p.len())
        });
        Endpoint0 {
            sent: core::mem::take(&mut self.ep0_sent),
            got,
        }
    }
    fn address(&mut self, a: u8) {
        self.address = a;
    }
    fn answer(&mut self, c: &mut Control, r: Reply) {
        if r == Reply::Send {
            c.packet(|_| ());
        }
        if let Some(p) = self.late.take() {
            self.ep0_got = Some((true, p));
            return;
        }
        self.answers.push(r);
    }
    fn start_data(&mut self) {
        self.receiving = true;
    }
    fn end_data(&mut self, configured: bool) {
        (self.in_flight, self.data) = (None, None);
        self.receiving = configured;
    }
    fn clear_halt(&mut self, _: u8) {}
    fn take_data(&mut self, packet: &mut [u8; PACKET]) -> Option<(usize, u32)> {
        let p = self.data.take()?;
        self.receiving = false;
        packet[..p.len()].copy_from_slice(&p);
        Some((p.len(), 7))
    }
    fn receive_data(&mut self) {
        self.receiving = true;
    }
    fn data_sent(&mut self) -> bool {
        core::mem::take(&mut self.left)
    }
    fn send_data(&mut self, p: &[u8]) {
        assert!(self.in_flight.is_none(), "overwritten");
        self.in_flight = Some(p.to_vec());
    }
    fn bootloader(&mut self) {
        panic!("not asked for");
    }
}

/// The firmware's loop around the port: a queue of 8, a byte is a request
/// and gets a reply.
struct Loop {
    port: Port<100>,
    chip: Chip,
    queue: Vec<u8>,
    ended: u32,
}

impl Loop {
    fn pass(&mut self) {
        let Self {
            port, chip, queue, ..
        } = self;
        let room = queue.len() < 8;
        let ended = port.receive(chip, room, |b, tick| {
            assert_eq!(tick, 7);
            queue.push(b);
            true
        });
        if ended {
            queue.clear();
            self.ended += 1;
        }
        port.transmit(chip, |f| {
            (!queue.is_empty()).then(|| {
                f[0] = queue.remove(0);
                1
            })
        });
    }
    fn setup(&mut self, p: [u8; 8]) {
        self.chip.flags.traffic = true;
        self.chip.ep0_got = Some((true, p.to_vec()));
        self.pass();
        self.chip.ep0_sent = true;
        self.pass();
    }
    /// Reset, address, configuration, port open.
    fn open(&mut self) {
        self.chip.flags.reset = true;
        self.pass();
        self.setup([0, 5, 9, 0, 0, 0, 0, 0]);
        assert_eq!(self.chip.address, 9);
        self.setup([0, 9, 1, 0, 0, 0, 0, 0]);
        self.setup([0x21, 0x22, 1, 0, 0, 0, 0, 0]);
        assert!(self.port.control.open() && self.chip.receiving);
    }
    /// The host stops reading: a packet in flight and the queue full.
    fn full() -> Self {
        let mut l = Loop {
            port: Port::new(DeviceId::default()),
            chip: Chip::default(),
            queue: Vec::new(),
            ended: 0,
        };
        l.open();
        l.queue = (0..9).collect();
        l.pass();
        assert_eq!(l.queue.len(), 8);
        assert_eq!(l.chip.in_flight.as_deref(), Some(&[0][..]));
        // A request that waits for room.
        l.chip.data = Some([42].to_vec());
        l.pass();
        assert!(l.chip.data.is_some() && l.queue.len() == 8);
        l.ended = 0;
        l
    }
    /// A request gets its answer, and nothing old goes out before it.
    fn works(&mut self) {
        assert!(self.queue.is_empty() && self.chip.in_flight.is_none());
        assert!(self.chip.receiving);
        self.chip.data = Some([55].to_vec());
        self.pass();
        assert_eq!(self.chip.in_flight.as_deref(), Some(&[55][..]));
    }
}

#[test]
fn a_bus_reset_is_served_with_the_queue_full() {
    let mut l = Loop::full();
    let resets = l.chip.resets;
    l.chip.flags.reset = true;
    l.pass();
    assert_eq!((l.chip.resets, l.ended), (resets + 1, 1));
    assert!(l.queue.is_empty());
    l.open();
    l.works();
}

#[test]
fn a_closed_port_and_a_suspend_free_a_full_queue() {
    let mut l = Loop::full();
    l.setup([0x21, 0x22, 0, 0, 0, 0, 0, 0]);
    assert_eq!(l.ended, 1);
    assert!(l.queue.is_empty());
    l.setup([0x21, 0x22, 1, 0, 0, 0, 0, 0]);
    l.works();

    let mut l = Loop::full();
    l.chip.flags.suspend = true;
    l.pass();
    assert_eq!(l.ended, 1);
    assert!(!l.port.control.open());
    l.chip.flags.traffic = true;
    l.pass();
    l.works();
}

#[test]
fn endpoint_0_answers_with_the_queue_full() {
    let mut l = Loop::full();
    l.chip.answers.clear();
    l.setup([0x80, 6, 0, 1, 0, 0, 18, 0]);
    assert_eq!(l.chip.answers, [Reply::Send]);
    assert_eq!((l.queue.len(), l.ended), (8, 0));
    // The host reads on: the waiting request is served after all.
    l.chip.in_flight = None;
    l.chip.left = true;
    l.pass();
    l.pass();
    assert!(l.chip.data.is_none());
    assert_eq!(l.queue.last(), Some(&42));
}

/// A host that abandons a transfer: the old answer never goes to the new
/// request.
#[test]
fn a_setup_during_an_answer_gets_its_own() {
    let mut l = Loop::full();
    l.chip.answers.clear();
    // While the descriptor's first packet is made ready.
    l.chip.late = Some([0x80, 0, 0, 0, 0, 0, 2, 0].to_vec());
    l.chip.ep0_got = Some((true, [0x80, 6, 0, 2, 0, 0, 255, 0].to_vec()));
    l.pass();
    assert!(l.chip.answers.is_empty());
    l.pass();
    assert_eq!(l.chip.answers, [Reply::Send]);
    // While its second packet is due: one answer, to the new request.
    l.chip.ep0_got = Some((true, [0x80, 6, 0, 2, 0, 0, 255, 0].to_vec()));
    l.pass();
    l.chip.answers.clear();
    l.chip.ep0_sent = true;
    l.chip.ep0_got = Some((true, [0xFF; 8].to_vec()));
    l.pass();
    assert_eq!(l.chip.answers, [Reply::Stall]);
}

/// A packet on endpoint 0 that the flags did not show yet wakes the port.
#[test]
fn a_packet_after_the_flags_were_read_ends_a_suspend() {
    let mut l = Loop::full();
    l.chip.flags.suspend = true;
    l.pass();
    l.chip.ep0_got = Some((true, [0x80, 0, 0, 0, 0, 0, 2, 0].to_vec()));
    l.pass();
    assert!(l.port.control.open());
}
