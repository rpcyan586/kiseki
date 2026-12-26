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
