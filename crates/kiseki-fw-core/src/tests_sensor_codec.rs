// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The sensor-only device's codec against postcard, on every message of
//! `sensor_messages!`. The values come from each type's schema and from
//! random bodies, both read by postcard, so a new variant or a changed field
//! is among them without a change here.
extern crate std;
use super::*;
use crate::sensor_only::{SensorDevice, SensorHal, SensorIdentity};
use core::any::type_name;
use core::fmt::Debug;
use postcard_schema::Schema;
use postcard_schema::schema::{DataModelType as Ty, DataModelVariant as Variant, NamedType};
use serde::de::DeserializeOwned;
use std::vec::Vec;

/// What a developer is told when the two differ.
const EDIT: &str = "the hand-written codec differs from postcard: edit this type's \
                    Put or Take in crates/kiseki-fw-core/src/sensor_codec.rs";

// ------------------------------------------------- values from the schema

fn varint(v: u64) -> Vec<u8> {
    postcard::to_stdvec(&v).unwrap()
}

/// The values where a varint of `bits` gets longer, its ends, and one whose
/// bytes all differ.
fn unsigned(bits: u32) -> Vec<Vec<u8>> {
    let max = u64::MAX >> (64 - bits);
    let mut v: Vec<u64> = std::vec![0, 1, 2, max - 1, max, 0x1234_5678_9ABC_DEF1 & max];
    for k in (7..bits).step_by(7) {
        v.extend([(1 << k) - 1, 1 << k]);
    }
    v.into_iter().map(varint).collect()
}

/// Encodings of `t` in which every variant, both arms of every `Option` and
/// every edge value of every field come up, each field in turn while the
/// others take different ones.
fn cases(t: &NamedType) -> Vec<Vec<u8>> {
    let tagged = |tag: u64, rest: Vec<Vec<u8>>| {
        let tag = varint(tag);
        rest.into_iter()
            .map(move |r| [tag.clone(), r].concat())
            .collect::<Vec<_>>()
    };
    match t.ty {
        Ty::Bool => std::vec![std::vec![0], std::vec![1]],
        Ty::U8 => [0, 1, 2, 3, 0x7F, 0x80, 0xFF]
            .map(|b| std::vec![b])
            .to_vec(),
        Ty::U16 => unsigned(16),
        // Zigzag: every `u32` is an `i32`.
        Ty::U32 | Ty::I32 => unsigned(32),
        Ty::U64 => unsigned(64),
        // Strings of every type's length; the longest: the identity's test.
        Ty::String => ["", "a", "h\u{e9}\u{20ac}", "abcdefghijkl"]
            .map(|s| postcard::to_stdvec(s).unwrap())
            .to_vec(),
        Ty::Unit | Ty::UnitStruct => std::vec![Vec::new()],
        Ty::Option(t) => [tagged(0, std::vec![Vec::new()]), tagged(1, cases(t))].concat(),
        Ty::NewtypeStruct(t) => cases(t),
        Ty::Tuple(ts) | Ty::TupleStruct(ts) => fields(ts),
        Ty::Struct(fs) => fields(&fs.iter().map(|f| f.ty).collect::<Vec<_>>()),
        Ty::Enum(vs) => (0..)
            .zip(vs.iter())
            .flat_map(|(i, v)| {
                let rest = match v.ty {
                    Variant::UnitVariant => std::vec![Vec::new()],
                    Variant::NewtypeVariant(t) => cases(t),
                    Variant::TupleVariant(ts) => fields(ts),
                    Variant::StructVariant(fs) => {
                        fields(&fs.iter().map(|f| f.ty).collect::<Vec<_>>())
                    }
                };
                tagged(i, rest)
            })
            .collect(),
        ref other => panic!("{}: add {other:?} to `cases`", t.name),
    }
}

fn fields(ts: &[&NamedType]) -> Vec<Vec<u8>> {
    if ts.is_empty() {
        return std::vec![Vec::new()];
    }
    let of: Vec<_> = ts.iter().map(|t| cases(t)).collect();
    let mut rows = Vec::new();
    for (j, own) in of.iter().enumerate() {
        for c in own {
            let r = rows.len();
            let pick = |i: usize| {
                let f = &of[i];
                if i == j { c } else { &f[(r + i) % f.len()] }
            };
            rows.push((0..of.len()).flat_map(|i| pick(i).clone()).collect());
        }
    }
    rows
}

// -------------------------------------------------------- the comparisons

fn hand(v: &dyn Put, room: usize) -> Option<Vec<u8>> {
    let mut buf = std::vec![0; room];
    let mut w = Writer::new(&mut buf);
    v.put(&mut w);
    let n = w.finish()?;
    buf.truncate(n);
    Some(buf)
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u32 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 33) as u32
    }
    /// A body: small values, edges, whole varints and plain noise.
    fn body(&mut self) -> Vec<u8> {
        let mut b = Vec::new();
        // Often short (a request), sometimes long (nine varints).
        let parts = 1 + self.next() % if self.next().is_multiple_of(2) { 6 } else { 24 };
        for _ in 0..parts {
            match self.next() % 10 {
                0..=4 => b.push((self.next() % 4) as u8),
                5 => b.push((self.next() % 32) as u8),
                6 => b.push([0x7F, 0x80, 0xFF, 0x0F, 0x10][self.next() as usize % 5]),
                7 => b.push(self.next() as u8),
                _ => {
                    let bits = self.next() % 33;
                    let edge = (1u64 << bits).wrapping_sub(u64::from(self.next() % 2)) as u32;
                    let v = if self.next().is_multiple_of(2) {
                        edge
                    } else {
                        self.next()
                    };
                    b.extend(postcard::to_stdvec(&v).unwrap());
                }
            }
        }
        b
    }
}

/// Random bodies per type, beside the schema's cases.
const ROUNDS: usize = 10_000;

/// Both encoders on one value, in every room up to one byte too many.
fn encode_one<T: Put + Serialize>(v: &T) -> Vec<u8> {
    let name = type_name::<T>();
    let want = postcard::to_stdvec(v).unwrap();
    assert_eq!(hand(v, 1024).as_ref(), Some(&want), "{name}: {EDIT}");
    for room in 0..want.len() {
        assert_eq!(hand(v, room), None, "{name} in {room} bytes");
    }
    assert!(hand(v, want.len()).is_some(), "{name} in exact room");
    want
}

fn encodes<T: Put + Serialize + DeserializeOwned + Schema>() {
    for c in cases(T::SCHEMA) {
        let v: T = decode(&c).unwrap_or_else(|e| panic!("{}: {e:?} {c:02x?}", type_name::<T>()));
        assert_eq!(encode_one(&v), c, "{}: the case itself", type_name::<T>());
    }
    let mut rng = Rng(1);
    for _ in 0..ROUNDS {
        let mut b = rng.body();
        // Long messages need more bytes than most bodies have.
        b.extend((0..rng.next() % 40).map(|_| 0));
        if let Ok((v, _)) = postcard::take_from_bytes::<T>(&b) {
            encode_one(&v);
        }
    }
}

/// Both decoders on one body: the same value or both refuse.
fn decode_one<T: Take + DeserializeOwned + PartialEq + Debug>(b: &[u8]) {
    let (got, want) = (read::<T>(b).ok(), decode::<T>(b).ok());
    assert_eq!(got, want, "{} {b:02x?}: {EDIT}", type_name::<T>());
}

fn decodes<T: Take + DeserializeOwned + PartialEq + Debug + Schema>() {
    let check = decode_one::<T>;
    for c in cases(T::SCHEMA) {
        assert!(decode::<T>(&c).is_ok(), "{} {c:02x?}", type_name::<T>());
        check(&c);
        for n in 0..c.len() {
            check(&c[..n]);
        }
        for tail in 0..=255 {
            check(&[&c[..], &[tail]].concat());
        }
        for i in 0..c.len() {
            // Any other byte here, and this byte missing.
            for b in 0..=255 {
                let mut d = c.clone();
                d[i] = b;
                check(&d);
            }
            check(&[&c[..i], &c[i + 1..]].concat());
            // The varint that may end here made longer: with zeros up to
            // past the longest one, and with bits it has no room for.
            for pad in 0..10 {
                for last in [0, 1, 3, 4, 0x0F, 0x10, 0x7F] {
                    let mut d = c[..i].to_vec();
                    d.push(c[i] | 0x80);
                    d.extend((0..pad).map(|_| 0x80));
                    d.push(last);
                    d.extend(&c[i + 1..]);
                    check(&d);
                }
            }
        }
    }
    // Every short body over the bytes where a decision changes.
    let bytes = [0, 1, 2, 3, 4, 0x0F, 0x10, 0x7F, 0x80, 0xFF];
    let mut bodies = std::vec![Vec::new()];
    for _ in 0..=4 {
        for b in &bodies {
            check(b);
        }
        bodies = bodies
            .iter()
            .flat_map(|b| bytes.map(|x| [&b[..], &[x]].concat()))
            .collect();
    }
    let mut rng = Rng(2);
    for _ in 0..ROUNDS {
        check(&rng.body());
    }
}

macro_rules! compare {
    (
        queries { $($q:ident)* }
        requests { $($r:ident)* }
        topics_in { $($i:ident)* }
        topics_out { $($o:ident)* }
    ) => {
        #[test]
        fn every_message_sent_is_encoded_as_postcard_does() {
            $(encodes::<<$q as Endpoint>::Response>();)*
            $(encodes::<<$r as Endpoint>::Response>();)*
            $(encodes::<<$o as Topic>::Message>();)*
        }

        #[test]
        fn every_message_received_is_decoded_as_postcard_does() {
            $(decodes::<<$r as Endpoint>::Request>();)*
            $(decodes::<<$i as Topic>::Message>();)*
        }

        /// Through the dispatch: an answer has its request's key, sequence
        /// number and type.
        #[test]
        fn every_request_is_answered_under_its_own_key() {
            $(answers::<$q>();)*
            $(answers::<$r>();)*
        }
    };
}
sensor_messages!(compare);

struct Board;
impl SensorHal for Board {
    fn now(&self) -> Tick {
        5
    }
    fn link_counters(&self) -> LinkStats {
        LinkStats::default()
    }
}

struct One([u8; 255], usize);
impl Outbox for One {
    fn grant(&mut self) -> Result<&mut [u8], OutboxFull> {
        Ok(&mut self.0)
    }
    fn grant_topic(&mut self) -> Result<&mut [u8], OutboxFull> {
        Err(OutboxFull)
    }
    fn commit(&mut self, len: usize) {
        self.1 = len;
    }
}

fn answers<E: EndpointId<Request: Schema, Response: DeserializeOwned>>() {
    for c in cases(<E::Request as Schema>::SCHEMA) {
        let cfg = Config {
            board_hash: 7,
            link: LinkKind::Can,
            tick_rate_hz: 1_000_000,
            motion_tick_ticks: 1_000,
            max_segment_order: 3,
            max_message: 64,
            max_steps_per_tick: 1,
            bootloader: BootloaderKind::Katapult,
            reset_cause: ResetCause::default(),
            watchdog: true,
            bench: false,
        };
        let id = SensorIdentity {
            uid: [3; 12],
            device_id: DeviceId::new("codec").unwrap(),
            firmware: FirmwareVersion::new("1").unwrap(),
            image_id: ImageId::NONE,
        };
        let mut d = SensorDevice::new(cfg, id, accel(), 0);
        let hdr = Header {
            key: E::REQ_ID,
            seq_no: VarSeq::Seq2(0x1234),
        };
        let mut m = std::vec![0; 6];
        let n = hdr.write_to_slice(&mut m).unwrap();
        m.truncate(n);
        m.extend(&c);
        let mut out = One([0; 255], 0);
        d.handle(&m, 0, &Board, &mut out);
        if out.1 == 0 {
            // An accepted probe configuration answers when it is done.
            assert!(
                d.take_job().is_some() || d.take_accel_job().is_some(),
                "{} {c:02x?}: no answer",
                E::PATH
            );
            continue;
        }
        let (h, b) = split(&out.0[..out.1]).unwrap();
        assert_eq!(h, hdr, "{} {c:02x?}", E::PATH);
        assert!(decode::<E::Response>(b).is_ok(), "{} {c:02x?}", E::PATH);
    }
}

#[test]
fn the_error_reply_is_postcards() {
    for r in [Refusal::Malformed, Refusal::UnknownKey] {
        // Exhaustive, so a new refusal needs its `WireError` here.
        let e = match r {
            Refusal::Malformed => WireError::DeserFailed,
            Refusal::UnknownKey => WireError::UnknownKey,
        };
        let mut want = [0; 16];
        let n = encode(&mut want, ERROR_KEY, 9, &e).unwrap();
        let hdr = Header {
            key: ERROR_KEY,
            seq_no: VarSeq::Seq1(9),
        };
        let mut got = [0; 16];
        let m = Body::refusal(&r).write(&hdr, &mut got);
        assert_eq!((m, got), (Some(n), want));
    }
}

#[test]
fn the_identity_reply_is_the_full_devices() {
    let mut rng = Rng(99);
    for i in 0..2_000u64 {
        // Both strings empty, both full, then any length.
        let len = |r: &mut Rng, max: usize| match i {
            0 => 0,
            1 => max,
            _ => r.next() as usize % (max + 1),
        };
        let text = |r: &mut Rng, max: usize| {
            (0..len(r, max))
                .map(|_| char::from(b'a' + (r.next() % 26) as u8))
                .collect::<std::string::String>()
        };
        let wide =
            |r: &mut Rng| (u64::from(r.next()) << 33 | u64::from(r.next())) >> (r.next() % 64);
        let id = Identity {
            protocol_version: rng.next() as u16 >> (i % 16),
            schema_hash: wide(&mut rng),
            build_hash: wide(&mut rng),
            device_id: DeviceId::new(&text(&mut rng, DEVICE_ID_MAX)).unwrap(),
            firmware: FirmwareVersion::new(&text(&mut rng, FIRMWARE_MAX)).unwrap(),
            image_id: ImageId::from_u32(rng.next()),
        };
        for room in 0..100 {
            let (mut a, mut b) = ([0; 128], [0; 128]);
            let n = identity_reply(&id, &mut a[..room]);
            let m = crate::can_node::identity_reply(&id, &mut b[..room]);
            assert_eq!(a[..n], b[..m]);
        }
        encode_one(&id);
    }
}

fn accel() -> crate::sensor_only::SensorAccelPort<'static, 1_000_000, 0, true> {
    crate::sensor_only::SensorAccelPort(std::boxed::Box::leak(std::boxed::Box::new(
        AccelPort::new(),
    )))
}
