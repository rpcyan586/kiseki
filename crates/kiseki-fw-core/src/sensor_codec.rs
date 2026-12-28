// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The wire messages of [`crate::sensor_only`], encoded and decoded by hand
//! in the bytes postcard gives them. serde's generated code for them is a
//! seventh of the flash of the chip this is for; no other device uses this
//! module (`docs/protocol.md` "The sensor-only device's codec").
//!
//! It states the wire format a second time, so it is held to the first:
//!
//! - `sensor_messages!` lists every message of the device. The dispatch
//!   ([`Received`]), the functions that read and send a message, and the
//!   comparison with postcard in `tests_sensor_codec.rs` all come from it, so
//!   a message outside the list can be neither read nor sent, and one in it
//!   is compared.
//! - Structs are taken apart and built field by field, without `..`: a field
//!   added in `kiseki-proto` does not compile here until it is handled.
//!
//! **After a change to one of these messages in `kiseki-proto`**, change its
//! [`Put`] (device to host) or [`Take`] (host to device) below, in the
//! declaration order of its fields and variants. The tests need no change.

use crate::*;

/// Every message of the sensor-only device, given to the macro `$then`:
///
/// - `queries`: endpoints whose request carries no data; its body is not
///   read, as in the full device;
/// - `requests`: endpoints whose request does;
/// - `topics_in`, `topics_out`: host to device, device to host.
///
/// The error reply is not in it: see [`Refusal`].
macro_rules! sensor_messages {
    ($then:ident) => {
        $then! {
            queries {
                Identify Describe ChipIdEp GetClock HostAliveEp HaltEp
                ClearFaultEp GroupListEp InputReadEp SystemInfoEp LinkStatsEp
            }
            requests {
                GroupJoinEp TriggerArmEp GroupDisarmEp HostTimeoutEp
                BootloaderEnterEp EddyProbeConfigEp EddyProbeStreamEp
                EddyProbeStatsEp AccelConfigEp AccelStreamEp
            }
            topics_in { GroupStopTopic GroupAliveTopic }
            topics_out {
                FaultTopic TriggeredTopic TriggerAliveTopic EddyProbeTopic AccelTopic
            }
        }
    };
}

/// An endpoint of the list.
pub(crate) trait Answers: EndpointId<Response: Put> {}
/// An endpoint of the list whose request carries data.
pub(crate) trait Asks: EndpointId<Request: Take> {}
/// A host to device topic of the list.
pub(crate) trait Hears: TopicId<Message: Take> {}
/// A device to host topic of the list.
pub(crate) trait Publishes: TopicId<Message: Put + Sized> {}

macro_rules! declare {
    (
        queries { $($q:ident)* }
        requests { $($r:ident)* }
        topics_in { $($i:ident)* }
        topics_out { $($o:ident)* }
    ) => {
        /// A message the host sends this device, by its key.
        #[derive(Debug, Clone, Copy)]
        pub(crate) enum Received { $($q,)* $($r,)* $($i,)* }

        impl Received {
            /// `None`: the key is not one of this device's.
            pub(crate) fn of(key: WireKey) -> Option<Self> {
                match key {
                    $(<$q as EndpointId>::REQ_ID => Some(Self::$q),)*
                    $(<$r as EndpointId>::REQ_ID => Some(Self::$r),)*
                    $(<$i as TopicId>::TOPIC_ID => Some(Self::$i),)*
                    _ => None,
                }
            }

            /// A topic has no answer, not even an error reply.
            pub(crate) fn is_topic(key: WireKey) -> bool {
                matches!(key, $(<$i as TopicId>::TOPIC_ID)|*)
            }
        }

        $(
            impl Answers for $q {}
            const _: () = assert!(
                size_of::<<$q as Endpoint>::Request>() == 0,
                "this request carries data now: move its endpoint to `requests`",
            );
        )*
        // An answer goes out under its request's key.
        $(const _: () = assert!(<$q>::RESP_ID.0 == <$q>::REQ_ID.0);)*
        $(const _: () = assert!(<$r>::RESP_ID.0 == <$r>::REQ_ID.0);)*
        $(
            impl Answers for $r {}
            impl Asks for $r {}
        )*
        $(impl Hears for $i {})*
        $(impl Publishes for $o {})*
    };
}
sensor_messages!(declare);

/// The request of `E` in `body`, refused where postcard would refuse it.
pub(crate) fn request<E: Asks>(body: &[u8]) -> Result<E::Request, Refusal> {
    read(body)
}

/// The message of the topic `T` in `body`, refused where postcard would
/// refuse it.
pub(crate) fn heard<T: Hears>(body: &[u8]) -> Result<T::Message, Refusal> {
    read(body)
}

fn read<T: Take>(body: &[u8]) -> Result<T, Refusal> {
    let mut r = Reader::new(body);
    let v = T::read(&mut r);
    r.done().then_some(v).ok_or(Refusal::Malformed)
}

/// The body of a message of the list: only the functions here make one.
#[derive(Clone, Copy)]
pub(crate) struct Body<'a>(&'a dyn Put);

impl<'a> Body<'a> {
    /// An answer of `E`; its key is the request's.
    pub(crate) fn answer<E: Answers>(m: &'a E::Response) -> Self {
        Self(m)
    }

    /// A message of the topic `T`.
    pub(crate) fn topic<T: Publishes>(m: &'a T::Message) -> Self {
        Self(m)
    }

    /// The error reply.
    pub(crate) fn refusal(m: &'a Refusal) -> Self {
        Self(m)
    }

    /// `hdr` and the body into `buf`: their length, `None` without room.
    pub(crate) fn write(self, hdr: &Header, buf: &mut [u8]) -> Option<usize> {
        let h = hdr.write_to_slice(buf)?;
        let mut w = Writer::new(buf.get_mut(h..)?);
        self.0.put(&mut w);
        Some(h.saturating_add(w.finish()?))
    }
}

/// The error replies this device sends, by their index in [`WireError`].
#[derive(Debug, Clone, Copy)]
#[repr(u8)]
pub(crate) enum Refusal {
    /// [`WireError::DeserFailed`].
    Malformed = 2,
    /// [`WireError::UnknownKey`].
    UnknownKey = 4,
}

/// [`crate::can_node::identity_reply`] by this codec.
pub fn identity_reply(id: &Identity, buf: &mut [u8]) -> usize {
    let hdr = Header {
        key: Identify::RESP_ID,
        seq_no: VarSeq::Seq1(crate::can_node::IDENTITY_SEQ),
    };
    Body::answer::<Identify>(id).write(&hdr, buf).unwrap_or(0)
}

/// Appends to a buffer; what does not fit is remembered, not written.
pub(crate) struct Writer<'a> {
    buf: &'a mut [u8],
    len: usize,
    full: bool,
}

impl<'a> Writer<'a> {
    /// At the start of `buf`.
    fn new(buf: &'a mut [u8]) -> Self {
        Self {
            buf,
            len: 0,
            full: false,
        }
    }

    /// Bytes written; `None` if something did not fit.
    fn finish(&self) -> Option<usize> {
        (!self.full).then_some(self.len)
    }

    #[inline(never)]
    fn u8(&mut self, v: u8) {
        match self.buf.get_mut(self.len) {
            Some(b) => {
                *b = v;
                self.len = self.len.saturating_add(1);
            }
            None => self.full = true,
        }
    }

    /// Several single bytes (`u8`, `bool`, small enums).
    #[inline(never)]
    fn bytes(&mut self, v: &[u8]) {
        for b in v {
            self.u8(*b);
        }
    }

    /// A `u16` or `u32`.
    #[inline(never)]
    fn var(&mut self, mut v: u32) {
        while v >= 0x80 {
            self.u8(v as u8 | 0x80);
            v >>= 7;
        }
        self.u8(v as u8);
    }

    #[inline(never)]
    fn vars(&mut self, v: &[u32]) {
        for v in v {
            self.var(*v);
        }
    }

    #[inline(never)]
    fn var64(&mut self, mut v: u64) {
        while v >= 0x80 {
            self.u8(v as u8 | 0x80);
            v >>= 7;
        }
        self.u8(v as u8);
    }

    #[inline(never)]
    fn str(&mut self, s: &str) {
        self.var(s.len() as u32);
        self.bytes(s.as_bytes());
    }
}

/// Reads a message body. An error is remembered and reading goes on with
/// any value, so what was read counts only when [`Reader::done`] says so.
pub(crate) struct Reader<'a> {
    rest: &'a [u8],
    bad: bool,
}

impl<'a> Reader<'a> {
    /// At the start of `b`.
    fn new(b: &'a [u8]) -> Self {
        Self {
            rest: b,
            bad: false,
        }
    }

    /// Everything was read, and well-formed.
    fn done(&self) -> bool {
        !self.bad && self.rest.is_empty()
    }

    #[inline(never)]
    fn u8(&mut self) -> u8 {
        match self.rest.split_first() {
            Some((b, r)) => {
                self.rest = r;
                *b
            }
            None => {
                self.bad = true;
                0
            }
        }
    }

    /// A byte that must be below `n`: a `bool`, an `Option`'s tag.
    #[inline(never)]
    fn below(&mut self, n: u8) -> u8 {
        let v = self.u8();
        if v >= n {
            self.bad = true;
        }
        v
    }

    fn bool(&mut self) -> bool {
        self.below(2) != 0
    }

    /// A varint of a type whose largest value is `max`; as in postcard,
    /// padded ones are taken up to the longest of the type.
    #[inline(never)]
    fn var(&mut self, max: u32) -> u32 {
        let mut v = 0u32;
        let mut shift = 0;
        loop {
            let b = self.u8();
            let part = u32::from(b & 0x7F);
            // What this byte may hold of `max`.
            if part > max >> shift {
                self.bad = true;
            }
            v |= part << shift;
            if b & 0x80 == 0 {
                return v;
            }
            shift = u32::saturating_add(shift, 7);
            if shift >= 32 || max >> shift == 0 {
                self.bad = true;
                return 0;
            }
        }
    }

    fn u32(&mut self) -> u32 {
        self.var(u32::MAX)
    }

    /// Zigzag.
    fn i32(&mut self) -> i32 {
        let z = self.u32();
        (z >> 1) as i32 ^ 0i32.wrapping_sub((z & 1) as i32)
    }
    fn u16(&mut self) -> u16 {
        self.var(u32::from(u16::MAX)) as u16
    }

    /// The index of an enum of `n` variants.
    #[inline(never)]
    fn index(&mut self, n: u32) -> u32 {
        let v = self.u32();
        if v >= n {
            self.bad = true;
        }
        v
    }
}

/// A message this device sends, or a part of one.
pub(crate) trait Put {
    /// Append it.
    fn put(&self, w: &mut Writer<'_>);
}

/// A message this device reads, or a part of one.
pub(crate) trait Take: Sized {
    /// Read it; see [`Reader`] for errors.
    fn read(r: &mut Reader<'_>) -> Self;
}

/// Types that are one tick.
macro_rules! tick {
    ($($t:ident)*) => {$(
        impl Put for $t {
            fn put(&self, w: &mut Writer<'_>) {
                let $t { tick } = *self;
                w.var(tick);
            }
        }
    )*};
}
tick!(ClockSample HaltAck ArmAck);

/// Enums without data: the variant's index, one byte below 128 variants.
macro_rules! index {
    ($($t:ident)*) => {$(
        impl Put for $t {
            fn put(&self, w: &mut Writer<'_>) {
                w.u8(*self as u8);
            }
        }
    )*};
}
index!(GroupError BootloaderError HostTimeoutError StopCause Refusal);

impl Put for () {
    fn put(&self, _: &mut Writer<'_>) {}
}

impl<T: Put, E: Put> Put for Result<T, E> {
    fn put(&self, w: &mut Writer<'_>) {
        match self {
            Ok(v) => {
                w.u8(0);
                v.put(w);
            }
            Err(e) => {
                w.u8(1);
                e.put(w);
            }
        }
    }
}

impl<T: Put> Put for Option<T> {
    fn put(&self, w: &mut Writer<'_>) {
        w.u8(self.is_some().into());
        if let Some(v) = self {
            v.put(w);
        }
    }
}

impl Put for u32 {
    fn put(&self, w: &mut Writer<'_>) {
        w.var(*self);
    }
}

impl Put for (Tick, StopCause) {
    fn put(&self, w: &mut Writer<'_>) {
        let (tick, cause) = *self;
        w.var(tick);
        cause.put(w);
    }
}

impl Put for GroupRef {
    fn put(&self, w: &mut Writer<'_>) {
        let GroupRef { group, seq } = *self;
        w.bytes(&[group, seq]);
    }
}

impl Take for GroupRef {
    fn read(r: &mut Reader<'_>) -> Self {
        GroupRef {
            group: r.u8(),
            seq: r.u8(),
        }
    }
}

impl Put for Identity {
    fn put(&self, w: &mut Writer<'_>) {
        let Identity {
            protocol_version,
            schema_hash,
            build_hash,
            device_id,
            firmware,
            image_id: ImageId(image),
        } = self;
        w.var((*protocol_version).into());
        w.var64(*schema_hash);
        w.var64(*build_hash);
        w.str(device_id.as_str());
        w.str(firmware.as_str());
        w.bytes(image);
    }
}

impl Put for ChipId {
    fn put(&self, w: &mut Writer<'_>) {
        let ChipId { uid_hash } = *self;
        w.var64(uid_hash);
    }
}

impl Put for DeviceInfo {
    fn put(&self, w: &mut Writer<'_>) {
        let DeviceInfo {
            schema_hash,
            protocol_version,
            board_hash,
            link,
            caps,
            uid_hash,
        } = self;
        let Capabilities {
            tick_rate_hz,
            motion_tick_ticks,
            max_segment_order,
            motors,
            queue_depth,
            pins,
            pin_schedule_depth,
            sensors,
            inputs,
            groups,
            max_message,
            max_steps_per_tick,
            unavailable_motors,
            sensor_dma_shared,
            step_both_edges,
        } = *caps;
        w.var64(*schema_hash);
        w.var((*protocol_version).into());
        w.var64(*board_hash);
        w.u8(*link as u8);
        w.vars(&[tick_rate_hz, motion_tick_ticks]);
        w.bytes(&[max_segment_order, motors]);
        w.var(queue_depth.into());
        w.bytes(&[pins, pin_schedule_depth, sensors, inputs, groups]);
        w.var(max_message.into());
        w.bytes(&[
            max_steps_per_tick,
            unavailable_motors,
            sensor_dma_shared.into(),
            step_both_edges.into(),
        ]);
        w.var64(*uid_hash);
    }
}

impl Put for Fault {
    fn put(&self, w: &mut Writer<'_>) {
        let Fault {
            source,
            code,
            severity,
            tick,
            detail,
        } = *self;
        let (index, of) = match source {
            FaultSource::System => (0, None),
            FaultSource::Protocol => (1, None),
            FaultSource::Motor(n) => (2, Some(n)),
            FaultSource::Pin(n) => (3, Some(n)),
            FaultSource::Sensor(n) => (4, Some(n)),
            FaultSource::Group(n) => (5, Some(n)),
            FaultSource::Heater(n) => (6, Some(n)),
            FaultSource::EddyProbe(n) => (7, Some(n)),
            FaultSource::LoadCell(n) => (8, Some(n)),
        };
        w.u8(index);
        if let Some(n) = of {
            w.u8(n);
        }
        w.bytes(&[code as u8, severity as u8]);
        w.vars(&[tick, detail]);
    }
}

impl Put for ClearFaultAck {
    fn put(&self, w: &mut Writer<'_>) {
        let ClearFaultAck {
            tick,
            cleared,
            watched,
        } = self;
        w.var(*tick);
        cleared.put(w);
        w.var(*watched);
    }
}

impl Put for DisarmAck {
    fn put(&self, w: &mut Writer<'_>) {
        let DisarmAck {
            triggered,
            stopped,
            max_lag,
        } = self;
        triggered.put(w);
        stopped.put(w);
        w.var(*max_lag);
    }
}

impl Put for GroupList {
    fn put(&self, w: &mut Writer<'_>) {
        let GroupList { armings } = self;
        for a in armings {
            a.put(w);
        }
    }
}

impl Put for InputLevels {
    fn put(&self, w: &mut Writer<'_>) {
        let InputLevels {
            count,
            levels,
            configured,
            watched,
        } = *self;
        w.u8(count);
        w.vars(&[levels, configured, watched]);
    }
}

impl Put for Triggered {
    fn put(&self, w: &mut Writer<'_>) {
        let Triggered { group, tick } = self;
        group.put(w);
        w.var(*tick);
    }
}

impl Put for HostTimeout {
    fn put(&self, w: &mut Writer<'_>) {
        match *self {
            HostTimeout::Off => w.u8(0),
            HostTimeout::Millis(ms) => w.vars(&[1, ms]),
        }
    }
}

impl Take for HostTimeoutReq {
    fn read(r: &mut Reader<'_>) -> Self {
        if !r.bool() {
            return None;
        }
        Some(if r.index(2) == 0 {
            HostTimeout::Off
        } else {
            HostTimeout::Millis(r.u32())
        })
    }
}

impl Put for BootloaderAck {
    fn put(&self, w: &mut Writer<'_>) {
        let BootloaderAck {
            kind,
            reboot_after_ms,
        } = *self;
        w.vars(&[kind as u32, reboot_after_ms.into()]);
    }
}

impl Take for BootloaderEnter {
    fn read(r: &mut Reader<'_>) -> Self {
        BootloaderEnter { magic: r.u32() }
    }
}

impl Put for SystemInfo {
    fn put(&self, w: &mut Writer<'_>) {
        let SystemInfo {
            bootloader,
            reset_cause,
            watchdog,
            bench,
        } = *self;
        let ResetCause {
            power,
            pin,
            software,
            independent_watchdog,
            window_watchdog,
            low_power,
            option_byte,
        } = reset_cause;
        w.bytes(&[
            bootloader as u8,
            power.into(),
            pin.into(),
            software.into(),
            independent_watchdog.into(),
            window_watchdog.into(),
            low_power.into(),
            option_byte.into(),
            watchdog.into(),
            bench.into(),
        ]);
    }
}

impl Put for LinkStats {
    fn put(&self, w: &mut Writer<'_>) {
        let LinkStats {
            line_overrun,
            line_framing,
            line_noise,
            line_parity,
            rx_overruns,
            frames_dropped,
            rx_bad,
            alive_unmatched,
            rx_gap_max,
        } = *self;
        w.vars(&[
            line_overrun,
            line_framing,
            line_noise,
            line_parity,
            rx_overruns,
            frames_dropped,
            rx_bad,
            alive_unmatched,
            rx_gap_max,
        ]);
    }
}

impl Put for EddyProbeError {
    fn put(&self, w: &mut Writer<'_>) {
        let index = match *self {
            EddyProbeError::NoSuchEddyProbe => 0,
            EddyProbeError::BadParameter => 1,
            EddyProbeError::Busy => 2,
            EddyProbeError::Armed => 3,
            EddyProbeError::NoChip => 4,
            EddyProbeError::WrongChip(id) => return w.vars(&[5, id]),
            EddyProbeError::Bus => 6,
            EddyProbeError::NotConfigured => 7,
            EddyProbeError::Faulted => 8,
            EddyProbeError::AccelActive => 9,
        };
        w.u8(index);
    }
}

impl Put for EddyProbeChipId {
    fn put(&self, w: &mut Writer<'_>) {
        let EddyProbeChipId {
            manufacturer,
            device,
        } = *self;
        w.vars(&[manufacturer.into(), device.into()]);
    }
}

impl Put for EddyProbeStats {
    fn put(&self, w: &mut Writer<'_>) {
        let EddyProbeStats {
            polls,
            poll_min_us,
            poll_typical_us,
            poll_max_us,
            interval_max_us,
        } = *self;
        w.vars(&[
            polls,
            poll_min_us.into(),
            poll_typical_us.into(),
            poll_max_us.into(),
            interval_max_us.into(),
        ]);
    }
}

impl Put for EddyProbeBatch {
    fn put(&self, w: &mut Writer<'_>) {
        let EddyProbeBatch {
            eddy_probe,
            dropped,
            count,
            samples,
        } = self;
        w.u8(*eddy_probe);
        w.var((*dropped).into());
        w.u8(*count);
        for EddyProbeSample { tick, reading } in samples {
            w.var(*tick);
            match *reading {
                EddyProbeReading::Data(v) => w.vars(&[0, v]),
                EddyProbeReading::Status(s) => w.vars(&[1, s.into()]),
                EddyProbeReading::Bus => w.u8(2),
                EddyProbeReading::Far(s) => w.vars(&[3, s.into()]),
            }
        }
    }
}

impl Put for AccelError {
    fn put(&self, w: &mut Writer<'_>) {
        let index = match *self {
            AccelError::NoSuchAccel => 0,
            AccelError::Busy => 1,
            AccelError::NoChip => 2,
            AccelError::WrongChip(id) => return w.bytes(&[3, id]),
            AccelError::Bus => 4,
            AccelError::NotConfigured => 5,
            AccelError::Streaming => 6,
            AccelError::Faulted => 7,
            AccelError::BusShare => 8,
            AccelError::NoDuration => 9,
            AccelError::TriggerArmed => 10,
            AccelError::EddyProbeActive => 11,
        };
        w.u8(index);
    }
}

impl Put for AccelChipId {
    fn put(&self, w: &mut Writer<'_>) {
        let AccelChipId { devid } = *self;
        w.u8(devid);
    }
}

impl Put for AccelBatch {
    fn put(&self, w: &mut Writer<'_>) {
        let AccelBatch {
            accel,
            stream,
            first,
            dropped,
            left,
            status,
            tick,
            count,
            data,
        } = self;
        w.bytes(&[*accel, *stream]);
        w.var((*first).into());
        w.bytes(&[*dropped, *left, *status as u8]);
        w.bytes(tick);
        w.u8(*count);
        w.bytes(data.as_flattened());
    }
}

impl Take for AccelConfig {
    fn read(r: &mut Reader<'_>) -> Self {
        AccelConfig {
            accel: r.u8(),
            kind: match r.index(2) {
                0 => AccelKind::Adxl345,
                _ => AccelKind::Lis2dw12,
            },
            rate: match r.index(3) {
                0 => AccelRate::Hz800,
                1 => AccelRate::Hz1600,
                _ => AccelRate::Hz3200,
            },
            range: match r.index(4) {
                0 => AccelRange::G2,
                1 => AccelRange::G4,
                2 => AccelRange::G8,
                _ => AccelRange::G16,
            },
        }
    }
}

impl Take for AccelStream {
    fn read(r: &mut Reader<'_>) -> Self {
        AccelStream {
            accel: r.u8(),
            on: r.bool(),
            seconds: r.u16(),
            stream: r.u8(),
        }
    }
}

impl Take for u8 {
    fn read(r: &mut Reader<'_>) -> Self {
        r.u8()
    }
}

impl Take for GroupJoin {
    fn read(r: &mut Reader<'_>) -> Self {
        GroupJoin {
            group: Take::read(r),
            motors: r.u8(),
            keepalive_ticks: r.u32(),
        }
    }
}

impl Take for TriggerArm {
    fn read(r: &mut Reader<'_>) -> Self {
        TriggerArm {
            group: Take::read(r),
            condition: match r.index(4) {
                0 => TriggerCondition::Digital {
                    input: r.u8(),
                    level: r.bool(),
                    min_ticks: r.u32(),
                },
                1 => TriggerCondition::EddyProbe {
                    eddy_probe: r.u8(),
                    above: r.bool(),
                    threshold: r.u32(),
                    count: r.u8(),
                },
                2 => TriggerCondition::LoadCell {
                    load_cell: r.u8(),
                    tare: r.i32(),
                    direction: match r.index(3) {
                        0 => LoadCellDirection::Positive,
                        1 => LoadCellDirection::Negative,
                        _ => LoadCellDirection::Either,
                    },
                    threshold: r.u32(),
                    limit: r.u32(),
                    count: r.u8(),
                },
                _ => TriggerCondition::EddyContact {
                    eddy_probe: r.u8(),
                    drop: r.u16(),
                    from: r.u32(),
                    first: r.u32(),
                    second: r.u32(),
                },
            },
            alive_ticks: r.u32(),
        }
    }
}

impl Take for EddyProbeStream {
    fn read(r: &mut Reader<'_>) -> Self {
        EddyProbeStream {
            eddy_probe: r.u8(),
            decimate: r.u16(),
        }
    }
}

impl Take for EddyProbeConfig {
    fn read(r: &mut Reader<'_>) -> Self {
        EddyProbeConfig {
            eddy_probe: r.u8(),
            bus: if r.index(2) == 0 {
                EddyProbeBus::Board(r.u8())
            } else {
                EddyProbeBus::Pins {
                    scl: r.u8(),
                    sda: r.u8(),
                }
            },
            bus_mode: r.u8(),
            address: r.u8(),
            channel: r.u8(),
            rcount: r.u16(),
            settlecount: r.u16(),
            clock_dividers: r.u16(),
            idrive: r.u8(),
            clock: if r.index(2) == 0 {
                EddyProbeClock::Internal
            } else {
                EddyProbeClock::External
            },
            deglitch: r.u8(),
            sample_offset_ticks: r.u32(),
            stale_ticks: r.u32(),
            far_status: r.u16(),
        }
    }
}

#[cfg(test)]
#[path = "tests_sensor_codec.rs"]
mod tests;
