// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The device of an image with one eddy probe and nothing else, for a chip
//! too small for the three cores (`docs/eddy-probe.md` "Sensor-only
//! devices").
//!
//! One loop owns [`SensorDevice`]: no contexts, no shared words, no motor,
//! heater or pin code. What decides a stop is not a second copy: the
//! configuration check, the sample state and its batches, and the trigger
//! rule are the ones the full device runs ([`crate::eddy_probe`],
//! [`crate::motion::eddy_probe_check`]). On the wire it answers as the full
//! device with no motors does; requests for motors, drivers, heaters,
//! outputs, LEDs and the other sensors are unknown keys.
//!
//! An accelerometer is an option of the image ([`SensorAccel`]): with it the
//! stream state and its rules are the full device's ([`crate::accel`]),
//! without it the device holds nothing of it and its keys are unknown.
//!
//! The encoders are the largest part of such an image, so every message
//! leaves through one non-generic function ([`SensorDevice::put`]).

use crate::accel::{self, AccelState, PendingAccel};
use crate::contact::ContactFilter;
use crate::eddy_probe::{self, EddyProbeState, PendingEddyProbe};
use crate::motion::{
    EddyProbeCheck, MAX_PARAM_TICKS, eddy_probe_check, eddy_probe_past, split_contact,
};
use crate::sensor_codec::{Answers, Body, Publishes, Received, Refusal, heard, request};
use crate::shared::EddyProbeSnap;
use crate::*;

/// What the device needs of the board.
pub trait SensorHal {
    /// The device tick now.
    fn now(&self) -> Tick;
    /// The link's counters (`rx_bad` and `alive_unmatched` are filled in
    /// here).
    fn link_counters(&self) -> LinkStats;
}

/// Who the device is.
#[derive(Debug, Clone, Copy)]
pub struct SensorIdentity {
    /// The chip's unique id.
    pub uid: [u8; 12],
    /// The device id derived from it.
    pub device_id: DeviceId,
    /// Firmware version.
    pub firmware: FirmwareVersion,
    /// The image's id.
    pub image_id: ImageId,
}

/// The image's accelerometer: `()` for none, [`SensorAccelPort`] for one.
pub trait SensorAccel {
    /// `false` compiles the endpoints and the stream out.
    const PRESENT: bool;
    /// Shortest mean interval between two batches, device ticks.
    const BATCH_MIN_TICKS: u32;
    /// The rates the link's bus share allows, by [`AccelRate`]'s index.
    const RATE_FITS: [bool; 3];
    /// The image has the contact trigger (`TriggerCondition::EddyContact`);
    /// one without it answers `NoSuchInput`. Decided here because the CAN
    /// image with an accelerometer has no flash left for it.
    const CONTACT: bool;
    /// The stream state.
    fn port(&mut self) -> Option<&mut AccelPort>;
}

impl SensorAccel for () {
    const PRESENT: bool = false;
    const BATCH_MIN_TICKS: u32 = 1;
    const RATE_FITS: [bool; 3] = [false; 3];
    const CONTACT: bool = true;
    fn port(&mut self) -> Option<&mut AccelPort> {
        None
    }
}

/// One accelerometer on a device with `TICK_HZ` ticks a second and a link of
/// `BIT_RATE` bit/s ([`Accelerometers::accel_bus_bit_rate`]: 0 for USB).
/// Constants, because the chip this is for has no divider.
/// `CONTACT`: [`SensorAccel::CONTACT`].
/// The state is lent, so that it is never moved over a small stack.
#[derive(Debug)]
pub struct SensorAccelPort<'a, const TICK_HZ: u32, const BIT_RATE: u32, const CONTACT: bool>(
    pub &'a mut AccelPort,
);

impl<const TICK_HZ: u32, const BIT_RATE: u32, const CONTACT: bool> SensorAccel
    for SensorAccelPort<'_, TICK_HZ, BIT_RATE, CONTACT>
{
    const PRESENT: bool = true;
    const BATCH_MIN_TICKS: u32 = accel::const_batch_min_ticks(TICK_HZ, BIT_RATE);
    const RATE_FITS: [bool; 3] = [
        accel_rate_fits(AccelRate::Hz800, BIT_RATE),
        accel_rate_fits(AccelRate::Hz1600, BIT_RATE),
        accel_rate_fits(AccelRate::Hz3200, BIT_RATE),
    ];
    const CONTACT: bool = CONTACT;
    fn port(&mut self) -> Option<&mut AccelPort> {
        Some(self.0)
    }
}

/// An armed trigger on the eddy probe.
#[derive(Debug, Clone, Copy)]
struct Armed {
    /// The contact filter judges the samples, not the threshold.
    contact: bool,
    above: bool,
    threshold: u32,
    count: u8,
    /// Samples past the threshold in a row, and the first one's tick.
    run: u8,
    since: Tick,
    seen: u32,
    alive_ticks: u32,
    next_alive: Tick,
    fired: Option<Tick>,
}

#[derive(Debug, Clone, Copy)]
struct Slot {
    id: GroupRef,
    trigger: Option<Armed>,
    report_triggered: bool,
    alive_due: bool,
}

/// Fault records waiting for the link: one per trigger, and a lock-out
/// repeated by `ClearFault`.
const PENDING: usize = MAX_GROUPS + 1;

/// The device state.
#[derive(Debug)]
pub struct SensorDevice<A = ()> {
    cfg: Config,
    id: SensorIdentity,
    eddy: EddyProbeState,
    job: Option<PendingEddyProbe>,
    accel: A,
    /// The filter of the contact trigger.
    contact: ContactFilter,
    slots: [Option<Slot>; MAX_GROUPS],
    fault: Option<Fault>,
    locked_out: bool,
    pending: [Option<Fault>; PENDING],
    bootloader: bool,
    timeout: HostTimeout,
    /// Milliseconds since the last message that counts, and the tick up to
    /// which they are counted.
    silent_ms: u32,
    silent_at: Tick,
    expired: bool,
    host_seen: bool,
    seq: u8,
    bad: u32,
    tx_dropped: u32,
    alive_unmatched: u32,
    ms: u32,
}

/// The keys whose [`Liveness`] is `Counts`, one bit each: the table behind
/// [`host_liveness`] holds every endpoint's path.
const COUNTS: [u32; 8] = {
    const fn word(i: u32) -> u32 {
        let mut bits = 0;
        let mut b = 0;
        while b < 32 {
            let k = WireKey(i.wrapping_mul(32).wrapping_add(b) as u8);
            if matches!(host_liveness(k), Some(Liveness::Counts)) {
                bits |= 1 << b;
            }
            b = b.wrapping_add(1);
        }
        bits
    }
    [
        word(0),
        word(1),
        word(2),
        word(3),
        word(4),
        word(5),
        word(6),
        word(7),
    ]
};

fn counts(k: WireKey) -> bool {
    let word = COUNTS.get(usize::from(k.0 / 32)).copied().unwrap_or(0);
    word >> (k.0 % 32) & 1 != 0
}

impl<A: SensorAccel> SensorDevice<A> {
    /// A device at rest, `now` being the tick of the call.
    pub fn new(cfg: Config, id: SensorIdentity, accel: A, now: Tick) -> Self {
        Self {
            ms: (cfg.tick_rate_hz / 1000).max(1),
            cfg,
            id,
            eddy: EddyProbeState::new(),
            job: None,
            accel,
            contact: ContactFilter::IDLE,
            slots: [None; MAX_GROUPS],
            fault: None,
            locked_out: false,
            pending: [None; PENDING],
            bootloader: false,
            timeout: HostTimeout::Millis(HOST_TIMEOUT_DEFAULT_MS),
            silent_ms: 0,
            silent_at: now,
            expired: false,
            host_seen: false,
            seq: 0,
            bad: 0,
            tx_dropped: 0,
            alive_unmatched: 0,
        }
    }

    /// Who the device is (also for `CanPort::set_identity`).
    #[inline(never)]
    pub fn identity(&self) -> Identity {
        Identity {
            protocol_version: PROTOCOL_VERSION,
            schema_hash: SCHEMA_HASH,
            build_hash: self.cfg.board_hash,
            device_id: self.id.device_id,
            firmware: self.id.firmware,
            image_id: self.id.image_id,
        }
    }

    // -------------------------------------------------------------- output

    #[inline(never)]
    fn put(&mut self, out: &mut dyn Outbox, hdr: &Header, topic: bool, b: Body<'_>) -> bool {
        let g = if topic {
            out.grant_topic()
        } else {
            out.grant()
        };
        let n = g.ok().and_then(|buf| b.write(hdr, buf));
        match n {
            Some(n) => out.commit(n),
            None => self.tx_dropped = self.tx_dropped.saturating_add(1),
        }
        n.is_some()
    }

    /// Answer the request with the header `h`, of the endpoint `E`.
    fn reply<E: Answers>(&mut self, out: &mut dyn Outbox, h: &Header, r: &E::Response) {
        self.put(out, h, false, Body::answer::<E>(r));
    }

    fn publish<T: Publishes>(&mut self, out: &mut dyn Outbox, m: &T::Message) -> bool {
        self.put_topic(out, T::TOPIC_ID, Body::topic::<T>(m))
    }

    #[inline(never)]
    fn put_topic(&mut self, out: &mut dyn Outbox, key: WireKey, b: Body<'_>) -> bool {
        let seq_no = VarSeq::Seq1(self.seq);
        let ok = self.put(out, &Header { key, seq_no }, true, b);
        if ok {
            self.seq = self.seq.wrapping_add(1);
        }
        ok
    }

    // -------------------------------------------------------------- faults

    fn queue_fault(&mut self, f: Fault) {
        match self.pending.iter_mut().find(|p| p.is_none()) {
            Some(p) => *p = Some(f),
            None => self.tx_dropped = self.tx_dropped.saturating_add(1),
        }
    }

    fn raise(&mut self, f: Fault) {
        if self.fault.is_none() {
            self.fault = Some(f);
        }
        self.queue_fault(f);
    }

    /// Latch `f` until reset (a failed boot check): nothing can be
    /// configured or armed, `ClearFault` clears nothing.
    pub fn lock_out(&mut self, f: Fault) {
        self.locked_out = true;
        self.slots = [None; MAX_GROUPS];
        self.fault = None;
        self.raise(f);
    }

    /// The latched fault.
    pub fn fault(&self) -> Option<Fault> {
        self.fault
    }

    /// Oldest first; a record the outbox refuses stays queued.
    fn flush_faults(&mut self, out: &mut dyn Outbox) {
        while let [Some(f), ..] = self.pending {
            if !self.publish::<FaultTopic>(out, &f) {
                break;
            }
            self.pending.copy_within(1.., 0);
            if let Some(last) = self.pending.last_mut() {
                *last = None;
            }
        }
    }

    // ------------------------------------------------------------- session

    /// A host talks to the device (for `CanPort::on_frame`).
    pub fn host_active(&self) -> bool {
        self.host_seen && !self.expired
    }

    /// The bootloader was asked for: the board reboots
    /// [`BOOTLOADER_REBOOT_DELAY_MS`] after the reply.
    pub fn bootloader_pending(&self) -> bool {
        self.bootloader
    }

    /// The link's session ended (port closed, suspend, node id forgotten):
    /// every trigger is disarmed and a waiting configuration job dropped.
    pub fn host_link_lost(&mut self) {
        self.job = None;
        self.slots = [None; MAX_GROUPS];
        if let Some(p) = self.accel.port() {
            p.job = None;
        }
        self.accel_stop();
    }

    // ------------------------------------------------------------ requests

    /// Handle one datagram that arrived at tick `at`.
    #[inline(never)]
    pub fn handle(&mut self, msg: &[u8], at: Tick, hal: &dyn SensorHal, out: &mut dyn Outbox) {
        let Ok((h, b)) = split(msg) else {
            self.bad = self.bad.saturating_add(1);
            return;
        };
        if self.bootloader {
            return;
        }
        let writes = match self.request(&h, b, at, hal, out) {
            Ok(w) => w,
            Err(e) => {
                self.bad = self.bad.saturating_add(1);
                if matches!(e, Refusal::Malformed) {
                    self.host_seen = true;
                }
                if !Received::is_topic(h.key) {
                    let seq_no = h.seq_no;
                    let key = ERROR_KEY;
                    self.put(out, &Header { key, seq_no }, false, Body::refusal(&e));
                }
                return;
            }
        };
        self.host_seen = true;
        if writes || counts(h.key) {
            self.silent_ms = 0;
            self.silent_at = hal.now();
            self.expired = false;
        }
    }

    /// `Ok(true)`: it restarts the host watch if its key does that on a
    /// write only.
    fn request(
        &mut self,
        h: &Header,
        b: &[u8],
        at: Tick,
        hal: &dyn SensorHal,
        out: &mut dyn Outbox,
    ) -> Result<bool, Refusal> {
        let mut writes = false;
        macro_rules! reply {
            ($ep:ty, $b:expr) => {
                self.reply::<$ep>(out, h, $b)
            };
        }
        match Received::of(h.key).ok_or(Refusal::UnknownKey)? {
            Received::Identify => {
                let id = self.identity();
                reply!(Identify, &id);
            }
            Received::Describe => {
                let info = self.describe();
                reply!(Describe, &info);
            }
            Received::ChipIdEp => {
                let uid_hash = identity::uid_hash(&self.id.uid);
                reply!(ChipIdEp, &ChipId { uid_hash });
            }
            Received::GetClock => {
                reply!(GetClock, &ClockSample { tick: at });
            }
            Received::HostAliveEp => {
                reply!(HostAliveEp, &ClockSample { tick: at });
            }
            Received::HaltEp => {
                self.slots = [None; MAX_GROUPS];
                self.accel_stop();
                reply!(HaltEp, &HaltAck { tick: hal.now() });
            }
            Received::ClearFaultEp => {
                self.accel_stop();
                let cleared = if self.locked_out {
                    // Said again, ahead of the answer, for a host that missed it.
                    if let Some(f) = self.fault {
                        self.queue_fault(f);
                    }
                    None
                } else {
                    self.fault.take()
                };
                self.flush_faults(out);
                let tick = hal.now();
                reply!(
                    ClearFaultEp,
                    &ClearFaultAck {
                        tick,
                        cleared,
                        watched: 0
                    }
                );
            }
            Received::GroupStopTopic => {
                // No motors: nothing to stop.
                heard::<GroupStopTopic>(b)?;
            }
            Received::GroupAliveTopic => {
                let r = heard::<GroupAliveTopic>(b)?;
                if !self.slots.iter().flatten().any(|g| g.id == r) {
                    self.alive_unmatched = self.alive_unmatched.saturating_add(1);
                }
            }
            Received::GroupJoinEp => {
                request::<GroupJoinEp>(b)?;
                let e = if self.fault.is_some() {
                    GroupError::Faulted
                } else {
                    GroupError::NoSuchMotor
                };
                reply!(GroupJoinEp, &Err(e));
            }
            Received::TriggerArmEp => {
                let r = request::<TriggerArmEp>(b)?;
                // As the full device: whatever the answer, no batch queues
                // ahead of a trigger's messages.
                self.accel_armed();
                let res = self.arm(r, hal.now());
                reply!(TriggerArmEp, &res);
            }
            Received::GroupDisarmEp => {
                let r = request::<GroupDisarmEp>(b)?;
                let ack = self.disarm(r);
                reply!(GroupDisarmEp, &ack);
            }
            Received::GroupListEp => {
                let mut l = GroupList {
                    armings: [None; MAX_WIRE_GROUPS],
                };
                for (dst, g) in l.armings.iter_mut().zip(self.slots.iter()) {
                    *dst = g.map(|g| g.id);
                }
                reply!(GroupListEp, &l);
            }
            Received::InputReadEp => {
                let none = InputLevels {
                    count: 0,
                    levels: 0,
                    configured: 0,
                    watched: 0,
                };
                reply!(InputReadEp, &none);
            }
            Received::HostTimeoutEp => {
                // The one request here that counts only when it writes.
                const {
                    let l = host_liveness(HostTimeoutEp::REQ_ID);
                    assert!(matches!(l, Some(Liveness::OnWrite)));
                }
                let r = request::<HostTimeoutEp>(b)?;
                writes = r.is_some();
                let res = self.set_host_timeout(r);
                reply!(HostTimeoutEp, &res);
            }
            Received::BootloaderEnterEp => {
                let r = request::<BootloaderEnterEp>(b)?;
                let res = self.enter_bootloader(r);
                reply!(BootloaderEnterEp, &res);
            }
            Received::EddyProbeConfigEp => {
                // An accepted job answers when it is done.
                let r = request::<EddyProbeConfigEp>(b)?;
                if let Err(e) = self.configure(h.seq_no, r) {
                    reply!(EddyProbeConfigEp, &Err(e));
                }
            }
            Received::EddyProbeStreamEp => {
                let r = request::<EddyProbeStreamEp>(b)?;
                let res = self.stream(r);
                reply!(EddyProbeStreamEp, &res);
            }
            Received::EddyProbeStatsEp => {
                let probe = request::<EddyProbeStatsEp>(b)?;
                let res = if probe == 0 {
                    Ok(self.eddy.eddy_poll.take())
                } else {
                    Err(EddyProbeError::NoSuchEddyProbe)
                };
                reply!(EddyProbeStatsEp, &res);
            }
            Received::AccelConfigEp if A::PRESENT => {
                let r = request::<AccelConfigEp>(b)?;
                if let Err(e) = self.accel_configure(h.seq_no, r) {
                    reply!(AccelConfigEp, &Err(e));
                }
            }
            Received::AccelStreamEp if A::PRESENT => {
                let r = request::<AccelStreamEp>(b)?;
                let res = self.accel_stream(r, hal.now());
                reply!(AccelStreamEp, &res);
            }
            Received::AccelConfigEp | Received::AccelStreamEp => {
                return Err(Refusal::UnknownKey);
            }
            Received::SystemInfoEp => {
                let info = SystemInfo {
                    bootloader: self.cfg.bootloader,
                    reset_cause: self.cfg.reset_cause,
                    watchdog: self.cfg.watchdog,
                    bench: false,
                };
                reply!(SystemInfoEp, &info);
            }
            Received::LinkStatsEp => {
                let mut s = hal.link_counters();
                s.rx_bad = self.bad;
                s.alive_unmatched = self.alive_unmatched;
                reply!(LinkStatsEp, &s);
            }
        }
        Ok(writes)
    }

    /// What `kiseki/describe` answers.
    pub fn describe(&self) -> DeviceInfo {
        DeviceInfo {
            schema_hash: SCHEMA_HASH,
            protocol_version: PROTOCOL_VERSION,
            board_hash: self.cfg.board_hash,
            link: self.cfg.link,
            caps: Capabilities {
                tick_rate_hz: self.cfg.tick_rate_hz,
                motion_tick_ticks: self.cfg.motion_tick_ticks,
                max_segment_order: self.cfg.max_segment_order.min(3),
                motors: 0,
                // The host refuses less, motors or not.
                queue_depth: 2,
                pins: 0,
                pin_schedule_depth: 0,
                sensors: 0,
                inputs: 0,
                groups: MAX_GROUPS as u8,
                max_message: self.cfg.max_message.max(MIN_LINK_MESSAGE as u16),
                max_steps_per_tick: self.cfg.max_steps_per_tick,
                unavailable_motors: 0,
                sensor_dma_shared: false,
                step_both_edges: false,
            },
            uid_hash: identity::uid_hash(&self.id.uid),
        }
    }

    fn set_host_timeout(&mut self, r: HostTimeoutReq) -> HostTimeoutResult {
        if let Some(t) = r {
            if let HostTimeout::Millis(ms) = t
                && !(HOST_TIMEOUT_MIN_MS..=HOST_TIMEOUT_MAX_MS).contains(&ms)
            {
                return Err(HostTimeoutError::OutOfRange);
            }
            self.timeout = t;
            self.silent_ms = 0;
        }
        Ok(self.timeout)
    }

    fn enter_bootloader(&mut self, r: BootloaderEnter) -> BootloaderResult {
        if r.magic != BOOTLOADER_MAGIC {
            return Err(BootloaderError::BadMagic);
        }
        if !self.cfg.bootloader.software_entry() {
            return Err(BootloaderError::NotSupported);
        }
        self.slots = [None; MAX_GROUPS];
        self.bootloader = true;
        Ok(BootloaderAck {
            kind: self.cfg.bootloader,
            reboot_after_ms: BOOTLOADER_REBOOT_DELAY_MS,
        })
    }

    // ------------------------------------------------------------ eddy probe

    fn configure(&mut self, seq: VarSeq, r: EddyProbeConfig) -> Result<(), EddyProbeError> {
        if self.locked_out {
            return Err(EddyProbeError::Faulted);
        }
        if r.eddy_probe != 0 {
            return Err(EddyProbeError::NoSuchEddyProbe);
        }
        eddy_probe::check(&r, self.ms)?;
        if self.watching() {
            return Err(EddyProbeError::Armed);
        }
        if self.job.is_some() {
            return Err(EddyProbeError::Busy);
        }
        self.eddy.cfg = None;
        self.eddy.latest = None;
        self.job = Some(PendingEddyProbe {
            seq,
            job: EddyProbeJob {
                eddy_probe: 0,
                cfg: r,
            },
            taken: false,
        });
        Ok(())
    }

    /// A trigger is armed. As the full device: one that has fired no longer
    /// watches.
    fn watching(&self) -> bool {
        let watching = |s: &Slot| s.trigger.is_some_and(|t| t.fired.is_none());
        self.slots.iter().flatten().any(watching)
    }

    /// The configuration to write to the chip, once.
    pub fn take_job(&mut self) -> Option<EddyProbeConfig> {
        let j = self.job.as_mut().filter(|j| !j.taken)?;
        j.taken = true;
        Some(j.job.cfg)
    }

    /// The taken job's result: answers the request.
    pub fn finish_job(&mut self, r: EddyProbeConfigResult, out: &mut dyn Outbox) {
        let Some(j) = self.job.filter(|j| j.taken) else {
            return;
        };
        self.job = None;
        self.eddy.cfg = r.ok().map(|_| j.job.cfg);
        self.eddy.latest = None;
        let h = Header {
            key: EddyProbeConfigEp::RESP_ID,
            seq_no: j.seq,
        };
        self.reply::<EddyProbeConfigEp>(out, &h, &r);
    }

    /// The configuration in force (`None`: do not sample).
    pub fn config(&self) -> Option<EddyProbeConfig> {
        self.eddy.cfg
    }

    /// A reading taken at `tick`; `poll` = the poll's duration and the
    /// longest interval between polls, µs, when it read DATA.
    pub fn sample(&mut self, tick: Tick, reading: EddyProbeReading, poll: Option<(u32, u32)>) {
        let Some(c) = self.eddy.cfg else { return };
        let tick = tick.wrapping_sub(c.sample_offset_ticks);
        self.eddy.push(EddyProbeSample { tick, reading });
        if let Some((dur, interval)) = poll {
            self.eddy.eddy_poll.record(dur, interval);
        }
    }

    fn stream(&mut self, r: EddyProbeStream) -> EddyProbeStreamResult {
        if self.locked_out {
            return Err(EddyProbeError::Faulted);
        }
        if r.eddy_probe != 0 {
            return Err(EddyProbeError::NoSuchEddyProbe);
        }
        self.eddy.decimate = r.decimate;
        self.eddy.dec_count = 0;
        self.eddy.fill = 0;
        self.eddy.dropped = 0;
        Ok(())
    }

    fn flush_batch(&mut self, now: Tick, out: &mut dyn Outbox) {
        let st = &self.eddy;
        if usize::from(st.fill) < EDDY_PROBE_BATCH_LEN {
            return;
        }
        let min = self.ms.saturating_mul(EDDY_PROBE_BATCH_MIN_MS);
        if let Some(last) = st.last_batch
            && tick_diff(now, last) >= 0
            && (tick_diff(now, last) as u32) < min
        {
            return;
        }
        let b = EddyProbeBatch {
            eddy_probe: 0,
            dropped: st.dropped,
            count: st.fill,
            samples: st.buf,
        };
        if self.publish::<EddyProbeTopic>(out, &b) {
            self.eddy.fill = 0;
            self.eddy.dropped = 0;
            self.eddy.last_batch = Some(now);
        }
    }

    // --------------------------------------------------------- accelerometer

    fn accel_state(&mut self) -> Option<&mut AccelState> {
        self.accel.port()?.accels.first_mut()
    }

    fn accel_stop(&mut self) {
        if let Some(st) = self.accel_state() {
            st.stop();
        }
    }

    /// A trigger is armed: the stream ends and its unsent batches are
    /// dropped.
    fn accel_armed(&mut self) {
        if let Some(st) = self.accel_state() {
            st.end(AccelStatus::TriggerArmed, true);
        }
    }

    fn accel_configure(&mut self, seq: VarSeq, r: AccelConfig) -> Result<(), AccelError> {
        if self.locked_out {
            return Err(AccelError::Faulted);
        }
        if r.accel != 0 {
            return Err(AccelError::NoSuchAccel);
        }
        if A::RATE_FITS.get(r.rate as usize) != Some(&true) {
            return Err(AccelError::BusShare);
        }
        let port = self.accel.port().ok_or(AccelError::NoSuchAccel)?;
        if port.job.is_some() {
            return Err(AccelError::Busy);
        }
        let st = port.accels.first_mut().ok_or(AccelError::NoSuchAccel)?;
        if st.streaming {
            return Err(AccelError::Streaming);
        }
        st.cfg = None;
        port.job = Some(PendingAccel {
            seq,
            job: AccelJob { cfg: r },
            taken: false,
        });
        Ok(())
    }

    /// The accelerometer configuration to write to the chip, once.
    pub fn take_accel_job(&mut self) -> Option<AccelConfig> {
        let j = self.accel.port()?.job.as_mut().filter(|j| !j.taken)?;
        j.taken = true;
        Some(j.job.cfg)
    }

    /// The taken accelerometer job's result: answers the request.
    pub fn finish_accel_job(&mut self, r: AccelConfigResult, out: &mut dyn Outbox) {
        let Some(port) = self.accel.port() else {
            return;
        };
        let Some(j) = port.job.filter(|j| j.taken) else {
            return;
        };
        port.job = None;
        if let Some(st) = port.accels.first_mut() {
            st.cfg = r.ok().map(|_| j.job.cfg);
        }
        let h = Header {
            key: AccelConfigEp::RESP_ID,
            seq_no: j.seq,
        };
        self.reply::<AccelConfigEp>(out, &h, &r);
    }

    fn accel_stream(&mut self, r: AccelStream, now: Tick) -> AccelStreamResult {
        let faulted = self.fault.is_some();
        let armed = self.watching();
        let limit = accel::limit_ticks(self.cfg.tick_rate_hz, r.seconds);
        let st = (if r.accel == 0 {
            self.accel_state()
        } else {
            None
        })
        .ok_or(AccelError::NoSuchAccel)?;
        if !r.on {
            st.stop();
            return Ok(());
        }
        if faulted {
            return Err(AccelError::Faulted);
        }
        if st.streaming {
            return Err(AccelError::Streaming);
        }
        if st.cfg.is_none() {
            return Err(AccelError::NotConfigured);
        }
        if r.seconds == 0 {
            return Err(AccelError::NoDuration);
        }
        if armed {
            return Err(AccelError::TriggerArmed);
        }
        st.start_in_place(r.stream, A::BATCH_MIN_TICKS, limit, now);
        Ok(())
    }

    /// The accelerometer's stream, if it runs.
    pub fn accel_run(&mut self) -> Option<AccelRun> {
        let st = self.accel_state().filter(|s| s.streaming)?;
        Some(AccelRun {
            cfg: st.cfg?,
            run: st.run,
        })
    }

    /// A stream runs.
    pub fn accel_streams(&mut self) -> bool {
        self.accel_state().is_some_and(|s| s.streaming)
    }

    /// One FIFO entry: the tick at which its read started, the entries left
    /// after it, the raw X, Y, Z bytes.
    pub fn accel_push(&mut self, tick: Tick, left: u8, raw: [u8; ACCEL_SAMPLE_BYTES]) {
        if let Some(st) = self.accel_state() {
            st.push(tick, left, raw);
        }
    }

    /// A FIFO overflow, or the end of the stream.
    pub fn accel_event(&mut self, status: AccelStatus) {
        if let Some(st) = self.accel_state() {
            st.event(status);
        }
    }

    /// The stream's part of a pass of the loop, after [`SensorDevice::poll`]:
    /// ends a stream whose host is gone, after a fault, at its time limit or
    /// with a trigger armed, and sends at most one batch, only when `quiet`
    /// (nothing is queued, [`Outbox::grant_stream`]).
    #[inline(never)]
    pub fn poll_accel(&mut self, now: Tick, quiet: bool, out: &mut dyn Outbox) {
        if !A::PRESENT {
            return;
        }
        if self.expired || self.fault.is_some() {
            self.accel_stop();
        }
        // A safeguard only: arming has ended the stream already, and none
        // starts while a trigger is armed.
        if self.watching() {
            self.accel_armed();
        }
        let min = A::BATCH_MIN_TICKS;
        let Some(st) = self.accel_state() else { return };
        st.advance(now, min);
        if !quiet {
            return;
        }
        let Some(b) = st.due(0, min) else { return };
        if self.publish::<AccelTopic>(out, &b)
            && let Some(st) = self.accel_state()
        {
            st.sent(min);
        }
    }

    // --------------------------------------------------------------- trigger

    fn snap(&self) -> EddyProbeSnap {
        EddyProbeSnap {
            stale_ticks: self.eddy.cfg.map(|c| c.stale_ticks),
            latest: self.eddy.latest,
            seq: self.eddy.seq,
        }
    }

    fn arm(&mut self, r: TriggerArm, now: Tick) -> ArmResult {
        if self.fault.is_some() {
            return Err(GroupError::Faulted);
        }
        if r.alive_ticks > MAX_PARAM_TICKS || (r.alive_ticks > 0 && r.alive_ticks < self.ms) {
            return Err(GroupError::BadParameter);
        }
        let (condition, contact) = if A::CONTACT {
            split_contact(r.condition)
        } else {
            (r.condition, None)
        };
        let TriggerCondition::EddyProbe {
            eddy_probe: 0,
            above,
            threshold,
            count,
        } = condition
        else {
            return Err(GroupError::NoSuchInput);
        };
        if count == 0 || count > EDDY_PROBE_MAX_COUNT || threshold >= 1 << 28 {
            return Err(GroupError::BadParameter);
        }
        let st = self.snap();
        let (Some(stale), Some(s)) = (st.stale_ticks, st.latest) else {
            return Err(GroupError::EddyProbeNotReady);
        };
        let v = match s.reading {
            EddyProbeReading::Far(_) if contact.is_none() => None,
            r => Some(r.value().ok_or(GroupError::EddyProbeNotReady)?),
        };
        let age = tick_diff(now, s.tick);
        if age < 0 || age as u32 > stale {
            return Err(GroupError::EddyProbeNotReady);
        }
        if v.is_some_and(|v| eddy_probe_past(v, above, threshold)) {
            return Err(GroupError::AlreadyTriggered);
        }
        if let Some(c) = contact {
            // The probe has one filter. Refused below, the arming leaves one
            // that nothing runs.
            if self
                .slots
                .iter()
                .flatten()
                .any(|g| g.trigger.is_some_and(|t| t.contact && t.fired.is_none()))
            {
                return Err(GroupError::AlreadyArmed);
            }
            self.contact.start(c, v.unwrap_or(0));
        }
        let i = self
            .slots
            .iter()
            .position(|g| g.is_some_and(|g| g.id.group == r.group.group))
            .or_else(|| self.slots.iter().position(Option::is_none))
            .ok_or(GroupError::NoSlot)?;
        let slot = self.slots.get_mut(i).ok_or(GroupError::NoSlot)?;
        if let Some(g) = slot {
            if g.id != r.group || g.trigger.is_some_and(|t| t.fired.is_some()) {
                return Err(GroupError::GroupBusy);
            }
            if g.trigger.is_some() {
                return Err(GroupError::AlreadyArmed);
            }
        }
        *slot = Some(Slot {
            id: r.group,
            trigger: Some(Armed {
                contact: contact.is_some(),
                above,
                threshold,
                count,
                run: 0,
                since: now,
                seen: st.seq,
                alive_ticks: r.alive_ticks,
                next_alive: now,
                fired: None,
            }),
            report_triggered: false,
            alive_due: false,
        });
        Ok(ArmAck { tick: now })
    }

    fn disarm(&mut self, r: GroupRef) -> DisarmAck {
        let slot = self
            .slots
            .iter_mut()
            .find(|g| g.is_some_and(|g| g.id == r))
            .and_then(Option::take);
        DisarmAck {
            triggered: slot.and_then(|g| g.trigger).and_then(|t| t.fired),
            stopped: None,
            max_lag: 0,
        }
    }

    fn run_trigger(&mut self, i: usize, now: Tick) {
        let st = self.snap();
        let Some(Some(g)) = self.slots.get_mut(i) else {
            return;
        };
        let Some(t) = g.trigger.as_mut() else { return };
        let mut fault = None;
        if t.fired.is_none() {
            let filter = (A::CONTACT && t.contact).then_some(&mut self.contact);
            match eddy_probe_check(Some(&st), now, t.above, t.threshold, filter, &mut t.seen) {
                EddyProbeCheck::Nothing => {}
                EddyProbeCheck::Below => t.run = 0,
                EddyProbeCheck::Past(tick) => {
                    if t.run == 0 {
                        t.since = tick;
                    }
                    t.run = t.run.saturating_add(1);
                    if t.run >= t.count {
                        t.fired = Some(t.since);
                        g.report_triggered = true;
                    }
                }
                EddyProbeCheck::Fault(code, detail) => fault = Some((code, detail)),
            }
        }
        if t.alive_ticks > 0 && tick_diff(now, t.next_alive) >= 0 {
            if t.fired.is_some() {
                g.report_triggered = true;
            } else {
                g.alive_due = true;
            }
            t.next_alive = t.next_alive.wrapping_add(t.alive_ticks);
            if tick_diff(now, t.next_alive) >= 0 {
                t.next_alive = now.wrapping_add(t.alive_ticks);
            }
        }
        if let Some((code, detail)) = fault {
            g.trigger = None;
            self.raise(Fault {
                source: FaultSource::EddyProbe(0),
                code,
                severity: Severity::StopMotion,
                tick: now,
                detail,
            });
        }
    }

    fn report(&mut self, i: usize, out: &mut dyn Outbox) {
        let Some(Some(g)) = self.slots.get(i).copied() else {
            return;
        };
        let mut left = g;
        if g.report_triggered
            && let Some(tick) = g.trigger.and_then(|t| t.fired)
        {
            let m = Triggered { group: g.id, tick };
            left.report_triggered = !self.publish::<TriggeredTopic>(out, &m);
        }
        if g.alive_due {
            left.alive_due = !self.publish::<TriggerAliveTopic>(out, &g.id);
        }
        if let Some(slot) = self.slots.get_mut(i) {
            *slot = Some(left);
        }
    }

    // ------------------------------------------------------------------ loop

    /// Everything the clock drives; called every pass of the loop, at least
    /// once a millisecond, after the readings of the pass were given to
    /// [`SensorDevice::sample`].
    #[inline(never)]
    pub fn poll(&mut self, now: Tick, out: &mut dyn Outbox) {
        for i in 0..MAX_GROUPS {
            self.run_trigger(i, now);
        }
        // The host watch in whole milliseconds, without a division; before
        // the reports, so nothing is reported for a host that is gone.
        while tick_diff(now, self.silent_at) >= self.ms as i32 {
            self.silent_at = self.silent_at.wrapping_add(self.ms);
            self.silent_ms = self.silent_ms.saturating_add(1);
        }
        if let HostTimeout::Millis(ms) = self.timeout
            && !self.expired
            && self.silent_ms >= ms
        {
            self.expired = true;
            self.slots = [None; MAX_GROUPS];
        }
        for i in 0..MAX_GROUPS {
            self.report(i, out);
        }
        // A fault nobody listened to waits for the next host.
        if self.host_seen {
            self.flush_faults(out);
        }
        self.flush_batch(now, out);
    }
}
