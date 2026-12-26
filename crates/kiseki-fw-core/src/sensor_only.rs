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
//! The encoders are the largest part of such an image, so every message
//! leaves through one non-generic function ([`SensorDevice::put`]).

use crate::eddy_probe::{self, EddyProbeState, PendingEddyProbe};
use crate::motion::{EddyProbeCheck, MAX_PARAM_TICKS, eddy_probe_check, eddy_probe_past};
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

/// An armed trigger (the only kind this device has).
#[derive(Debug, Clone, Copy)]
struct Armed {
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
pub struct SensorDevice {
    cfg: Config,
    id: SensorIdentity,
    eddy: EddyProbeState,
    job: Option<PendingEddyProbe>,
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

type Encode<'a> = &'a dyn Fn(&mut [u8]) -> Option<usize>;

fn body<T: Serialize>(b: &T, out: &mut [u8]) -> Option<usize> {
    postcard::to_slice(b, out).ok().map(|s| s.len())
}

impl SensorDevice {
    /// A device at rest, `now` being the tick of the call.
    pub fn new(cfg: Config, id: SensorIdentity, now: Tick) -> Self {
        Self {
            ms: (cfg.tick_rate_hz / 1000).max(1),
            cfg,
            id,
            eddy: EddyProbeState::new(),
            job: None,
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

    // -------------------------------------------------------------- output

    #[inline(never)]
    fn put(&mut self, out: &mut dyn Outbox, hdr: &Header, topic: bool, f: Encode<'_>) -> bool {
        let g = if topic {
            out.grant_topic()
        } else {
            out.grant()
        };
        let n = g.ok().and_then(|buf| {
            let h = hdr.write_to_slice(buf)?;
            Some(h.saturating_add(f(buf.get_mut(h..)?)?))
        });
        match n {
            Some(n) => out.commit(n),
            None => self.tx_dropped = self.tx_dropped.saturating_add(1),
        }
        n.is_some()
    }

    fn reply<T: Serialize>(&mut self, out: &mut dyn Outbox, req: &Header, key: WireKey, b: &T) {
        let seq_no = req.seq_no;
        self.put(out, &Header { key, seq_no }, false, &|o| body(b, o));
    }

    fn publish<T: Serialize>(&mut self, out: &mut dyn Outbox, key: WireKey, b: &T) -> bool {
        let seq_no = VarSeq::Seq1(self.seq);
        let ok = self.put(out, &Header { key, seq_no }, true, &|o| body(b, o));
        if ok {
            self.seq = self.seq.wrapping_add(1);
        }
        ok
    }

    fn wire_error(&mut self, out: &mut dyn Outbox, req: &Header, e: WireError) {
        self.bad = self.bad.saturating_add(1);
        self.reply(out, req, ERROR_KEY, &e);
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
            if !self.publish(out, FaultTopic::TOPIC_ID, &f) {
                break;
            }
            self.pending.rotate_left(1);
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
        let k = h.key;
        let mut writes = false;
        // `host_liveness` of the key, looked up at compile time: its table
        // holds every endpoint's path.
        let live;
        macro_rules! req {
            ($t:ty, |$r:ident| $e:expr) => {
                match decode::<$t>(b) {
                    Ok($r) => $e,
                    Err(_) => {
                        self.host_seen = true;
                        return self.wire_error(out, &h, WireError::DeserFailed);
                    }
                }
            };
        }
        macro_rules! topic {
            ($t:ty, |$r:ident| $e:expr) => {
                match decode::<$t>(b) {
                    Ok($r) => $e,
                    Err(_) => {
                        self.host_seen = true;
                        self.bad = self.bad.saturating_add(1);
                        return;
                    }
                }
            };
        }
        if k == Identify::REQ_ID {
            live = const { host_liveness(Identify::REQ_ID) };
            let id = Identity {
                protocol_version: PROTOCOL_VERSION,
                schema_hash: SCHEMA_HASH,
                build_hash: self.cfg.board_hash,
                device_id: self.id.device_id,
                firmware: self.id.firmware,
                image_id: self.id.image_id,
            };
            self.reply(out, &h, Identify::RESP_ID, &id);
        } else if k == Describe::REQ_ID {
            live = const { host_liveness(Describe::REQ_ID) };
            let info = self.describe();
            self.reply(out, &h, Describe::RESP_ID, &info);
        } else if k == ChipIdEp::REQ_ID {
            live = const { host_liveness(ChipIdEp::REQ_ID) };
            let uid_hash = identity::uid_hash(&self.id.uid);
            self.reply(out, &h, ChipIdEp::RESP_ID, &ChipId { uid_hash });
        } else if k == GetClock::REQ_ID {
            live = const { host_liveness(GetClock::REQ_ID) };
            self.reply(out, &h, GetClock::RESP_ID, &ClockSample { tick: at });
        } else if k == HostAliveEp::REQ_ID {
            live = const { host_liveness(HostAliveEp::REQ_ID) };
            self.reply(out, &h, HostAliveEp::RESP_ID, &ClockSample { tick: at });
        } else if k == HaltEp::REQ_ID {
            live = const { host_liveness(HaltEp::REQ_ID) };
            self.slots = [None; MAX_GROUPS];
            self.reply(out, &h, HaltEp::RESP_ID, &HaltAck { tick: hal.now() });
        } else if k == ClearFaultEp::REQ_ID {
            live = const { host_liveness(ClearFaultEp::REQ_ID) };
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
            self.reply(
                out,
                &h,
                ClearFaultEp::RESP_ID,
                &ClearFaultAck {
                    tick,
                    cleared,
                    watched: 0,
                },
            );
        } else if k == GroupStopTopic::TOPIC_ID {
            live = const { host_liveness(GroupStopTopic::TOPIC_ID) };
            // No motors: nothing to stop.
            topic!(GroupRef, |_r| {});
        } else if k == GroupAliveTopic::TOPIC_ID {
            live = const { host_liveness(GroupAliveTopic::TOPIC_ID) };
            topic!(GroupRef, |r| {
                if !self.slots.iter().flatten().any(|g| g.id == r) {
                    self.alive_unmatched = self.alive_unmatched.saturating_add(1);
                }
            });
        } else if k == GroupJoinEp::REQ_ID {
            live = const { host_liveness(GroupJoinEp::REQ_ID) };
            let res: JoinResult = req!(GroupJoin, |_r| Err(if self.fault.is_some() {
                GroupError::Faulted
            } else {
                GroupError::NoSuchMotor
            }));
            self.reply(out, &h, GroupJoinEp::RESP_ID, &res);
        } else if k == TriggerArmEp::REQ_ID {
            live = const { host_liveness(TriggerArmEp::REQ_ID) };
            let res = req!(TriggerArm, |r| self.arm(r, hal.now()));
            self.reply(out, &h, TriggerArmEp::RESP_ID, &res);
        } else if k == GroupDisarmEp::REQ_ID {
            live = const { host_liveness(GroupDisarmEp::REQ_ID) };
            let ack = req!(GroupRef, |r| self.disarm(r));
            self.reply(out, &h, GroupDisarmEp::RESP_ID, &ack);
        } else if k == GroupListEp::REQ_ID {
            live = const { host_liveness(GroupListEp::REQ_ID) };
            let mut l = GroupList {
                armings: [None; MAX_WIRE_GROUPS],
            };
            for (dst, g) in l.armings.iter_mut().zip(self.slots.iter()) {
                *dst = g.map(|g| g.id);
            }
            self.reply(out, &h, GroupListEp::RESP_ID, &l);
        } else if k == InputReadEp::REQ_ID {
            live = const { host_liveness(InputReadEp::REQ_ID) };
            let none = InputLevels {
                count: 0,
                levels: 0,
                configured: 0,
                watched: 0,
            };
            self.reply(out, &h, InputReadEp::RESP_ID, &none);
        } else if k == HostTimeoutEp::REQ_ID {
            live = const { host_liveness(HostTimeoutEp::REQ_ID) };
            let res = req!(HostTimeoutReq, |r| {
                writes = r.is_some();
                self.set_host_timeout(r)
            });
            self.reply(out, &h, HostTimeoutEp::RESP_ID, &res);
        } else if k == BootloaderEnterEp::REQ_ID {
            live = const { host_liveness(BootloaderEnterEp::REQ_ID) };
            let res = req!(BootloaderEnter, |r| self.enter_bootloader(r));
            self.reply(out, &h, BootloaderEnterEp::RESP_ID, &res);
        } else if k == EddyProbeConfigEp::REQ_ID {
            live = const { host_liveness(EddyProbeConfigEp::REQ_ID) };
            // An accepted job answers when it is done.
            let r = req!(EddyProbeConfig, |r| self.configure(h, r));
            if let Err(e) = r {
                let res: EddyProbeConfigResult = Err(e);
                self.reply(out, &h, EddyProbeConfigEp::RESP_ID, &res);
            }
        } else if k == EddyProbeStreamEp::REQ_ID {
            live = const { host_liveness(EddyProbeStreamEp::REQ_ID) };
            let res = req!(EddyProbeStream, |r| self.stream(r));
            self.reply(out, &h, EddyProbeStreamEp::RESP_ID, &res);
        } else if k == EddyProbeStatsEp::REQ_ID {
            live = const { host_liveness(EddyProbeStatsEp::REQ_ID) };
            let res: EddyProbeStatsResult = req!(u8, |p| if p == 0 {
                Ok(self.eddy.eddy_poll.take())
            } else {
                Err(EddyProbeError::NoSuchEddyProbe)
            });
            self.reply(out, &h, EddyProbeStatsEp::RESP_ID, &res);
        } else if k == SystemInfoEp::REQ_ID {
            live = const { host_liveness(SystemInfoEp::REQ_ID) };
            let info = SystemInfo {
                bootloader: self.cfg.bootloader,
                reset_cause: self.cfg.reset_cause,
                watchdog: self.cfg.watchdog,
                bench: false,
            };
            self.reply(out, &h, SystemInfoEp::RESP_ID, &info);
        } else if k == LinkStatsEp::REQ_ID {
            live = const { host_liveness(LinkStatsEp::REQ_ID) };
            let mut s = hal.link_counters();
            s.rx_bad = self.bad;
            s.alive_unmatched = self.alive_unmatched;
            self.reply(out, &h, LinkStatsEp::RESP_ID, &s);
        } else {
            return self.wire_error(out, &h, WireError::UnknownKey);
        }
        self.host_seen = true;
        if match live {
            Some(Liveness::Counts) => true,
            Some(Liveness::OnWrite) => writes,
            Some(Liveness::Never) | None => false,
        } {
            self.silent_ms = 0;
            self.silent_at = hal.now();
            self.expired = false;
        }
    }

    fn describe(&self) -> DeviceInfo {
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

    fn configure(&mut self, h: Header, r: EddyProbeConfig) -> Result<(), EddyProbeError> {
        if self.locked_out {
            return Err(EddyProbeError::Faulted);
        }
        if r.eddy_probe != 0 {
            return Err(EddyProbeError::NoSuchEddyProbe);
        }
        eddy_probe::check(&r, self.ms)?;
        // As the full device: a trigger that has fired no longer watches.
        let watching = |s: &Slot| s.trigger.is_some_and(|t| t.fired.is_none());
        if self.slots.iter().flatten().any(watching) {
            return Err(EddyProbeError::Armed);
        }
        if self.job.is_some() {
            return Err(EddyProbeError::Busy);
        }
        self.eddy.cfg = None;
        self.eddy.latest = None;
        self.job = Some(PendingEddyProbe {
            seq: h.seq_no,
            job: EddyProbeJob {
                eddy_probe: 0,
                cfg: r,
            },
            taken: false,
        });
        Ok(())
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
        self.reply(out, &h, EddyProbeConfigEp::RESP_ID, &r);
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
        if self.publish(out, EddyProbeTopic::TOPIC_ID, &b) {
            self.eddy.fill = 0;
            self.eddy.dropped = 0;
            self.eddy.last_batch = Some(now);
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
        let TriggerCondition::EddyProbe {
            eddy_probe: 0,
            above,
            threshold,
            count,
        } = r.condition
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
            EddyProbeReading::Far(_) => None,
            r => Some(r.value().ok_or(GroupError::EddyProbeNotReady)?),
        };
        let age = tick_diff(now, s.tick);
        if age < 0 || age as u32 > stale {
            return Err(GroupError::EddyProbeNotReady);
        }
        if v.is_some_and(|v| eddy_probe_past(v, above, threshold)) {
            return Err(GroupError::AlreadyTriggered);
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
            match eddy_probe_check(Some(&st), now, t.above, t.threshold, &mut t.seen) {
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
            left.report_triggered = !self.publish(out, TriggeredTopic::TOPIC_ID, &m);
        }
        if g.alive_due {
            left.alive_due = !self.publish(out, TriggerAliveTopic::TOPIC_ID, &g.id);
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
