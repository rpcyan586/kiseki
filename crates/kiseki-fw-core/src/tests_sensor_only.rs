// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The sensor-only device against the full device with no motors: both get
//! the same messages, readings and ticks, and must say the same.
extern crate std;
use super::*;
use crate::sensor_only::{SensorAccelPort, SensorDevice, SensorHal, SensorIdentity};
use std::boxed::Box;
use std::vec::Vec;

/// 1 MHz device clock: a tick is 1 µs, a loop pass 1 ms.
const HZ: u32 = 1_000_000;
const MS: u32 = 1_000;

/// The full device's link half.
type Core = link::LinkCore<0, 2, 0>;
/// The link's bit rate, for the accelerometer's share of it.
const BITS: u32 = 1_000_000;

#[derive(Debug)]
struct Mock(Tick, AccelPort);

fn mock(now: Tick) -> Mock {
    Mock(now, AccelPort::new())
}

fn accel_port() -> SensorAccelPort<'static, HZ, BITS, true> {
    SensorAccelPort(Box::leak(Box::new(AccelPort::new())))
}
impl Clock for Mock {
    fn now(&self) -> Tick {
        self.0
    }
}
impl Pins for Mock {
    fn pin_count(&self) -> u8 {
        0
    }
    fn toggle(&mut self, _pin: u8) {}
}
impl StepOutput for Mock {
    fn step(&mut self, _motor: u8, _steps: i32) {}
}
impl DeviceIdentity for Mock {}
impl EddyProbes for Mock {
    const EDDY_PROBE: bool = true;
    fn eddy_probe_count(&self) -> u8 {
        1
    }
}
impl Thermal for Mock {}
impl crate::Leds for Mock {}
impl crate::Accelerometers for Mock {
    const ACCEL: bool = true;
    fn accel_count(&self) -> u8 {
        1
    }
    fn accel_port(&mut self) -> Option<&mut AccelPort> {
        Some(&mut self.1)
    }
    fn accel_bus_bit_rate(&self) -> u32 {
        BITS
    }
}
impl crate::LoadCells for Mock {}
impl Sensors for Mock {
    fn sensor_count(&self) -> u8 {
        0
    }
    fn read(&mut self, _s: u8) -> u16 {
        0
    }
}
impl SensorHal for Mock {
    fn now(&self) -> Tick {
        self.0
    }
    fn link_counters(&self) -> LinkStats {
        LinkStats::default()
    }
}

/// What a device sent; `full` refuses topics.
#[derive(Default)]
struct Out {
    sent: Vec<Vec<u8>>,
    full: bool,
}
impl Outbox for Out {
    fn grant(&mut self) -> Result<&mut [u8], OutboxFull> {
        self.sent.push(std::vec![0; 255]);
        Ok(self.sent.last_mut().unwrap())
    }
    fn grant_topic(&mut self) -> Result<&mut [u8], OutboxFull> {
        if self.full {
            Err(OutboxFull)
        } else {
            self.grant()
        }
    }
    fn grant_stream(&mut self) -> Result<&mut [u8], OutboxFull> {
        if self.sent.is_empty() {
            self.grant_topic()
        } else {
            Err(OutboxFull)
        }
    }
    fn commit(&mut self, len: usize) {
        self.sent.last_mut().unwrap().truncate(len);
    }
}
impl Out {
    /// Key, reply sequence (0 for a topic) and body, in a fixed order: the
    /// two devices may order the topics of one pass differently.
    fn take(&mut self) -> Vec<(u8, Vec<u8>)> {
        let mut v: Vec<_> = self
            .sent
            .drain(..)
            .map(|m| {
                let (h, b) = split(&m).unwrap();
                (h.key.0, b.to_vec())
            })
            .collect();
        v.sort();
        v
    }
}

fn config() -> Config {
    Config {
        board_hash: 7,
        link: LinkKind::Can,
        tick_rate_hz: HZ,
        motion_tick_ticks: MS,
        max_segment_order: 3,
        max_message: 64,
        max_steps_per_tick: 1,
        bootloader: BootloaderKind::Katapult,
        reset_cause: ResetCause::default(),
        watchdog: true,
        bench: false,
    }
}

fn msg<T: Serialize>(key: WireKey, b: &T) -> Vec<u8> {
    let mut buf = std::vec![0u8; 255];
    let h = Header {
        key,
        seq_no: VarSeq::Seq1(9),
    };
    let n = encode_with_header(&mut buf, &h, b).unwrap();
    buf.truncate(n);
    buf
}

struct Pair {
    full: Device<Mock, 0, 2, 0>,
    small: SensorDevice<SensorAccelPort<'static, HZ, BITS, true>>,
    now: Tick,
    fo: Out,
    so: Out,
    /// Every message both sent.
    log: Vec<(u8, Vec<u8>)>,
}

impl Pair {
    fn new(start: Tick) -> Self {
        let id = SensorIdentity {
            uid: [3; 12],
            device_id: DeviceIdentity::device_id(&mock(0)),
            firmware: DeviceIdentity::firmware_version(&mock(0)),
            image_id: DeviceIdentity::image_id(&mock(0)),
        };
        Self {
            full: Device::new(mock(start), config()),
            small: SensorDevice::new(config(), id, accel_port(), start),
            now: start,
            fo: Out::default(),
            so: Out::default(),
            log: Vec::new(),
        }
    }

    fn same(&mut self, what: &str) -> Vec<(u8, Vec<u8>)> {
        let (a, b) = (self.fo.take(), self.so.take());
        assert_eq!(
            a, b,
            "{what} at {}: full device, sensor-only device",
            self.now
        );
        self.log.extend(a.iter().cloned());
        a
    }

    fn send<T: Serialize>(&mut self, key: WireKey, b: &T) -> Vec<(u8, Vec<u8>)> {
        self.raw(&msg(key, b))
    }

    fn raw(&mut self, m: &[u8]) -> Vec<(u8, Vec<u8>)> {
        self.full.handle(m, &mut self.fo);
        self.small
            .handle(m, self.now, &mock(self.now), &mut self.so);
        self.same("reply")
    }

    fn ask<T: Serialize, R: for<'a> serde::Deserialize<'a>>(&mut self, key: WireKey, b: &T) -> R {
        let r = self.send(key, b);
        assert_eq!(r.len(), 1, "one reply: {r:?}");
        decode(&r[0].1).unwrap()
    }

    /// One millisecond, with a reading taken at its end.
    fn pass(&mut self, r: Option<EddyProbeReading>) {
        self.now = self.now.wrapping_add(MS);
        self.full.hal_mut().0 = self.now;
        if let Some(r) = r {
            self.full.eddy_probe_sample(0, self.now, r);
            self.small.sample(self.now, r, None);
        }
        self.full.poll(&mut self.fo);
        let was = self.small.host_active();
        self.small.poll(self.now, &mut self.so);
        if was && !self.small.host_active() {
            // The pass in which the host timeout runs out: the full device
            // may still send a keepalive or a trip, this one does not.
            let gone = [TriggerAliveTopic::TOPIC_ID, TriggeredTopic::TOPIC_ID];
            self.fo
                .sent
                .retain(|m| !gone.contains(&split(m).unwrap().0.key));
        }
        // Nothing else waits when a batch is asked for; the full device may
        // look for one in its rotation too, at another time.
        self.same("pass");
        assert_eq!(self.full.fault(), self.small.fault());
        assert_eq!(self.full.host_active(), self.small.host_active());
    }

    /// The accelerometer's part of a pass: `n` entries read, `events`, then
    /// the batches that go out.
    /// With `quiet` false something else waits in both queues.
    fn accel(&mut self, n: u8, event: Option<AccelStatus>, quiet: bool) {
        let run = self.small.accel_run();
        assert_eq!(
            Core::accel_run(&mut self.full.hal, 0),
            run,
            "at {}",
            self.now
        );
        if let Some(e) = event {
            Core::accel_event(&mut self.full.hal, 0, e);
            self.small.accel_event(e);
        }
        for i in 0..n {
            let raw = [i, n, self.now as u8, 0, 0xFF, 0x80];
            Core::accel_push(&mut self.full.hal, 0, self.now, n - 1 - i, raw);
            self.small.accel_push(self.now, n - 1 - i, raw);
        }
        if !quiet {
            self.fo.sent.push(msg(GetClock::REQ_ID, &()));
            self.so.sent.push(msg(GetClock::REQ_ID, &()));
        }
        let lp = self.full.sh.link();
        self.full
            .l
            .flush_accel_batches(&mut self.full.hal, &lp, self.now, &mut self.fo);
        self.small.poll_accel(self.now, quiet, &mut self.so);
        self.same("batches");
        assert_eq!(
            Core::accel_run(&mut self.full.hal, 0),
            self.small.accel_run()
        );
    }

    fn finish_accel(&mut self, r: AccelConfigResult) {
        assert_eq!(
            Core::take_accel_job(&mut self.full.hal).map(|j| j.cfg),
            self.small.take_accel_job()
        );
        self.full
            .l
            .finish_accel_job(&mut self.full.hal, r, &mut self.fo);
        self.small.finish_accel_job(r, &mut self.so);
        self.same("accelerometer's configuration result");
    }

    fn configure(&mut self) {
        assert!(self.send(EddyProbeConfigEp::REQ_ID, &eddy_cfg()).is_empty());
        self.finish(Ok(EddyProbeChipId {
            manufacturer: 0x5449,
            device: 0x3055,
        }));
    }

    fn finish(&mut self, r: EddyProbeConfigResult) {
        assert_eq!(
            self.full.take_eddy_probe_job().map(|j| j.cfg),
            self.small.take_job()
        );
        self.full.finish_eddy_probe_job(r, &mut self.fo);
        self.small.finish_job(r, &mut self.so);
        self.same("configuration result");
    }

    fn arm(&mut self, seq: u8, threshold: u32, count: u8, alive_ticks: u32) -> ArmResult {
        self.ask(
            TriggerArmEp::REQ_ID,
            &TriggerArm {
                group: GroupRef { group: 1, seq },
                condition: TriggerCondition::EddyProbe {
                    eddy_probe: 0,
                    above: true,
                    threshold,
                    count,
                },
                alive_ticks,
            },
        )
    }

    fn arm_contact(&mut self, group: u8, seq: u8, condition: TriggerCondition) -> ArmResult {
        self.ask(
            TriggerArmEp::REQ_ID,
            &TriggerArm {
                group: GroupRef { group, seq },
                condition,
                alive_ticks: 0,
            },
        )
    }

    /// A reading every 4 ms.
    fn reading(&mut self, v: u32) {
        for _ in 0..3 {
            self.pass(None);
        }
        self.pass(DATA(v));
    }

    fn sent(&self, key: WireKey) -> usize {
        self.log.iter().filter(|m| m.0 == key.0).count()
    }
}

fn eddy_cfg() -> EddyProbeConfig {
    EddyProbeConfig {
        eddy_probe: 0,
        bus: EddyProbeBus::Board(0),
        bus_mode: 0,
        address: 0x2A,
        channel: 0,
        rcount: 2999,
        settlecount: 750,
        clock_dividers: 0x2001,
        idrive: 15,
        clock: EddyProbeClock::External,
        deglitch: 5,
        sample_offset_ticks: 25,
        stale_ticks: 20 * MS,
        far_status: EDDY_PROBE_STATUS_AHE,
    }
}

const DATA: fn(u32) -> Option<EddyProbeReading> = |v| Some(EddyProbeReading::Data(v));

#[test]
fn requests_and_refusals_are_the_full_devices() {
    let mut p = Pair::new(500);
    for k in [
        ClearFaultEp::REQ_ID,
        GetClock::REQ_ID,
        HostAliveEp::REQ_ID,
        GroupListEp::REQ_ID,
    ] {
        p.send(k, &());
    }
    p.send(InputReadEp::REQ_ID, &());
    p.send(SystemInfoEp::REQ_ID, &());
    p.send(HaltEp::REQ_ID, &Halt);
    p.send(WireKey(250), &());
    p.raw(&[]);
    // The two mocks differ in the chip's unique id only.
    let caps = |o: &mut Out| decode::<DeviceInfo>(&o.take()[0].1).unwrap().caps;
    let m = msg(Describe::REQ_ID, &());
    p.full.handle(&m, &mut p.fo);
    p.small.handle(&m, p.now, &mock(p.now), &mut p.so);
    assert_eq!(caps(&mut p.fo), caps(&mut p.so));
    // Truncated bodies.
    for k in [
        TriggerArmEp::REQ_ID,
        EddyProbeConfigEp::REQ_ID,
        HostTimeoutEp::REQ_ID,
    ] {
        p.send(k, &());
    }
    p.send(LinkStatsEp::REQ_ID, &());
    for t in [
        None,
        Some(HostTimeout::Millis(999)),
        Some(HostTimeout::Millis(1000)),
        Some(HostTimeout::Off),
    ] {
        p.send(HostTimeoutEp::REQ_ID, &t);
    }
    p.send(
        GroupJoinEp::REQ_ID,
        &GroupJoin {
            group: GroupRef { group: 1, seq: 1 },
            motors: 1,
            keepalive_ticks: 0,
        },
    );
    p.send(GroupAliveTopic::TOPIC_ID, &GroupRef { group: 1, seq: 1 });
    // Every register check of the configuration.
    let edits: [fn(&mut EddyProbeConfig); 12] = [
        |c| c.eddy_probe = 1,
        |c| c.address = 0x80,
        |c| c.channel = 2,
        |c| c.rcount = 8,
        |c| c.settlecount = 3,
        |c| c.clock_dividers = 0x0001,
        |c| c.clock_dividers = 0x2C01,
        |c| c.idrive = 32,
        |c| c.deglitch = 2,
        |c| c.far_status = u16::MAX,
        |c| c.stale_ticks = MS - 1,
        |c| c.sample_offset_ticks = u32::MAX,
    ];
    for e in edits {
        let mut c = eddy_cfg();
        e(&mut c);
        let r: EddyProbeConfigResult = p.ask(EddyProbeConfigEp::REQ_ID, &c);
        assert!(r.is_err(), "{c:?}");
    }
    assert_eq!(p.arm(1, 100, 1, 0), Err(GroupError::EddyProbeNotReady));
    assert!(p.send(EddyProbeConfigEp::REQ_ID, &eddy_cfg()).is_empty());
    let busy: EddyProbeConfigResult = p.ask(EddyProbeConfigEp::REQ_ID, &eddy_cfg());
    assert_eq!(busy, Err(EddyProbeError::Busy));
    p.finish(Err(EddyProbeError::NoChip));
    p.configure();
    p.pass(DATA(10));
    for (threshold, count, alive) in [
        (100, 0, 0),
        (100, 255, 0),
        (1 << 28, 1, 0),
        (100, 1, 5),
        (100, 1, u32::MAX),
        (5, 1, 0),
    ] {
        assert!(p.arm(1, threshold, count, alive).is_err());
    }
    assert!(p.arm(1, 100, 1, 0).is_ok());
    assert_eq!(p.arm(1, 100, 1, 0), Err(GroupError::AlreadyArmed));
    assert_eq!(p.arm(2, 100, 1, 0), Err(GroupError::GroupBusy));
    let armed: EddyProbeConfigResult = p.ask(EddyProbeConfigEp::REQ_ID, &eddy_cfg());
    assert_eq!(armed, Err(EddyProbeError::Armed));
    p.send(GroupListEp::REQ_ID, &());
    p.send(BootloaderEnterEp::REQ_ID, &BootloaderEnter { magic: 1 });
    p.send(
        BootloaderEnterEp::REQ_ID,
        &BootloaderEnter {
            magic: BOOTLOADER_MAGIC,
        },
    );
    assert!(p.small.bootloader_pending());
    assert!(
        p.send(GetClock::REQ_ID, &()).is_empty(),
        "nothing after the bootloader request"
    );
}

#[test]
fn a_run_past_the_threshold_fires_at_its_first_sample() {
    let mut p = Pair::new(0);
    p.configure();
    p.pass(DATA(10));
    p.arm(1, 100, 3, 0).unwrap();
    for v in [150, 160, 50, 150] {
        p.pass(DATA(v));
    }
    let first = p.now - 25;
    p.pass(None);
    p.pass(DATA(151));
    assert_eq!(p.sent(TriggeredTopic::TOPIC_ID), 0);
    p.pass(DATA(152));
    let t = p
        .log
        .iter()
        .find(|m| m.0 == TriggeredTopic::TOPIC_ID.0)
        .unwrap();
    assert_eq!(decode::<Triggered>(&t.1).unwrap().tick, first);
    assert_eq!(p.arm(1, 1000, 3, 0), Err(GroupError::GroupBusy));
    let d: DisarmAck = p.ask(GroupDisarmEp::REQ_ID, &GroupRef { group: 1, seq: 1 });
    assert_eq!(d.triggered, Some(first));
}

#[test]
fn stale_and_failed_readings_fault_an_armed_trigger_across_the_tick_wrap() {
    for bad in [
        None,
        Some(EddyProbeReading::Bus),
        Some(EddyProbeReading::Status(0x2000)),
    ] {
        let mut p = Pair::new(0u32.wrapping_sub(10 * MS));
        p.send(GetClock::REQ_ID, &());
        p.configure();
        p.pass(DATA(10));
        p.arm(1, 100, 1, 2 * MS).unwrap();
        p.pass(bad);
        for _ in 0..25 {
            p.pass(None);
        }
        assert_eq!(p.sent(FaultTopic::TOPIC_ID), 1, "{bad:?}");
        assert!(p.sent(TriggerAliveTopic::TOPIC_ID) >= 1);
        assert_eq!(p.arm(1, 100, 1, 0), Err(GroupError::Faulted));
        p.send(ClearFaultEp::REQ_ID, &());
        p.pass(DATA(10));
        assert!(p.arm(1, 100, 1, 0).is_ok());
    }
}

#[test]
fn a_silent_host_and_a_lost_link_disarm() {
    let mut p = Pair::new(77);
    p.configure();
    p.pass(DATA(10));
    p.send(HostTimeoutEp::REQ_ID, &Some(HostTimeout::Millis(1000)));
    p.arm(1, 100, 1, 0).unwrap();
    for i in 0..1010 {
        // Reads do not hold the session.
        if i % 100 == 0 {
            p.send(GetClock::REQ_ID, &());
        }
        p.pass(DATA(10));
    }
    assert!(!p.small.host_active());
    for _ in 0..3 {
        p.pass(DATA(500));
    }
    assert_eq!(p.sent(TriggeredTopic::TOPIC_ID), 0);
    p.send(HostAliveEp::REQ_ID, &());
    p.pass(DATA(10));
    assert!(p.small.host_active());
    p.arm(1, 100, 1, 0).unwrap();
    p.send(EddyProbeConfigEp::REQ_ID, &eddy_cfg());
    p.full.cancel_eddy_probe_job();
    p.full.host_link_lost();
    p.small.host_link_lost();
    p.pass(DATA(500));
    assert_eq!(p.sent(TriggeredTopic::TOPIC_ID), 0);
    p.send(GroupListEp::REQ_ID, &());
}

#[test]
fn a_lock_out_refuses_everything_and_is_said_again() {
    let mut p = Pair::new(0);
    let f = Fault {
        source: FaultSource::System,
        code: FaultCode::BootCheck,
        severity: Severity::StopMotion,
        tick: 0,
        detail: 3,
    };
    p.small.lock_out(f);
    let mut o = Out::default();
    p.small
        .handle(&msg(GetClock::REQ_ID, &()), 0, &mock(0), &mut o);
    p.small.poll(MS, &mut o);
    assert_eq!(
        o.take()
            .iter()
            .filter(|m| m.0 == FaultTopic::TOPIC_ID.0)
            .count(),
        1
    );
    p.small
        .handle(&msg(ClearFaultEp::REQ_ID, &()), MS, &mock(MS), &mut o);
    let r = o.take();
    assert_eq!(r.len(), 2, "the fault again, and the answer");
    let ack = r.iter().find(|m| m.0 == ClearFaultEp::RESP_ID.0).unwrap();
    assert_eq!(decode::<ClearFaultAck>(&ack.1).unwrap().cleared, None);
    assert_eq!(p.small.fault(), Some(f));
}

/// The contact trigger at 249.98 readings a second (`kiseki_host::contact`
/// pins the same coefficients) and a fall of 800 Hz on a probe with a 12 MHz
/// reference and a FIN divider of 4.
fn contact(from: u32, drop: u16) -> TriggerCondition {
    TriggerCondition::EddyContact {
        eddy_probe: 0,
        drop,
        from,
        first: eddy_contact_pack(-30228, 14152),
        second: eddy_contact_pack(-21786, 9328),
    }
}
const HZ_800: u16 = 1515;

/// Descents recorded on a Sovol Zero, cold and with a hot bed, at 1, 3 and 5
/// mm/s, with and without a contact. One crosses the readings around 6 MHz,
/// where the probe stands still for a moment (docs/eddy-probe.md, "Contact
/// trigger"). Whatever the reading it looks from, the trigger fires pressed
/// by less than 0.1 mm, and never above the bed.
#[test]
fn recorded_descents_fire_at_the_contact_and_not_above_the_bed() {
    let dir = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../data/test-data/eddy-descents"
    );
    let (mut touched, mut free) = (0, 0);
    for f in std::fs::read_dir(dir).unwrap() {
        let f = f.unwrap().path();
        let text = std::fs::read_to_string(&f).unwrap();
        let head = |k: &str| {
            text.lines()
                .find_map(|l| l.strip_prefix("# ")?.strip_prefix(k)?.strip_prefix('='))
                .unwrap()
        };
        let bed: Option<f64> = head("contact").parse().ok();
        let rows: Vec<(f64, u32)> = text
            .lines()
            .filter_map(|l| l.split_once(','))
            .filter_map(|(z, v)| Some((z.parse().ok()?, v.parse().ok()?)))
            .collect();
        for from_z in [1.4, 0.5] {
            let from = rows.iter().find(|r| r.0 <= from_z).unwrap().1;
            let mut p = Pair::new(0);
            p.configure();
            p.reading(rows[0].1);
            p.arm_contact(1, 1, contact(from, HZ_800)).unwrap();
            let fired = rows[1..].iter().find(|r| {
                p.reading(r.1);
                p.sent(TriggeredTopic::TOPIC_ID) > 0
            });
            let pressed = fired.map(|r| bed.unwrap_or(f64::NAN) - r.0);
            std::println!("{:?} from {from_z}: {pressed:?}", f.file_name().unwrap());
            assert_eq!(p.sent(FaultTopic::TOPIC_ID), 0);
            match bed {
                Some(_) => {
                    assert!((0.0..0.1).contains(&pressed.unwrap()), "{f:?} {pressed:?}");
                    touched += 1;
                }
                None => {
                    assert!(fired.is_none(), "{f:?} {fired:?}");
                    free += 1;
                }
            }
        }
    }
    assert!(touched >= 8 && free >= 4, "{touched} {free}");
}

#[test]
fn the_contact_trigger_looks_from_its_reading_on() {
    // Rises by 1000 a reading, stands still from `stop` on.
    let run = |from: u32, stop: u32| {
        let mut p = Pair::new(0);
        p.configure();
        let at = |i: u32| DATA(100_000 + 1000 * i.min(stop));
        p.pass(at(0));
        p.arm_contact(1, 1, contact(from, 271)).unwrap();
        (1..400).find(|&i| {
            let EddyProbeReading::Data(v) = at(i).unwrap() else {
                unreachable!()
            };
            p.reading(v);
            p.sent(TriggeredTopic::TOPIC_ID) > 0
        })
    };
    let n = run(200_000, 200).unwrap();
    assert!((201..220).contains(&n), "{n}");
    // It stands still before the reading it looks from: never.
    assert_eq!(run(320_000, 200), None);
    // The filter still answers to the start of the move.
    assert!(run(110_000, 200).unwrap() < 200);
}

/// The output peaks when the rise grows and falls when it shrinks again. Each
/// is less than the trigger's fall, the two together are more: the peak does
/// not outlast the output's next rise through zero.
#[test]
fn the_contact_trigger_forgets_an_earlier_peak() {
    let mut p = Pair::new(0);
    p.configure();
    let mut v = 100_000;
    p.pass(DATA(v));
    p.arm_contact(1, 1, contact(200_000, 900)).unwrap();
    for (n, rise) in [(200, 1000), (100, 1500), (200, 1000)] {
        for _ in 0..n {
            v += rise;
            p.reading(v);
        }
    }
    assert_eq!(p.sent(TriggeredTopic::TOPIC_ID), 0);
    assert_eq!(p.sent(FaultTopic::TOPIC_ID), 0);
}

/// Readings missed in a row reach the filter as a jump. At 250 a second one
/// passes and two fault: the limit is half the threshold trigger's.
#[test]
fn the_contact_trigger_faults_on_two_missed_readings() {
    let run = |missed: u32, c: TriggerCondition| {
        let mut p = Pair::new(0);
        p.configure();
        p.pass(DATA(100_000));
        p.arm_contact(1, 1, c).unwrap();
        for i in 1..200 {
            if (150..150 + missed).contains(&i) {
                for _ in 0..4 {
                    p.pass(None);
                }
            } else {
                p.reading(100_000 + 1000 * i);
            }
        }
        assert_eq!(p.sent(TriggeredTopic::TOPIC_ID), 0);
        p.sent(FaultTopic::TOPIC_ID)
    };
    // The full scale of `drop`: this is about the readings, not the filter.
    let c = contact(400_000, u16::MAX);
    assert_eq!((run(0, c), run(1, c), run(2, c)), (0, 0, 1));
    let threshold = TriggerCondition::EddyProbe {
        eddy_probe: 0,
        above: true,
        threshold: 400_000,
        count: 1,
    };
    assert_eq!(run(2, threshold), 0);
}

#[test]
fn the_contact_trigger_is_refused_and_faults_as_the_threshold() {
    let mut p = Pair::new(0);
    p.configure();
    let c = contact(1000, HZ_800);
    assert_eq!(p.arm_contact(1, 1, c), Err(GroupError::EddyProbeNotReady));
    // "Far" is no reading to it.
    p.pass(Some(EddyProbeReading::Far(EDDY_PROBE_STATUS_AHE)));
    assert_eq!(p.arm_contact(1, 1, c), Err(GroupError::EddyProbeNotReady));
    p.pass(DATA(1000));
    assert_eq!(p.arm_contact(1, 1, c), Err(GroupError::AlreadyTriggered));
    p.pass(DATA(10));
    for bad in [contact(1000, 0), contact(1 << 28, HZ_800)] {
        assert_eq!(p.arm_contact(1, 1, bad), Err(GroupError::BadParameter));
    }
    p.arm_contact(1, 1, c).unwrap();
    // One filter: refused in either group, and the first one runs on.
    assert_eq!(p.arm_contact(1, 1, c), Err(GroupError::AlreadyArmed));
    assert_eq!(p.arm_contact(2, 1, c), Err(GroupError::AlreadyArmed));
    p.send(GroupDisarmEp::REQ_ID, &GroupRef { group: 1, seq: 1 });
    p.arm_contact(2, 1, c).unwrap();
    p.send(GroupDisarmEp::REQ_ID, &GroupRef { group: 2, seq: 1 });
    for (i, bad) in [
        None,
        Some(EddyProbeReading::Bus),
        Some(EddyProbeReading::Status(0x2000)),
        Some(EddyProbeReading::Far(EDDY_PROBE_STATUS_AHE)),
    ]
    .into_iter()
    .enumerate()
    {
        p.pass(DATA(10));
        p.arm_contact(1, 2 + i as u8, c).unwrap();
        p.pass(bad);
        for _ in 0..25 {
            p.pass(None);
        }
        assert_eq!(p.sent(FaultTopic::TOPIC_ID), i + 1, "{bad:?}");
        // The reading itself faults, not the silence after it.
        let code = if bad.is_some() {
            FaultCode::EddyProbeError
        } else {
            FaultCode::EddyProbeStale
        };
        assert_eq!(p.small.fault().unwrap().code, code, "{bad:?}");
        assert_eq!(p.sent(TriggeredTopic::TOPIC_ID), 0);
        p.pass(DATA(10));
        assert_eq!(p.arm_contact(1, 99, c), Err(GroupError::Faulted));
        p.send(ClearFaultEp::REQ_ID, &());
        p.send(
            GroupDisarmEp::REQ_ID,
            &GroupRef {
                group: 1,
                seq: 2 + i as u8,
            },
        );
    }
}

/// Random readings, gaps, thresholds, refused topics and streams.
#[test]
fn random_reading_sequences_decide_alike() {
    let mut x = 0x9E37_79B9u32;
    let mut rnd = move |n: u32| {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        x % n
    };
    let (mut fired, mut faults, mut batches) = (0, 0, 0);
    for case in 0..300u32 {
        let mut p = Pair::new(rnd(u32::MAX));
        p.configure();
        p.send(
            EddyProbeStreamEp::REQ_ID,
            &EddyProbeStream {
                eddy_probe: 0,
                decimate: rnd(4) as u16,
            },
        );
        for i in 0..200u32 {
            if i % 40 == 1 {
                let g = GroupRef {
                    group: 1,
                    seq: (i / 40) as u8,
                };
                let above = case % 2 == 0;
                p.send(
                    TriggerArmEp::REQ_ID,
                    &TriggerArm {
                        group: g,
                        condition: if rnd(2) == 0 {
                            // Any coefficients: they need not make sense.
                            TriggerCondition::EddyContact {
                                eddy_probe: 0,
                                drop: 1 << rnd(16),
                                from: 500 + rnd(500),
                                first: rnd(u32::MAX),
                                second: rnd(u32::MAX),
                            }
                        } else {
                            TriggerCondition::EddyProbe {
                                eddy_probe: 0,
                                above,
                                threshold: if above { 700 + rnd(300) } else { rnd(300) },
                                count: 1 + rnd(4) as u8,
                            }
                        },
                        alive_ticks: rnd(3) * 4 * MS,
                    },
                );
            }
            if i % 40 == 39 {
                p.send(
                    GroupDisarmEp::REQ_ID,
                    &GroupRef {
                        group: 1,
                        seq: (i / 40) as u8,
                    },
                );
                p.send(ClearFaultEp::REQ_ID, &());
            }
            let full = rnd(10) == 0;
            (p.fo.full, p.so.full) = (full, full);
            let r = match rnd(400) {
                0 => Some(EddyProbeReading::Bus),
                1 => Some(EddyProbeReading::Status(0x2000)),
                2..=9 => Some(EddyProbeReading::Far(EDDY_PROBE_STATUS_AHE)),
                10..=150 => None,
                _ => DATA(rnd(1000)),
            };
            p.pass(r);
        }
        fired += p.sent(TriggeredTopic::TOPIC_ID);
        faults += p.sent(FaultTopic::TOPIC_ID);
        batches += p.sent(EddyProbeTopic::TOPIC_ID);
    }
    assert!(
        fired > 100 && faults > 20 && batches > 100,
        "{fired} {faults} {batches}"
    );
}

/// Every request in any state, on three groups of which two fit, with link
/// loss, host loss, late and failed jobs, refused topics and malformed
/// bodies: 375,000 operations.
#[test]
fn random_operations_on_two_triggers() {
    let mut x = 0x1234_5679u32;
    let mut rnd = move |n: u32| {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        x % n
    };
    let ok = Ok(EddyProbeChipId {
        manufacturer: 1,
        device: 2,
    });
    let noise = [
        TriggerArmEp::REQ_ID,
        GroupDisarmEp::REQ_ID,
        HostTimeoutEp::REQ_ID,
        EddyProbeStreamEp::REQ_ID,
        EddyProbeStatsEp::REQ_ID,
        AccelConfigEp::REQ_ID,
        AccelStreamEp::REQ_ID,
        GroupJoinEp::REQ_ID,
        GroupStopTopic::TOPIC_ID,
        GroupAliveTopic::TOPIC_ID,
    ];
    let (mut trips, mut full_slots) = (0, 0);
    let mut ended = [0u32; 6];
    let mut answers = std::collections::BTreeSet::new();
    for case in 0..1500u32 {
        let mut p = Pair::new(rnd(u32::MAX));
        if case % 5 != 0 {
            p.configure();
        }
        p.send(HostTimeoutEp::REQ_ID, &Some(HostTimeout::Millis(1000)));
        let mut last = DATA(10);
        for _ in 0..250u32 {
            let g = GroupRef {
                group: rnd(3) as u8,
                seq: rnd(3) as u8,
            };
            match rnd(42) {
                0..=5 => {
                    let r: ArmResult = p.ask(
                        TriggerArmEp::REQ_ID,
                        &TriggerArm {
                            group: g,
                            condition: if rnd(3) == 0 {
                                contact(rnd(1000), 1 + rnd(20) as u16)
                            } else {
                                TriggerCondition::EddyProbe {
                                    eddy_probe: 0,
                                    above: rnd(2) == 0,
                                    threshold: rnd(1000),
                                    count: 1 + rnd(3) as u8,
                                }
                            },
                            alive_ticks: rnd(3) * 3 * MS,
                        },
                    );
                    full_slots += u32::from(r == Err(GroupError::NoSlot));
                }
                6..=8 => {
                    let d: DisarmAck = p.ask(GroupDisarmEp::REQ_ID, &g);
                    trips += u32::from(d.triggered.is_some());
                }
                9 => drop(p.send(HaltEp::REQ_ID, &Halt)),
                10..=11 => drop(p.send(ClearFaultEp::REQ_ID, &())),
                12 => drop(p.send(GroupListEp::REQ_ID, &())),
                13 => drop(p.send(GroupStopTopic::TOPIC_ID, &g)),
                14 => {
                    p.send(GroupAliveTopic::TOPIC_ID, &g);
                    p.send(LinkStatsEp::REQ_ID, &());
                }
                15 => {
                    // Refused, left waiting, or done, perhaps a pass later.
                    if p.send(EddyProbeConfigEp::REQ_ID, &eddy_cfg()).is_empty() && rnd(4) != 0 {
                        if rnd(3) == 0 {
                            p.pass(last);
                        }
                        p.finish(if rnd(4) == 0 {
                            Err(EddyProbeError::Bus)
                        } else {
                            ok
                        });
                    }
                }
                // A job left waiting, unless its link is gone.
                16 => p.finish(Err(EddyProbeError::NoChip)),
                17 => {
                    p.full.cancel_eddy_probe_job();
                    Core::cancel_accel_job(&mut p.full.hal);
                    p.full.host_link_lost();
                    p.small.host_link_lost();
                }
                18 => {
                    let decimate = rnd(3) as u16;
                    p.send(
                        EddyProbeStreamEp::REQ_ID,
                        &EddyProbeStream {
                            eddy_probe: 0,
                            decimate,
                        },
                    );
                }
                19 => drop(p.send(EddyProbeStatsEp::REQ_ID, &(rnd(2) as u8))),
                20 if rnd(8) == 0 => {
                    for _ in 0..1005 {
                        p.pass(last);
                    }
                }
                21 => {
                    let mut m = msg(noise[rnd(10) as usize], &());
                    m.extend((0..rnd(14)).map(|_| rnd(6) as u8));
                    p.raw(&m);
                }
                22 => drop(p.send(HostAliveEp::REQ_ID, &())),
                23..=24 => {
                    let c = AccelConfig {
                        accel: u8::from(rnd(12) == 0),
                        kind: AccelKind::ALL[rnd(2) as usize],
                        rate: [AccelRate::Hz800, AccelRate::Hz1600, AccelRate::Hz3200]
                            [rnd(3) as usize],
                        range: AccelRange::G8,
                    };
                    let a = p.send(AccelConfigEp::REQ_ID, &c);
                    if a.is_empty() && rnd(5) != 0 {
                        p.finish_accel(if rnd(5) == 0 {
                            Err(AccelError::NoChip)
                        } else {
                            Ok(AccelChipId { devid: 0xE5 })
                        });
                    }
                    answers.extend(a.into_iter().map(|x| x.1));
                }
                25 => p.finish_accel(Err(AccelError::WrongChip(3))),
                26..=29 => {
                    let r = AccelStream {
                        accel: u8::from(rnd(12) == 0),
                        on: rnd(5) != 0,
                        seconds: rnd(3) as u16,
                        stream: rnd(256) as u8,
                    };
                    let a = p.send(AccelStreamEp::REQ_ID, &r);
                    answers.extend(a.into_iter().map(|x| x.1));
                }
                _ => {}
            }
            let full = rnd(8) == 0;
            (p.fo.full, p.so.full) = (full, full);
            last = match rnd(300) {
                0 => Some(EddyProbeReading::Bus),
                1 => Some(EddyProbeReading::Status(0x2000)),
                2..=9 => Some(EddyProbeReading::Far(EDDY_PROBE_STATUS_AHE)),
                10..=110 => None,
                _ => DATA(rnd(1000)),
            };
            p.pass(last);
            let event = match rnd(60) {
                0 => Some(AccelStatus::Bus),
                1 => Some(AccelStatus::NotConfigured),
                2..=5 => Some(AccelStatus::Overflow),
                _ => None,
            };
            p.accel([0, 0, 3, 8, 32][rnd(5) as usize], event, rnd(6) != 0);
            // Now and then the readings stop for longer than they may.
            if rnd(120) == 0 {
                for _ in 0..22 {
                    p.pass(None);
                }
            }
        }
        for (k, b) in &p.log {
            if *k == AccelTopic::TOPIC_ID.0 {
                let b: AccelBatch = decode(b).unwrap();
                ended[b.status as usize] += 1;
            }
        }
    }
    assert!(trips > 300 && full_slots > 100, "{trips} {full_slots}");
    // Every way a stream goes on or ends but its time limit (below), and
    // every refusal this device has.
    ended[AccelStatus::TimeLimit as usize] = 99;
    assert!(ended.iter().all(|n| *n > 20), "{ended:?}");
    for e in [
        AccelError::NoSuchAccel,
        AccelError::Busy,
        AccelError::NotConfigured,
        AccelError::Streaming,
        AccelError::Faulted,
        AccelError::NoDuration,
        AccelError::TriggerArmed,
    ] {
        let r: Result<(), AccelError> = Err(e);
        let mut b = [0; 8];
        let b = postcard::to_slice(&r, &mut b).unwrap().to_vec();
        assert!(answers.contains(&b), "{e:?} never answered");
    }
}

#[test]
fn a_stream_ends_at_its_time_limit() {
    let mut p = Pair::new(0u32.wrapping_sub(500 * MS));
    p.send(
        AccelConfigEp::REQ_ID,
        &AccelConfig {
            accel: 0,
            kind: AccelKind::Adxl345,
            rate: AccelRate::Hz3200,
            range: AccelRange::G16,
        },
    );
    p.finish_accel(Ok(AccelChipId { devid: 0xE5 }));
    let on = AccelStream {
        accel: 0,
        on: true,
        seconds: 2,
        stream: 5,
    };
    assert_eq!(
        p.ask::<_, AccelStreamResult>(AccelStreamEp::REQ_ID, &on),
        Ok(())
    );
    let mut ms = 0;
    while p.small.accel_streams() {
        if ms % 100 == 0 {
            p.send(HostAliveEp::REQ_ID, &());
        }
        p.pass(None);
        p.accel(3, None, true);
        ms += 1;
        assert!(ms < 3_000);
    }
    // The last batches wait for their turn.
    for _ in 0..50 {
        p.pass(None);
        p.accel(0, None, true);
    }
    assert_eq!(ms, 2_000);
    let (_, last) = p
        .log
        .iter()
        .rfind(|(k, _)| *k == AccelTopic::TOPIC_ID.0)
        .unwrap();
    let last: AccelBatch = decode(last).unwrap();
    assert_eq!((last.status, last.stream), (AccelStatus::TimeLimit, 5));
}

/// The compile-time form gives the full device's pace.
#[test]
fn the_batch_pace_is_the_full_devices() {
    for hz in [1, 48_000_000, 170_000_000, u32::MAX] {
        for bus in [0, 1, 125_000, 500_000, 1_000_000, u32::MAX] {
            assert_eq!(
                crate::accel::const_batch_min_ticks(hz, bus),
                crate::accel::batch_min_ticks(hz, bus)
            );
        }
    }
}
