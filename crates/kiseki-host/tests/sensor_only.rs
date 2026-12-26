// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The sensor-only device of the STM32F042 image against the host client,
//! end to end in virtual time. What runs is the image's own code: the device
//! logic (`sensor_only`), the LDC1612 session (`ldc1612_poll`), the transmit
//! queue (the firmware crate's file) and, on CAN, the CAN port. The chip's
//! registers, the USB framing and the LDC1612 are models.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]
#![allow(clippy::indexing_slicing)]

use kiseki_fw_core::sensor_only::{SensorDevice, SensorHal, SensorIdentity};
use kiseki_fw_core::{Config, can_node::identity_reply};
use kiseki_fw_support::i2c::BuiltBus;
use kiseki_fw_support::ldc1612 as ldc;
use kiseki_fw_support::ldc1612_poll::{EddyPoll, Failed, PollBus, PollLink};
use kiseki_host::can_discovery::{BusScan, DiscoveryOptions, bring_up, reset};
use kiseki_host::{Client, Event, World};
use kiseki_link::BlockingLink;
use kiseki_link::can_discovery::node_ids;
use kiseki_link::canlink::CanLink;
use kiseki_link::membus::{MemBusEnd, MemCanBus};
use kiseki_link::vlink::{VirtualLink, link_pair};
use kiseki_proto::*;
use kiseki_sim::can::{CanDeviceLink, DeviceState};
use kiseki_sim::{SimConfig, spawn_can_virtual};
use kiseki_time::Clock;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

#[path = "../../../fw/kiseki-fw-f042/src/outbox.rs"]
#[allow(dead_code)]
mod outbox;
use outbox::TxQueue;

const HZ: u32 = 48_000_000;
/// One pass of the device's loop when the bus does not hold it longer.
const PASS_NS: u64 = 100_000;
/// The tick at the start: it wraps 0.3 s later, in every test.
const TICK0: u32 = 0u32.wrapping_sub(HZ / 10 * 3);
const UID: [u8; 12] = *b"sensor-only!";
const FAR: u32 = 1_000_000;
const NEAR: u32 = 3_000_000;
const THRESHOLD: u32 = 2_000_000;
const BUILT: BuiltBus = BuiltBus {
    board_index: Some(0),
    scl: 0x16,
    sda: 0x17,
};

/// What the test does to the chip, and what it sees of the device.
struct Env {
    data: u32,
    /// Conversions end.
    converting: bool,
    fail: bool,
    host_active: bool,
    /// `Triggered` messages the device wrote, sent or not.
    trips: u32,
}
type Shared = Arc<Mutex<Env>>;

struct Chip {
    env: Shared,
    tick: u32,
    regs: BTreeMap<u8, u16>,
    next: u32,
}

impl Chip {
    fn power_up(&mut self) {
        self.regs.clear();
        self.regs
            .insert(ldc::reg::MANUFACTURER_ID, ldc::MANUFACTURER_TI);
        self.regs.insert(ldc::reg::DEVICE_ID, ldc::DEVICE_LDC161X);
    }
}

impl PollBus for Chip {
    const TICKS_PER_US: u32 = HZ / 1_000_000;
    fn now(&mut self) -> u32 {
        self.tick = self.tick.wrapping_add(4);
        self.tick
    }
    fn release(&mut self, _: bool) {}
    fn open(&mut self, _: EddyProbeBusMode) {}
    fn transfer(&mut self, _: u8, w: &[u8], r: &mut [u8], us: u32) -> Result<(), Failed> {
        let (fail, data, converting) = {
            let e = self.env.lock().unwrap();
            (e.fail, e.data, e.converting)
        };
        if fail {
            self.tick = self.tick.wrapping_add(us * Self::TICKS_PER_US);
            return Err(Failed { nack: false });
        }
        // 100 kHz.
        self.tick = self
            .tick
            .wrapping_add((w.len() + r.len() + 2) as u32 * 9 * 480);
        if r.is_empty() {
            if w[0] == ldc::reg::RESET_DEV {
                self.power_up();
            } else {
                self.regs.insert(w[0], u16::from_be_bytes([w[1], w[2]]));
            }
            return Ok(());
        }
        let awake = self
            .regs
            .get(&ldc::reg::CONFIG)
            .is_some_and(|c| c & ldc::config_bits::SLEEP_MODE_EN == 0);
        if w[0] == ldc::reg::STATUS
            && awake
            && converting
            && (self.tick.wrapping_sub(self.next) as i32) >= 0
        {
            // It converts on its own clock, 1.5 ms at a time.
            while (self.tick.wrapping_sub(self.next) as i32) >= 0 {
                self.next = self.next.wrapping_add(HZ / 1000 * 3 / 2);
            }
            self.regs
                .insert(ldc::reg::STATUS, ldc::status::unreadconv(0));
            self.regs.insert(ldc::reg::data_msb(0), (data >> 16) as u16);
            self.regs.insert(ldc::reg::data_lsb(0), data as u16);
        }
        let v = self.regs.get(&w[0]).copied().unwrap_or(0);
        r.copy_from_slice(&v.to_be_bytes());
        if w[0] == ldc::reg::STATUS {
            self.regs.insert(ldc::reg::STATUS, 0);
        }
        Ok(())
    }
}

struct Hal(u32);
impl SensorHal for Hal {
    fn now(&self) -> Tick {
        self.0
    }
    fn link_counters(&self) -> LinkStats {
        LinkStats::default()
    }
}

struct Eddy<'a>(&'a mut SensorDevice, &'a mut TxQueue, u32);
impl PollLink for Eddy<'_> {
    fn take_job(&mut self) -> Option<EddyProbeConfig> {
        if self.1.free() == 0 {
            None
        } else {
            self.0.take_job()
        }
    }
    fn config(&self) -> Option<EddyProbeConfig> {
        self.0.config()
    }
    fn push(&mut self, r: EddyProbeReading, p: Option<(u32, u32)>) {
        self.0.sample(self.2, r, p);
    }
    fn finish(&mut self, r: EddyProbeConfigResult) {
        self.0.finish_job(r, self.1);
    }
}

struct Loop<L> {
    dev: SensorDevice,
    eddy: EddyPoll,
    chip: Chip,
    out: TxQueue,
    link: Option<L>,
    forgotten: Arc<AtomicBool>,
    alive: Arc<AtomicBool>,
}

impl<L: BlockingLink> Loop<L> {
    /// One pass, in the order of the firmware's `run`; the time it took.
    fn pass(&mut self, tick: u32) -> u32 {
        self.chip.tick = tick;
        let mut ended = self.forgotten.swap(false, Ordering::Relaxed);
        if self.out.free() > 0
            && let Some(l) = &mut self.link
        {
            let mut b = [0; 255];
            match l.try_recv(&mut b) {
                Ok(Some(n)) => self.dev.handle(&b[..n], tick, &Hal(tick), &mut self.out),
                Ok(None) => {}
                Err(_) => {
                    self.link = None;
                    ended = true;
                }
            }
        }
        if ended {
            self.dev.host_link_lost();
            self.out.clear();
        }
        // The reading's tick is the time it is pushed at, in the firmware;
        // here the start of the pass.
        self.eddy.step(
            &mut self.chip,
            &mut Eddy(&mut self.dev, &mut self.out, tick),
            &BUILT,
        );
        self.dev.poll(self.chip.tick, &mut self.out);
        if let Some(m) = self.out.front() {
            if split(m).is_ok_and(|(h, _)| h.key == TriggeredTopic::TOPIC_ID) {
                self.chip.env.lock().unwrap().trips += 1;
            }
            if let Some(l) = &mut self.link {
                let _ = l.send(m);
            }
            self.out.pop();
        }
        let active = self.dev.host_active();
        self.alive.store(active, Ordering::Relaxed);
        self.chip.env.lock().unwrap().host_active = active;
        self.chip.tick.wrapping_sub(tick)
    }
}

fn schedule<L: BlockingLink + Send + 'static>(clock: Clock, at: u64, mut d: Loop<L>) {
    let world = clock.world().unwrap().clone();
    world.schedule(at, move || {
        let took = d.pass(TICK0.wrapping_add((at * 48 / 1000) as u32));
        let next = at + PASS_NS.max(u64::from(took) * 1000 / 48);
        schedule(clock, next, d);
    });
}

fn device(can: bool, lock_out: bool) -> SensorDevice {
    let mut d = SensorDevice::new(
        Config {
            board_hash: 0x1234,
            link: if can { LinkKind::Can } else { LinkKind::Usb },
            tick_rate_hz: HZ,
            motion_tick_ticks: HZ / 20_000,
            max_segment_order: 3,
            max_message: 255,
            max_steps_per_tick: 1,
            bootloader: BootloaderKind::Katapult,
            reset_cause: ResetCause::default(),
            watchdog: true,
            bench: false,
        },
        SensorIdentity {
            uid: UID,
            device_id: DeviceId::new("carto").unwrap(),
            firmware: FirmwareVersion::new("0.1.0").unwrap(),
            image_id: ImageId::from_u32(7),
        },
        TICK0,
    );
    if lock_out {
        d.lock_out(Fault {
            source: FaultSource::System,
            code: FaultCode::BootCheck,
            severity: Severity::Shutdown,
            tick: TICK0,
            detail: boot_check::detail(boot_check::CRYSTAL_AFTER, 9_000),
        });
    }
    d
}

fn start<L: BlockingLink + Send + 'static>(
    clock: &Clock,
    link: L,
    dev: SensorDevice,
    state: &DeviceState,
) -> Shared {
    let env = Arc::new(Mutex::new(Env {
        data: FAR,
        converting: true,
        fail: false,
        host_active: false,
        trips: 0,
    }));
    let mut chip = Chip {
        env: env.clone(),
        tick: TICK0,
        regs: BTreeMap::new(),
        next: TICK0,
    };
    chip.power_up();
    let d = Loop {
        dev,
        eddy: EddyPoll::new(TICK0),
        chip,
        out: TxQueue::new(),
        link: Some(link),
        forgotten: state.forgotten.clone(),
        alive: state.host_alive.clone(),
    };
    schedule(clock.clone(), 0, d);
    env
}

fn state() -> DeviceState {
    DeviceState {
        forgotten: Arc::default(),
        host_alive: Arc::default(),
        identity: Arc::default(),
    }
}

fn usb(lock_out: bool) -> (Clock, Client<VirtualLink>, Shared) {
    let clock = World::new(11);
    let (h, d) = link_pair(&clock, 255, 5);
    let env = start(&clock, d, device(false, lock_out), &state());
    (clock.clone(), Client::new(h), env)
}

type CanLinks = Vec<(u8, CanLink<MemBusEnd>)>;

fn scan(clock: &Clock, bus: &MemCanBus) -> (BusScan, CanLinks) {
    bring_up(
        &mut bus.endpoint(),
        clock,
        &DiscoveryOptions::default(),
        false,
        |n| {
            let (tx, rx) = node_ids(n);
            Ok(CanLink::with_clock(bus.endpoint(), tx, rx, clock.clone()))
        },
    )
    .unwrap()
}

fn can_client(clock: &Clock, bus: &MemCanBus) -> Client<CanLink<MemBusEnd>> {
    let (scan, mut links) = scan(clock, bus);
    let id = scan.devices.first().and_then(|d| d.id());
    assert_eq!(id, Some("carto"), "{scan:?}");
    Client::new(links.remove(0).1)
}

fn can_bus(lock_out: bool) -> (Clock, MemCanBus, Shared) {
    let clock = World::new(13);
    let bus = MemCanBus::new(&clock, 13);
    bus.set_latency(Duration::from_micros(150), Duration::from_micros(50));
    let (s, dev) = (state(), device(true, lock_out));
    let mut b = [0; MIN_LINK_MESSAGE];
    let n = identity_reply(&dev.identity(), &mut b);
    *s.identity.lock().unwrap() = b[..n].to_vec();
    let key = identity::discovery_key(&UID, &DeviceId::new("carto").unwrap());
    let link = CanDeviceLink::new(bus.endpoint(), key, 77, s.clone(), clock.clone());
    let env = start(&clock, link, dev, &s);
    env.lock().unwrap().data = FAR;
    (clock, bus, env)
}

fn config() -> EddyProbeConfig {
    EddyProbeConfig {
        eddy_probe: 0,
        bus: EddyProbeBus::Board(0),
        bus_mode: EddyProbeBusMode {
            khz: 100,
            internal_pull_ups: true,
        }
        .code(),
        address: 0x2A,
        channel: 0,
        rcount: 2999,
        settlecount: 750,
        clock_dividers: 0x1001,
        idrive: 15,
        deglitch: 5,
        clock: EddyProbeClock::External,
        stale_ticks: HZ / 1000 * 26,
        sample_offset_ticks: 0,
        far_status: 0,
    }
}

fn arm<L: BlockingLink>(c: &mut Client<L>, seq: u8) -> ArmResult
where
    L::Error: std::fmt::Debug,
{
    c.request::<TriggerArmEp>(&TriggerArm {
        group: GroupRef { group: 1, seq },
        condition: TriggerCondition::EddyProbe {
            eddy_probe: 0,
            above: true,
            threshold: THRESHOLD,
            count: 2,
        },
        alive_ticks: HZ / 50,
    })
    .unwrap()
}

fn disarm<L: BlockingLink>(c: &mut Client<L>, seq: u8)
where
    L::Error: std::fmt::Debug,
{
    c.request::<GroupDisarmEp>(&GroupRef { group: 1, seq })
        .unwrap();
}

/// Take what arrives for `ms`.
fn pump_for<L: BlockingLink>(c: &mut Client<L>, ms: u64)
where
    L::Error: std::fmt::Debug,
{
    for _ in 0..ms {
        c.clock().clone().sleep(Duration::from_millis(1));
        c.pump(Duration::ZERO).unwrap();
    }
}

/// The events of `ms`, split into trips and faults.
fn watch<L: BlockingLink>(c: &mut Client<L>, ms: u64) -> (Vec<Triggered>, Vec<Fault>, usize)
where
    L::Error: std::fmt::Debug,
{
    let (mut trips, mut faults, mut alive) = (Vec::new(), Vec::new(), 0);
    pump_for(c, ms);
    for e in c.drain_events() {
        match e {
            Event::Triggered(t) => trips.push(t),
            Event::Fault(f) => faults.push(f),
            Event::TriggerAlive(_) => alive += 1,
            _ => {}
        }
    }
    (trips, faults, alive)
}

/// Identify, clock, configure, stream, arm, trigger, and every way an armed
/// trigger must fault instead of waiting on.
fn session<L: BlockingLink>(clock: &Clock, c: &mut Client<L>, env: &Shared)
where
    L::Error: std::fmt::Debug,
{
    let set = |f: &dyn Fn(&mut Env)| f(&mut env.lock().unwrap());
    let info = c.identify().unwrap();
    assert_eq!(info.board_hash, 0x1234);
    assert_eq!(info.caps.motors, 0);

    // Clock: the tick advances at the stated rate, across its wrap.
    let (s0, t0, r0) = c.clock_sample().unwrap();
    clock.sleep(Duration::from_millis(500));
    let (s1, t1, r1) = c.clock_sample().unwrap();
    let ticks = f64::from(t1.wrapping_sub(t0)) / f64::from(HZ);
    assert!(t1 < t0, "the tick did not wrap");
    let (lo, hi) = ((s1 - r0).as_secs_f64(), (r1 - s0).as_secs_f64());
    assert!(
        (lo - 2e-4..=hi + 2e-4).contains(&ticks),
        "{lo} {ticks} {hi}"
    );

    // Nothing arms on a probe that was never configured.
    assert!(arm(c, 1).is_err());
    let id = c.configure_eddy_probe(&config()).unwrap();
    assert_eq!(id.manufacturer, ldc::MANUFACTURER_TI);
    c.eddy_probe_stream(0, 2).unwrap();
    pump_for(c, 200);
    let batches = c.take_eddy_probe();
    let n: usize = batches.iter().map(|b| usize::from(b.count)).sum();
    // Every second one, as the host asks for at this poll rate (a batch
    // leaves at most every 15 ms).
    assert!((44..=50).contains(&n), "{n} samples in 200 ms");
    assert!(batches.iter().all(|b| b.dropped == 0));
    assert!(
        batches
            .iter()
            .flat_map(|b| &b.samples[..usize::from(b.count)])
            .all(|s| s.reading == EddyProbeReading::Data(FAR))
    );
    c.eddy_probe_stream(0, 0).unwrap();

    // A trigger: quiet while far, one trip soon after the coil comes near.
    c.drain_events();
    arm(c, 2).unwrap();
    let (trips, faults, alive) = watch(c, 200);
    assert!(
        trips.is_empty() && faults.is_empty(),
        "{trips:?} {faults:?}"
    );
    assert!(alive >= 8, "{alive} keepalives");
    let (_, near, _) = c.clock_sample().unwrap();
    set(&|e| e.data = NEAR);
    let (trips, faults, _) = watch(c, 100);
    // One trip, said again until the host answers.
    assert!(faults.is_empty() && !trips.is_empty(), "{faults:?}");
    assert!(trips.iter().all(|t| *t == trips[0]), "{trips:?}");
    assert_eq!(trips[0].group, GroupRef { group: 1, seq: 2 });
    let ms = trips[0].tick.wrapping_sub(near) / (HZ / 1000);
    assert!(ms <= 12, "tripped {ms} ms after the coil came near");
    disarm(c, 2);
    // Already past the threshold: refused, not armed.
    assert!(arm(c, 3).is_err());

    // The chip stops converting; the bus fails: a fault, never silence. The
    // fault clears once the readings are back, and the probe arms again.
    let stale: &dyn Fn(&mut Env) = &|e| e.converting = false;
    let broken: &dyn Fn(&mut Env) = &|e| e.fail = true;
    for (seq, code, harm) in [
        (4, FaultCode::EddyProbeStale, stale),
        (5, FaultCode::EddyProbeError, broken),
    ] {
        set(&|e| e.data = FAR);
        clock.sleep(Duration::from_millis(50));
        arm(c, seq).unwrap();
        assert_eq!(watch(c, 50).1, []);
        set(harm);
        let (trips, faults, _) = watch(c, 60);
        assert!(trips.is_empty(), "{trips:?}");
        assert_eq!(faults.first().map(|f| f.code), Some(code), "{faults:?}");
        // Near now, but the trigger is gone: no late trip.
        set(&|e| {
            e.data = NEAR;
            e.converting = true;
            e.fail = false;
        });
        assert!(watch(c, 300).0.is_empty());
        assert_eq!(c.clear_fault().unwrap().map(|f| f.code), Some(code));
        set(&|e| e.data = FAR);
        clock.sleep(Duration::from_millis(50));
        // The arming stays the group's until the host lets go of it.
        assert_eq!(arm(c, seq + 10), Err(GroupError::GroupBusy));
        disarm(c, seq);
        if c.eddy_probe_stats(0).is_err() || code == FaultCode::EddyProbeError {
            c.configure_eddy_probe(&config()).unwrap();
        }
    }

    // The host falls silent with a trigger armed: it is disarmed, without a
    // fault (no motor here), and the keepalives end, which is what stops the
    // motors' device. The coil coming near later trips nothing.
    clock.sleep(Duration::from_millis(50));
    arm(c, 6).unwrap();
    assert!(watch(c, 100).2 >= 4);
    assert!(env.lock().unwrap().host_active);
    clock.sleep(Duration::from_secs(20));
    assert!(!env.lock().unwrap().host_active);
    watch(c, 5);
    set(&|e| e.data = NEAR);
    let (trips, faults, alive) = watch(c, 300);
    assert!(
        trips.is_empty() && faults.is_empty(),
        "{trips:?} {faults:?}"
    );
    assert_eq!(alive, 0);
    // The next one works, and is left armed for the session's end.
    set(&|e| e.data = FAR);
    clock.sleep(Duration::from_millis(50));
    arm(c, 7).unwrap();
}

/// The session ended with a trigger armed: the coil coming near does not
/// trip it.
fn ended(clock: &Clock, env: &Shared) {
    clock.sleep(Duration::from_millis(20));
    let before = env.lock().unwrap().trips;
    env.lock().unwrap().data = NEAR;
    clock.sleep(Duration::from_millis(300));
    assert_eq!(env.lock().unwrap().trips, before);
}

#[test]
fn a_whole_session_on_usb() {
    let (clock, mut c, env) = usb(false);
    session(&clock, &mut c, &env);
    // The host closes the port with a trigger armed.
    drop(c);
    ended(&clock, &env);
}

#[test]
fn a_whole_session_on_can_and_the_next_one() {
    let (clock, bus, env) = can_bus(false);
    let mut c = can_client(&clock, &bus);
    session(&clock, &mut c, &env);
    // A bus reset ends the session with a trigger armed; the next host finds
    // the device again and nothing of the old trigger.
    drop(c);
    reset(
        &mut bus.endpoint(),
        &clock,
        &DiscoveryOptions::default(),
        true,
    )
    .unwrap();
    ended(&clock, &env);
    let mut c = can_client(&clock, &bus);
    c.identify().unwrap();
    assert!(watch(&mut c, 200).0.is_empty());
}

/// A crystal of the wrong frequency: the device says so and does nothing.
fn refuses<L: BlockingLink>(c: &mut Client<L>)
where
    L::Error: std::fmt::Debug,
{
    c.identify().unwrap();
    assert!(c.configure_eddy_probe(&config()).is_err());
    assert!(arm(c, 1).is_err());
    // Clearing clears nothing and says it again.
    watch(c, 20);
    assert_eq!(c.clear_fault().unwrap(), None);
    let (_, faults, _) = watch(c, 20);
    assert_eq!(faults.first().map(|f| f.code), Some(FaultCode::BootCheck));
    assert!(c.configure_eddy_probe(&config()).is_err());
}

#[test]
fn a_failed_crystal_check_on_usb_identifies_and_refuses() {
    let (_clock, mut c, _env) = usb(true);
    refuses(&mut c);
}

/// On CAN the device sends its fault right behind its identify reply:
/// bring-up keeps the device and names the fault, whether it is alone on the
/// bus or beside a healthy device, which stays as it is.
#[test]
fn a_failed_crystal_check_on_can_is_found_and_reported() {
    for beside in [false, true] {
        let (clock, bus, _env) = can_bus(true);
        let healthy = beside.then(|| {
            let cfg = SimConfig {
                device_id: DeviceId::new("main").unwrap(),
                unique_id: b"main".to_vec(),
                link: LinkKind::Can,
                ..Default::default()
            };
            spawn_can_virtual(bus.endpoint(), &clock, cfg)
        });
        let (s, mut links) = scan(&clock, &bus);
        let mut ids: Vec<_> = s.devices.iter().filter_map(|d| d.id()).collect();
        ids.sort_unstable();
        let expected: &[&str] = if beside {
            &["carto", "main"]
        } else {
            &["carto"]
        };
        assert_eq!(ids, expected, "{s:?}");
        assert!(s.collisions.is_empty(), "{s:?}");
        let [w] = s.warnings.as_slice() else {
            panic!("{:?}", s.warnings)
        };
        assert!(
            w.starts_with("device `carto` reported a fault: BootCheck, locked out until reset: "),
            "{w}"
        );
        assert!(w.contains("crystal"), "{w}");
        let mut client = |id: &str| {
            let node = s.with_id(id)[0].node.unwrap();
            let i = links.iter().position(|(n, _)| *n == node).unwrap();
            Client::new(links.remove(i).1)
        };
        refuses(&mut client("carto"));
        if let Some(d) = healthy {
            let mut c = client("main");
            c.identify().unwrap();
            assert_eq!(watch(&mut c, 20).1, []);
            d.stop().unwrap();
        }
    }
}
