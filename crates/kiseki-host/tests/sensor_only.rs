// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The sensor-only device of the STM32F042 image against the host client,
//! end to end in virtual time (`support/sensor_device.rs` says what of the
//! device is the image's own code). Z homing with it is
//! `kiseki-machine/tests/integration/sensor_only.rs`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, missing_docs)]
#![allow(clippy::indexing_slicing)]

use kiseki_fw_support::boot::KATAPULT_REQUEST;
use kiseki_fw_support::ldc1612 as ldc;
use kiseki_host::can_discovery::{BusScan, DiscoveryOptions, bring_up, reset};
use kiseki_host::contact::contact_trigger;
use kiseki_host::{Client, Event, World};
use kiseki_link::BlockingLink;
use kiseki_link::can_discovery::node_ids;
use kiseki_link::canlink::CanLink;
use kiseki_link::membus::{MemBusEnd, MemCanBus};
use kiseki_link::vlink::{VirtualLink, link_pair};
use kiseki_proto::*;
use kiseki_sim::{SimConfig, spawn_can_virtual};
use kiseki_time::Clock;
use std::time::Duration;

#[path = "support/sensor_device.rs"]
mod sensor_device;
use sensor_device::{Adxl, Device, Env, HZ, Shared, TICK0, start, start_can, state};

const FAR: u32 = 1_000_000;
const NEAR: u32 = 3_000_000;
const THRESHOLD: u32 = 2_000_000;
fn device(can: bool, lock_out: bool) -> Device {
    let mut d = sensor_device::device(can, "carto", 0x1234);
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

fn usb(lock_out: bool) -> (Clock, Client<VirtualLink>, Shared) {
    let clock = World::new(11);
    let (h, d) = link_pair(&clock, 255, 5);
    let env = start(&clock, d, device(false, lock_out), &state());
    env.lock().unwrap().data = FAR;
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
    let env = start_can(&clock, &bus, device(true, lock_out), "carto");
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
    // Both messages give the tick of the first conversion of the run: three
    // register reads (1.35 ms) after its end, give or take half a poll.
    let delays = env.lock().unwrap().trip_delays.clone();
    assert!(delays.len() > trips.len(), "{delays:?}");
    assert!(
        delays.iter().all(|d| (300.0..=2400.0).contains(d)),
        "{delays:?}"
    );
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
        let (trips, faults, _) = watch(c, 100);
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

/// `kiseki/bootloader/enter`: refused without the magic; then answered, the
/// armed trigger dropped (its keepalives end), and 100 ms later the request
/// is where Katapult looks for it and the device is gone.
fn enters_the_bootloader<L: BlockingLink>(c: &mut Client<L>, env: &Shared)
where
    L::Error: std::fmt::Debug,
{
    c.identify().unwrap();
    c.configure_eddy_probe(&config()).unwrap();
    pump_for(c, 50);
    arm(c, 1).unwrap();
    let bad = c.request::<BootloaderEnterEp>(&BootloaderEnter { magic: 1 });
    assert_eq!(bad.unwrap(), Err(BootloaderError::BadMagic));
    assert!(watch(c, 200).2 >= 8, "still armed");
    let enter = BootloaderEnter {
        magic: BOOTLOADER_MAGIC,
    };
    let ack = c.request::<BootloaderEnterEp>(&enter).unwrap().unwrap();
    assert_eq!(ack.kind, BootloaderKind::Katapult);
    assert_eq!(ack.reboot_after_ms, 100);
    watch(c, 5);
    env.lock().unwrap().data = NEAR;
    let (trips, _, alive) = watch(c, 85);
    assert!(trips.is_empty() && alive == 0, "{trips:?} {alive}");
    assert_eq!(
        env.lock().unwrap().bootloader,
        None,
        "before its reply left"
    );
    watch(c, 20);
    assert_eq!(env.lock().unwrap().bootloader, Some(KATAPULT_REQUEST));
}

#[test]
fn enters_the_bootloader_on_usb() {
    let (_clock, mut c, env) = usb(false);
    enters_the_bootloader(&mut c, &env);
}

#[test]
fn enters_the_bootloader_on_can() {
    let (clock, bus, env) = can_bus(false);
    enters_the_bootloader(&mut can_client(&clock, &bus), &env);
}

// -------------------------------------------------------------- accelerometer

const FULL_RATE: AccelConfig = AccelConfig {
    accel: 0,
    kind: AccelKind::Adxl345,
    rate: AccelRate::Hz3200,
    range: AccelRange::G16,
};

fn stream_on<L: BlockingLink>(c: &mut Client<L>, stream: u8) -> AccelStreamResult
where
    L::Error: std::fmt::Debug,
{
    let r = AccelStream {
        accel: 0,
        on: true,
        seconds: 60,
        stream,
    };
    c.request::<AccelStreamEp>(&r).unwrap()
}

/// The accelerometer's batches of the next `ms`.
fn batches<L: BlockingLink>(c: &mut Client<L>, ms: u64) -> Vec<AccelBatch>
where
    L::Error: std::fmt::Debug,
{
    // Or the device ends the stream at its host timeout.
    c.request::<HostAliveEp>(&()).unwrap();
    let end = c.clock().now() + Duration::from_millis(ms);
    let mut v = Vec::new();
    while c.clock().now() < end {
        c.pump(Duration::from_millis(1)).unwrap();
        while c.next_event().is_some() {}
        v.extend(c.take_accel());
    }
    v
}

/// 3200 Hz for 5 s with the probe sampling at 100 kHz: nothing overruns in
/// the chip, is dropped in the device or lost on the link, and the indices
/// have no gap. `pace`: the chip's real rate.
fn full_rate<L: BlockingLink>(c: &mut Client<L>, env: &Shared, pace: f64) -> Vec<AccelBatch>
where
    L::Error: std::fmt::Debug,
{
    assert!(c.request::<EddyProbeConfigEp>(&config()).unwrap().is_ok());
    env.lock().unwrap().adxl.pace = pace;
    let id = c.request::<AccelConfigEp>(&FULL_RATE).unwrap();
    assert_eq!(id, Ok(AccelChipId { devid: 0xE5 }));
    assert_eq!(stream_on(c, 9), Ok(()));
    (0..5).flat_map(|_| batches(c, 1_000)).collect()
}

fn whole(v: &[AccelBatch], env: &Shared, pace: f64) {
    let e = env.lock().unwrap();
    assert_eq!((e.adxl.lost, e.bus_mode.unwrap().khz), (0, 100));
    for (i, b) in v.iter().enumerate() {
        assert_eq!((b.status, b.dropped, b.stream), (AccelStatus::Ok, 0, 9));
        assert_eq!((b.first, b.count), ((i * 8) as u16, 8));
    }
    let want = 5.0 * 400.0 * pace;
    assert!((v.len() as f64 - want).abs() < 6.0, "{} {want}", v.len());
    println!(
        "FIFO at most {}, looked at every {} us at most",
        e.adxl.most,
        e.service_max / 48
    );
    assert!(e.adxl.most <= 16, "{}", e.adxl.most);
}

#[test]
fn full_accelerometer_rate_on_usb_beside_the_probe() {
    let (_, mut c, env) = usb(false);
    let v = full_rate(&mut c, &env, 1.0);
    whole(&v, &env, 1.0);
}

#[test]
fn full_accelerometer_rate_on_can_beside_the_probe() {
    let (clock, bus, env) = can_bus(false);
    let mut c = can_client(&clock, &bus);
    let v = full_rate(&mut c, &env, 1.0);
    whole(&v, &env, 1.0);
}

/// Why the image sends during the probe's transfers: without it CAN falls
/// behind, and the device says so.
#[test]
fn a_link_that_waits_for_the_probe_drops_samples_and_counts_them() {
    let (clock, bus, env) = can_bus(false);
    let mut c = can_client(&clock, &bus);
    env.lock().unwrap().deaf_bus = true;
    let v = full_rate(&mut c, &env, 1.0);
    let dropped: u32 = v.iter().map(|b| u32::from(b.dropped)).sum();
    assert!(dropped > 100, "{dropped}");
    // Every gap in the indices is counted.
    for w in v.windows(2) {
        let gap = w[1].first.wrapping_sub(w[0].first).wrapping_sub(8);
        assert_eq!(gap, u16::from(w[1].dropped));
    }
}

fn faults<L: BlockingLink>(c: &mut Client<L>, env: &Shared)
where
    L::Error: std::fmt::Debug,
{
    let adxl = |f: fn(&mut Adxl)| f(&mut env.lock().unwrap().adxl);
    assert!(c.request::<EddyProbeConfigEp>(&config()).unwrap().is_ok());
    let ask = |c: &mut Client<_>| c.request::<AccelConfigEp>(&FULL_RATE).unwrap();
    adxl(|a| a.id = None);
    assert_eq!(ask(c), Err(AccelError::NoChip));
    adxl(|a| a.id = Some(0x33));
    assert_eq!(ask(c), Err(AccelError::WrongChip(0x33)));
    adxl(|a| a.fail = true);
    assert_eq!(ask(c), Err(AccelError::Bus));
    assert_eq!(stream_on(c, 1), Err(AccelError::NotConfigured));
    // The probe went on through all of it.
    c.request::<EddyProbeStatsEp>(&0).unwrap().unwrap();
    pump_for(c, 200);
    let s = c.request::<EddyProbeStatsEp>(&0).unwrap().unwrap();
    assert!(s.polls > 10 && s.interval_max_us < 3_000, "{s:?}");
    adxl(|a| *a = Adxl::default());

    // Each ends a running stream, with its reason in the last batch.
    type Harm = fn(&mut Adxl);
    let ends: [(Harm, AccelStatus); 4] = [
        (|a| a.id = None, AccelStatus::Bus),
        (|a| a.fail = true, AccelStatus::Bus),
        (Adxl::power_up, AccelStatus::NotConfigured),
        (|a| a.pace = 0.01, AccelStatus::Bus),
    ];
    for (i, (harm, why)) in ends.into_iter().enumerate() {
        adxl(|a| *a = Adxl::default());
        assert!(ask(c).is_ok());
        assert_eq!(stream_on(c, i as u8), Ok(()));
        assert!(batches(c, 100).iter().all(|b| b.status == AccelStatus::Ok));
        adxl(harm);
        let v = batches(c, 100);
        assert_eq!(v.last().unwrap().status, why, "{i}");
        assert!(batches(c, 50).is_empty());
        assert!(c.request::<EddyProbeStatsEp>(&0).unwrap().unwrap().polls > 0);
    }

    // Arming ends the stream and starts none; the trigger works as without.
    adxl(|a| *a = Adxl::default());
    assert!(ask(c).is_ok());
    assert_eq!(stream_on(c, 7), Ok(()));
    batches(c, 50);
    arm(c, 1).unwrap();
    assert_eq!(stream_on(c, 8), Err(AccelError::TriggerArmed));
    let v = batches(c, 50);
    assert_eq!(v.last().unwrap().status, AccelStatus::TriggerArmed);
    assert!(!env.lock().unwrap().adxl.measuring());
    // Even a configuration beside the armed trigger holds nothing up: with
    // the chip dead a pass is one probe poll and one bounded transfer.
    env.lock().unwrap().armed_pass_max = 0;
    pump_for(c, 100);
    let alone = env.lock().unwrap().armed_pass_max / 48;
    adxl(|a| a.fail = true);
    assert_eq!(ask(c), Err(AccelError::Bus));
    adxl(|a| *a = Adxl::default());
    assert!(ask(c).is_ok());
    let beside = env.lock().unwrap().armed_pass_max / 48;
    println!("armed pass: {alone} us, {beside} us with a configuration");
    assert!(beside <= alone + 150, "{alone} {beside}");
    env.lock().unwrap().data = NEAR;
    let (trips, faults, _) = watch(c, 50);
    // Said again with every keepalive until the host disarms.
    assert!(
        !trips.is_empty() && faults.is_empty(),
        "{trips:?} {faults:?}"
    );
    disarm(c, 1);

    // The contact trigger too, with its shorter limit for a missing reading:
    // quiet while the reading rises, 1000 counts a ms, and one trip after it
    // stops at 600 ms. At 250 conversions a second: at the 500 of `config()`
    // the polls, up to 2.2 ms apart, miss some, which can look like a contact.
    c.request::<EddyProbeConfigEp>(&EddyProbeConfig {
        rcount: 5999,
        ..config()
    })
    .unwrap()
    .unwrap();
    let clock = c.clock().clone();
    let began = clock.now();
    env.lock().unwrap().coil = Some(std::sync::Arc::new(move || {
        let ms = clock.elapsed(began).as_secs_f64().min(0.6) * 1e3;
        let raw = f64::from(FAR) + 1000.0 * ms;
        (raw * 24e6 / f64::from(1u32 << 28), false)
    }));
    assert_eq!(stream_on(c, 9), Ok(()));
    batches(c, 50);
    c.request::<TriggerArmEp>(&TriggerArm {
        group: GroupRef { group: 1, seq: 2 },
        condition: contact_trigger(0, 250.0, FAR + 400_000, 4474).unwrap(),
        alive_ticks: HZ / 50,
    })
    .unwrap()
    .unwrap();
    assert!(!env.lock().unwrap().adxl.measuring());
    let left = Duration::from_millis(598).saturating_sub(c.clock().elapsed(began));
    let (trips, faults, _) = watch(c, left.as_millis() as u64);
    assert!(
        trips.is_empty() && faults.is_empty(),
        "{trips:?} {faults:?}"
    );
    let (trips, faults, _) = watch(c, 60);
    assert!(
        !trips.is_empty() && faults.is_empty(),
        "{trips:?} {faults:?}"
    );
}

#[test]
fn a_bad_accelerometer_on_usb_is_reported_and_harms_nothing() {
    let (_, mut c, env) = usb(false);
    faults(&mut c, &env);
}

#[test]
fn a_bad_accelerometer_on_can_is_reported_and_harms_nothing() {
    let (clock, bus, env) = can_bus(false);
    let mut c = can_client(&clock, &bus);
    faults(&mut c, &env);
}

/// The probe's bus failing holds the loop longest. What the FIFO then loses
/// is flagged, never silent.
#[test]
fn a_failing_probe_beside_the_stream() {
    let (_, mut c, env) = usb(false);
    full_rate(&mut c, &env, 1.0);
    env.lock().unwrap().fail = true;
    let mut v = batches(&mut c, 50);
    env.lock().unwrap().fail = false;
    v.extend(batches(&mut c, 500));

    let e = env.lock().unwrap();
    println!(
        "lost {}, looked at every {} us",
        e.adxl.lost,
        e.service_max / 48
    );
    assert_eq!(
        e.adxl.lost > 0,
        v.iter().any(|b| b.status == AccelStatus::Overflow)
    );
    assert_eq!(v.last().unwrap().status, AccelStatus::Ok);
}
