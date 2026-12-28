// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The STM32F042 image's logic as a device in a virtual-time world, for the
//! host's tests (`sensor_only.rs` here) and the machine's
//! (`kiseki-machine/tests/integration/sensor_only.rs`). What runs is the
//! image's own code: the device logic (`sensor_only`) with its codec
//! (`sensor_codec`, not postcard), the LDC1612 session (`ldc1612_poll`), the
//! transmit queue (the firmware crate's file), the bootloader request and,
//! on CAN, the CAN port; and the ADXL345 session (`accel_poll`). The chip's
//! registers, the USB framing, the LDC1612, the ADXL345 and the pace of the
//! sending ([`Sender`]) are models.

use kiseki_fw_core::sensor_codec::identity_reply;
use kiseki_fw_core::sensor_only::{SensorAccelPort, SensorDevice, SensorHal, SensorIdentity};
use kiseki_fw_core::{AccelPort, Config};
use kiseki_fw_support::accel_chip::Run;
use kiseki_fw_support::accel_poll::{self, AccelBus, AccelPoll, AccelPollLink};
use kiseki_fw_support::adxl345::Adxl345;
use kiseki_fw_support::boot::{RebootTimer, store_katapult_request};
use kiseki_fw_support::i2c::BuiltBus;
use kiseki_fw_support::ldc1612 as ldc;
use kiseki_fw_support::ldc1612_poll::{EddyPoll, Failed, PollBus, PollLink};
use kiseki_link::BlockingLink;
use kiseki_link::membus::MemCanBus;
use kiseki_proto::*;
use kiseki_sim::can::{CanDeviceLink, DeviceState};
use kiseki_time::Clock;
use std::collections::{BTreeMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};

#[path = "../../../../fw/kiseki-fw-f042/src/outbox.rs"]
#[allow(dead_code)]
mod outbox;
use outbox::TxQueue;

pub const HZ: u32 = 48_000_000;
/// One pass of the device's loop when the bus does not hold it longer.
const PASS_NS: u64 = 100_000;
/// The tick at time 0: it wraps 0.3 s later, in every test.
pub const TICK0: u32 = 0u32.wrapping_sub(HZ / 10 * 3);
pub const UID: [u8; 12] = *b"sensor-only!";
const BUILT: BuiltBus = BuiltBus {
    board_index: Some(0),
    scl: 0x16,
    sda: 0x17,
};

/// The device logic with its accelerometer. The stream's pace is that of a
/// 1 Mbit/s CAN bus on both links here; the USB image allows more.
pub type Device = SensorDevice<SensorAccelPort<'static, HZ, 1_000_000, true>>;

/// One CAN frame of a batch on the bus at 1 Mbit/s, with its stuff bits
/// (`ACCEL_CAN_BATCH_BITS` for ten), and one 64-byte USB packet, µs.
const FRAME_US: u32 = 125;
const PACKET_US: u32 = 60;

/// An ADXL345's acceleration at a device tick, raw counts.
pub type Signal = Arc<dyn Fn(u32) -> [i16; 3] + Send + Sync>;

/// The ADXL345 at the end of the bus.
pub struct Adxl {
    /// `None`: no chip, MISO is pulled up.
    pub id: Option<u8>,
    /// Real rate over nominal.
    pub pace: f64,
    pub signal: Signal,
    /// The transfer itself fails (a dead SPI peripheral).
    pub fail: bool,
    regs: [u8; 64],
    fifo: VecDeque<[i16; 3]>,
    /// When the next sample is taken.
    next: f64,
    last: u32,
    /// Samples overwritten in the full FIFO, and the most it held.
    pub lost: u32,
    pub most: usize,
    /// Samples read from it.
    pub read: u32,
}

impl Default for Adxl {
    fn default() -> Self {
        let mut a = Self {
            id: Some(adxl345::DEVID),
            pace: 1.0,
            signal: Arc::new(|_| [0, 0, 256]),
            fail: false,
            regs: [0; 64],
            fifo: VecDeque::new(),
            next: 0.0,
            last: 0,
            lost: 0,
            most: 0,
            read: 0,
        };
        a.power_up();
        a
    }
}

impl Adxl {
    /// Reset state: standby, 100 Hz.
    pub fn power_up(&mut self) {
        self.regs = [0; 64];
        self.regs[usize::from(adxl345::REG_BW_RATE)] = 0x0A;
        self.fifo.clear();
    }

    pub fn measuring(&self) -> bool {
        self.regs[usize::from(adxl345::REG_POWER_CTL)] & 8 != 0
    }

    /// Take the samples up to `now`.
    fn run(&mut self, now: u32) {
        let code = self.regs[usize::from(adxl345::REG_BW_RATE)] & 0xF;
        let hz = 3200.0 / f64::from(1u32 << (0xF - code).min(15)) * self.pace;
        let period = f64::from(HZ) / hz;
        let passed = f64::from(now.wrapping_sub(self.last));
        self.last = now;
        if !self.measuring() {
            self.next = period;
            return;
        }
        self.next -= passed;
        while self.next <= 0.0 {
            // `next` lies this far back.
            let at = now.wrapping_sub((-self.next) as u32);
            self.fifo.push_back((self.signal)(at));
            if self.fifo.len() > usize::from(adxl345::FIFO_DEPTH) {
                self.fifo.pop_front();
                self.lost += 1;
            }
            self.next += period;
        }
        self.most = self.most.max(self.fifo.len());
    }

    fn transfer(&mut self, now: u32, buf: &mut [u8]) {
        self.run(now);
        let Some(id) = self.id else {
            buf.fill(0xFF);
            return;
        };
        let reg = buf[0] & 0x3F;
        if buf[0] & 0x80 == 0 {
            self.regs[usize::from(reg)] = buf[1];
            if reg == adxl345::REG_FIFO_CTL && buf[1] & 0xC0 == 0 {
                self.fifo.clear();
            }
        } else if reg == adxl345::REG_DATAX0 {
            let s = self.fifo.pop_front().unwrap_or([i16::MIN; 3]);
            self.read += 1;
            for (b, v) in buf[1..].chunks_mut(2).zip(s) {
                b.copy_from_slice(&v.to_le_bytes());
            }
        } else {
            buf[1] = match reg {
                0 => id,
                adxl345::REG_FIFO_STATUS => self.fifo.len() as u8,
                r => self.regs[usize::from(r)],
            };
        }
    }
}

/// The transmit side: one frame at a time, and the next one only when the
/// loop looks after it, as in the image.
struct Sender {
    frame: u32,
    /// Bytes a frame carries.
    bytes: usize,
    now: Option<(Vec<u8>, usize)>,
    since: u32,
}

impl Sender {
    /// What the image's `transmit` does at tick `t`; the message it took
    /// from the queue.
    fn pump<L: BlockingLink>(
        &mut self,
        t: u32,
        q: &mut TxQueue,
        link: &mut Option<L>,
    ) -> Option<Vec<u8>> {
        if let Some((m, frames)) = &mut self.now {
            if t.wrapping_sub(self.since) < self.frame {
                return None;
            }
            self.since = t;
            *frames -= 1;
            if *frames > 0 {
                return None;
            }
            if let Some(l) = link {
                let _ = l.send(m);
            }
            self.now = None;
        }
        let m = q.front()?.to_vec();
        q.pop();
        self.since = t;
        self.now = Some((m.clone(), (m.len() + 6).div_ceil(self.bytes)));
        Some(m)
    }
}

/// The coil: its frequency now, Hz, and whether the chip flags its
/// amplitude as high.
pub type Coil = Arc<dyn Fn() -> (f64, bool) + Send + Sync>;

/// What the test does to the chip, and what it sees of the device.
pub struct Env {
    /// The conversion result, unless `coil` gives it.
    pub data: u32,
    pub coil: Option<Coil>,
    /// Conversions end.
    pub converting: bool,
    pub fail: bool,
    /// The device runs. Off: it lost its power, or hangs.
    pub running: bool,
    /// Off: its end of the link is closed (a pulled USB cable).
    pub plugged: bool,
    pub host_active: bool,
    /// `Triggered` messages the device wrote, sent or not.
    pub trips: u32,
    /// For every trip the device told, in `Triggered` or in a disarm's
    /// answer: how long after the middle of the conversion that began the
    /// run its tick lies, less half a poll, µs, with the configured offset
    /// taken as half a conversion and half a poll (what the host sends; the
    /// offset is added back and those are taken off). Infinite: no
    /// conversions that should have tripped.
    pub trip_delays: Vec<f64>,
    /// Clock of the I2C bus, kHz, and its pull-ups, as last opened.
    pub bus_mode: Option<EddyProbeBusMode>,
    /// The device reset itself for its bootloader; the request it left.
    pub bootloader: Option<u64>,
    pub adxl: Adxl,
    /// The image as it would be without sending during the probe's
    /// transfers.
    pub deaf_bus: bool,
    /// Longest time between two looks at the accelerometer while it
    /// streams, ticks.
    pub service_max: u32,
    /// Longest pass of the loop with a trigger armed, ticks.
    pub armed_pass_max: u32,
}
pub type Shared = Arc<Mutex<Env>>;

struct Chip {
    env: Shared,
    tick: u32,
    /// The end of the last conversion there to be read.
    end: u32,
    regs: BTreeMap<u8, u16>,
    /// The end of the conversion in progress.
    next: u32,
    /// The coil at the recent passes: tick, frequency, amplitude high.
    seen: VecDeque<(u32, f64, bool)>,
}

impl Chip {
    fn power_up(&mut self) {
        self.regs.clear();
        self.regs
            .insert(ldc::reg::MANUFACTURER_ID, ldc::MANUFACTURER_TI);
        self.regs.insert(ldc::reg::DEVICE_ID, ldc::DEVICE_LDC161X);
    }

    fn reg(&self, r: u8) -> u16 {
        self.regs.get(&r).copied().unwrap_or(0)
    }

    /// The reference after its divider, from the board's 24 MHz, Hz.
    fn f_ref(&self) -> f64 {
        24e6 / f64::from((self.reg(ldc::reg::clock_dividers(0)) & 0x3FF).max(1))
    }

    /// A conversion's length (SNOSCY9A, Eq. 7), ticks.
    fn conversion(&self) -> u32 {
        let cycles = f64::from(self.reg(ldc::reg::rcount(0)).max(8)) * 16.0 + 4.0;
        (cycles / self.f_ref() * f64::from(HZ)) as u32
    }

    /// The coil's frequency at tick `t`, from the passes around it.
    fn at(&self, t: u32) -> Option<(f64, bool)> {
        let since = |a: u32, b: u32| f64::from(a.wrapping_sub(b) as i32);
        let i = self.seen.iter().position(|s| since(s.0, t) >= 0.0)?;
        let b = self.seen[i];
        let a = self.seen[i.saturating_sub(1)];
        let span = since(b.0, a.0);
        let k = if span > 0.0 {
            (since(t, a.0) / span).clamp(0.0, 1.0)
        } else {
            1.0
        };
        Some((a.1 + (b.1 - a.1) * k, b.2))
    }

    /// The start of a pass: the conversions that ended by now are there to
    /// be read, the last one with its flag.
    fn convert(&mut self) {
        let (coil, data, converting) = {
            let e = self.env.lock().unwrap();
            (e.coil.clone(), e.data, e.converting)
        };
        if let Some(c) = &coil {
            let (f, high) = c();
            self.seen.push_back((self.tick, f, high));
            if self.seen.len() > 200 {
                self.seen.pop_front();
            }
        }
        let awake = self
            .regs
            .get(&ldc::reg::CONFIG)
            .is_some_and(|c| c & ldc::config_bits::SLEEP_MODE_EN == 0);
        if !awake || !converting {
            self.next = self.tick.wrapping_add(self.conversion());
            return;
        }
        let mut end = None;
        while (self.tick.wrapping_sub(self.next) as i32) >= 0 {
            end = Some(self.next);
            self.next = self.next.wrapping_add(self.conversion());
        }
        let Some(end) = end else { return };
        self.end = end;
        // The mean over the conversion, for a coil that moves evenly.
        let (data, high) = match self.at(end.wrapping_sub(self.conversion() / 2)) {
            Some((f, high)) => {
                let fin = f64::from((self.reg(ldc::reg::clock_dividers(0)) >> 12).max(1));
                let d = f / fin / self.f_ref() * f64::from(1u32 << 28);
                (d.round() as u32, high)
            }
            None => (data, false),
        };
        let flags = if high { EDDY_PROBE_STATUS_AHE } else { 0 };
        self.regs
            .insert(ldc::reg::STATUS, ldc::status::unreadconv(0) | flags);
        self.regs.insert(ldc::reg::data_msb(0), (data >> 16) as u16);
        self.regs.insert(ldc::reg::data_lsb(0), data as u16);
    }
}

/// The bus as a pass sees it; `.1` is what the image calls while it waits.
struct Bus<'a>(&'a mut Chip, &'a mut dyn FnMut(u32));

impl PollBus for Bus<'_> {
    const TICKS_PER_US: u32 = HZ / 1_000_000;
    fn now(&mut self) -> u32 {
        self.0.tick = self.0.tick.wrapping_add(4);
        self.0.tick
    }
    fn release(&mut self, _: bool) {}
    fn open(&mut self, m: EddyProbeBusMode) {
        self.0.env.lock().unwrap().bus_mode = Some(m);
    }
    fn transfer(&mut self, a: u8, w: &[u8], r: &mut [u8], us: u32) -> Result<(), Failed> {
        let from = self.0.tick;
        let res = self.0.transfer(a, w, r, us);
        let mut t = from;
        while (self.0.tick.wrapping_sub(t) as i32) > 0 {
            (self.1)(t);
            t = t.wrapping_add(20 * Self::TICKS_PER_US);
        }
        res
    }
}

impl AccelBus for Chip {
    const TICKS_PER_US: u32 = HZ / 1_000_000;
    fn now(&mut self) -> u32 {
        self.tick = self.tick.wrapping_add(4);
        self.tick
    }
    /// 3 MHz, and 4 µs of the core's around it.
    fn transfer(&mut self, buf: &mut [u8]) -> Result<(), accel_poll::Failed> {
        let env = self.env.clone();
        let mut e = env.lock().unwrap();
        if e.adxl.fail {
            self.tick = self.tick.wrapping_add(100 * 48);
            return Err(accel_poll::Failed);
        }
        self.tick = self.tick.wrapping_add(buf.len() as u32 * 128 + 4 * 48);
        e.adxl.transfer(self.tick, buf);
        Ok(())
    }
}

struct Accel<'a>(&'a mut Device, &'a mut TxQueue);
impl AccelPollLink for Accel<'_> {
    fn take_job(&mut self) -> Option<AccelConfig> {
        (self.1.free() > 0).then(|| self.0.take_accel_job())?
    }
    fn run(&mut self) -> Option<Run> {
        self.0.accel_run().map(|r| Run {
            cfg: r.cfg,
            run: r.run,
        })
    }
    fn push(&mut self, tick: u32, left: u8, raw: [u8; 6]) {
        self.0.accel_push(tick, left, raw);
    }
    fn event(&mut self, status: AccelStatus) {
        self.0.accel_event(status);
    }
    fn finish(&mut self, r: AccelConfigResult) {
        self.0.finish_accel_job(r, self.1);
    }
}

impl Chip {
    fn transfer(&mut self, _: u8, w: &[u8], r: &mut [u8], us: u32) -> Result<(), Failed> {
        let (fail, khz) = {
            let e = self.env.lock().unwrap();
            (e.fail, e.bus_mode.map_or(400, |m| u32::from(m.khz)))
        };
        if fail {
            self.tick = self.tick.wrapping_add(us * (HZ / 1_000_000));
            return Err(Failed { nack: false });
        }
        // Nine clocks a byte: the address (twice for a read) and the data.
        let bytes = (w.len() + r.len() + 1 + usize::from(!r.is_empty())) as u32;
        self.tick = self.tick.wrapping_add(bytes * 9 * (HZ / 1000 / khz));
        if r.is_empty() {
            if w[0] == ldc::reg::RESET_DEV {
                self.power_up();
            } else {
                self.regs.insert(w[0], u16::from_be_bytes([w[1], w[2]]));
            }
            return Ok(());
        }
        r.copy_from_slice(&self.reg(w[0]).to_be_bytes());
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

/// The third field: the tick a reading is stamped with. The firmware reads
/// the clock as it pushes; the bus's time in this pass counts here too.
/// The last two: where the values go for [`Trips`], and the conversion's
/// end.
struct Eddy<'a>(
    &'a mut Device,
    (bool, Option<EddyProbeConfigResult>),
    u32,
    &'a mut Vec<Option<(u32, u32)>>,
    u32,
);
impl PollLink for Eddy<'_> {
    fn take_job(&mut self) -> Option<EddyProbeConfig> {
        self.1.0.then(|| self.0.take_job())?
    }
    fn config(&self) -> Option<EddyProbeConfig> {
        self.0.config()
    }
    fn push(&mut self, r: EddyProbeReading, p: Option<(u32, u32)>) {
        let took = p.map_or(0, |(us, _)| us * (HZ / 1_000_000));
        self.3.push(match r {
            EddyProbeReading::Data(v) => Some((v, self.4)),
            _ => None,
        });
        self.0.sample(self.2.wrapping_add(took), r, p);
    }
    fn finish(&mut self, r: EddyProbeConfigResult) {
        self.1.1 = Some(r);
    }
}

/// What should have tripped when, from the conversions themselves.
#[derive(Default)]
struct Trips {
    /// Each value read and the end of its conversion; `None`: no value.
    read: Vec<Option<(u32, u32)>>,
    /// The last arming of each group, and how many values came before it.
    armed: Vec<(TriggerArm, usize)>,
    /// The group whose disarming is not answered yet.
    disarming: Option<GroupRef>,
    /// Disarm requests of armed groups.
    disarmed: usize,
}

impl Trips {
    fn request(&mut self, m: &[u8]) {
        let Ok((h, b)) = split(m) else { return };
        if h.key == TriggerArmEp::REQ_ID {
            let a: TriggerArm = decode(b).unwrap();
            self.armed.retain(|x| x.0.group != a.group);
            self.armed.push((a, self.read.len()));
        } else if h.key == GroupDisarmEp::REQ_ID {
            let g: GroupRef = decode(b).unwrap();
            self.disarmed += usize::from(self.armed.iter().any(|a| a.0.group == g));
            self.disarming = Some(g);
        }
    }

    /// The trip `m` tells of, if it does.
    fn told(&mut self, m: &[u8]) -> Option<Triggered> {
        let (h, b) = split(m).ok()?;
        if h.key == TriggeredTopic::TOPIC_ID {
            return Some(decode(b).unwrap());
        }
        if h.key != GroupDisarmEp::RESP_ID {
            return None;
        }
        let group = self.disarming.take()?;
        let tick = decode::<DisarmAck>(b).unwrap().triggered?;
        Some(Triggered { group, tick })
    }

    /// The end of the conversion that began the run `t` tells of.
    fn due(&self, t: &Triggered) -> Option<u32> {
        let (a, from) = self.armed.iter().find(|a| a.0.group == t.group)?;
        let TriggerCondition::EddyProbe {
            above,
            threshold,
            count,
            ..
        } = a.condition
        else {
            return None;
        };
        let past = |v: &Option<(u32, u32)>| {
            v.is_some_and(|(v, _)| {
                if above {
                    v >= threshold
                } else {
                    v <= threshold
                }
            })
        };
        let run = self.read[*from..]
            .windows(usize::from(count))
            .find(|w| w.iter().all(past))?;
        run[0].map(|(_, end)| end)
    }
}

struct Loop<L> {
    dev: Device,
    accel: AccelPoll<Adxl345>,
    sender: Sender,
    /// The last look at the accelerometer.
    served: Option<u32>,
    trips: Trips,
    eddy: EddyPoll,
    chip: Chip,
    out: TxQueue,
    link: Option<L>,
    reboot: RebootTimer,
    forgotten: Arc<AtomicBool>,
    alive: Arc<AtomicBool>,
}

impl<L: BlockingLink> Loop<L> {
    /// One pass, in the order of the firmware's `run` but for the sending,
    /// which comes first: a pass that the bus held up sends at its end, and
    /// that is when the next one starts. The time it took.
    fn pass(&mut self, tick: u32) -> u32 {
        self.chip.tick = tick;
        self.chip.convert();
        if !self.chip.env.lock().unwrap().plugged {
            self.link = None;
        }
        if let Some(m) = &self.sender.pump(tick, &mut self.out, &mut self.link) {
            if split(m).is_ok_and(|(h, _)| h.key == TriggeredTopic::TOPIC_ID) {
                self.chip.env.lock().unwrap().trips += 1;
            }
            if let Some(t) = self.trips.told(m) {
                let delay = match (self.trips.due(&t), self.dev.config()) {
                    (Some(end), Some(c)) => {
                        let stamp = t.tick.wrapping_add(c.sample_offset_ticks);
                        let khz = self.chip.env.lock().unwrap().bus_mode.unwrap().khz;
                        let us = f64::from(stamp.wrapping_sub(end) as i32) * 1e6 / f64::from(HZ);
                        us - f64::from(ldc::poll_us(khz)) / 2.0
                    }
                    _ => f64::INFINITY,
                };
                self.chip.env.lock().unwrap().trip_delays.push(delay);
            }
        }
        let mut ended = self.forgotten.swap(false, Ordering::Relaxed);
        if self.out.free() > 0
            && let Some(l) = &mut self.link
        {
            let mut b = [0; 255];
            match l.try_recv(&mut b) {
                Ok(Some(n)) => {
                    self.trips.request(&b[..n]);
                    self.dev.handle(&b[..n], tick, &Hal(tick), &mut self.out);
                }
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
        let end = self.chip.end;
        let armed = self.trips.armed.len() > self.trips.disarmed;
        let streams = self.dev.accel_streams() && !self.chip.env.lock().unwrap().deaf_bus;
        let mut e = Eddy(
            &mut self.dev,
            (self.out.free() > 0, None),
            tick,
            &mut self.trips.read,
            end,
        );
        let mut pump = |t| {
            if streams {
                self.sender.pump(t, &mut self.out, &mut self.link);
            }
        };
        self.eddy
            .step(&mut Bus(&mut self.chip, &mut pump), &mut e, &BUILT);
        if let Some(r) = e.1.1 {
            self.dev.finish_job(r, &mut self.out);
        }
        self.dev.poll(self.chip.tick, &mut self.out);
        let at = self.chip.tick;
        let streams = self.dev.accel_streams();
        if let Some(was) = self.served.filter(|_| streams) {
            let mut e = self.chip.env.lock().unwrap();
            e.service_max = e.service_max.max(at.wrapping_sub(was));
        }
        self.served = streams.then_some(at);
        self.accel
            .step(&mut self.chip, &mut Accel(&mut self.dev, &mut self.out));
        let quiet = self.out.is_empty();
        self.dev.poll_accel(self.chip.tick, quiet, &mut self.out);
        if armed {
            let mut e = self.chip.env.lock().unwrap();
            e.armed_pass_max = e.armed_pass_max.max(self.chip.tick.wrapping_sub(tick));
        }
        if self
            .reboot
            .due(self.dev.bootloader_pending(), self.chip.tick, HZ / 1000)
        {
            let slot = [AtomicU32::new(0), AtomicU32::new(0)];
            store_katapult_request(&slot);
            let [lo, hi] = slot.map(|w| u64::from(w.into_inner()));
            let mut e = self.chip.env.lock().unwrap();
            (e.bootloader, e.running) = (Some(hi << 32 | lo), false);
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
        // A stopped device keeps its end of the link: the host sees silence.
        let running = d.chip.env.lock().unwrap().running;
        let took = if running {
            d.pass(TICK0.wrapping_add((at * 48 / 1000) as u32))
        } else {
            0
        };
        let next = at + PASS_NS.max(u64::from(took) * 1000 / 48);
        schedule(clock, next, d);
    });
}

/// The device logic as the image sets it up.
pub fn device(can: bool, id: &str, board_hash: u64) -> Device {
    SensorDevice::new(
        Config {
            board_hash,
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
            device_id: DeviceId::new(id).unwrap(),
            firmware: FirmwareVersion::new("0.1.0").unwrap(),
            image_id: ImageId::from_u32(7),
        },
        SensorAccelPort(Box::leak(Box::new(AccelPort::new()))),
        TICK0,
    )
}

/// Run `dev` on `link` from now on.
pub fn start<L: BlockingLink + Send + 'static>(
    clock: &Clock,
    link: L,
    dev: Device,
    state: &DeviceState,
) -> Shared {
    let env = Arc::new(Mutex::new(Env {
        data: 0,
        coil: None,
        converting: true,
        fail: false,
        running: true,
        plugged: true,
        host_active: false,
        trips: 0,
        trip_delays: Vec::new(),
        bus_mode: None,
        bootloader: None,
        adxl: Adxl::default(),
        deaf_bus: false,
        service_max: 0,
        armed_pass_max: 0,
    }));
    let (frame, bytes) = if dev.describe().link == LinkKind::Can {
        (FRAME_US * 48, 7)
    } else {
        (PACKET_US * 48, 64)
    };
    let mut chip = Chip {
        env: env.clone(),
        tick: TICK0,
        end: TICK0,
        regs: BTreeMap::new(),
        next: TICK0,
        seen: VecDeque::new(),
    };
    chip.power_up();
    let d = Loop {
        dev,
        accel: AccelPoll::new(),
        sender: Sender {
            frame,
            bytes,
            now: None,
            since: TICK0,
        },
        served: None,
        trips: Trips::default(),
        eddy: EddyPoll::new(TICK0),
        chip,
        out: TxQueue::new(),
        link: Some(link),
        reboot: RebootTimer::default(),
        forgotten: state.forgotten.clone(),
        alive: state.host_alive.clone(),
    };
    schedule(clock.clone(), clock.world().unwrap().now_ns(), d);
    env
}

/// The CAN port's view of the device, with its identity.
pub fn state() -> DeviceState {
    DeviceState {
        forgotten: Arc::default(),
        host_alive: Arc::default(),
        identity: Arc::default(),
    }
}

/// Run `dev`, whose id is `id`, as a node of `bus`.
pub fn start_can(clock: &Clock, bus: &MemCanBus, dev: Device, id: &str) -> Shared {
    let s = state();
    let mut b = [0; MIN_LINK_MESSAGE];
    let n = identity_reply(&dev.identity(), &mut b);
    *s.identity.lock().unwrap() = b[..n].to_vec();
    let key = identity::discovery_key(&UID, &DeviceId::new(id).unwrap());
    let link = CanDeviceLink::new(bus.endpoint(), key, 77, s.clone(), clock.clone());
    start(clock, link, dev, &s)
}
