// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Simulated thermal hardware: heater plants (`kiseki_thermal::plant`),
//! thermistor dividers producing ADC codes through the same divider maths
//! the host inverts, seeded ADC noise, fans on PWM outputs, and fault injection.

use kiseki_thermal::plant::{Plant, PlantParams};
use kiseki_thermal::sensor::{Divider, SensorModel};

/// One simulated ADC channel.
#[derive(Debug, Clone)]
pub struct SimChannelSpec {
    /// The divider on the board (its `oversample` is ignored: the device
    /// sums conversions itself), or an RTD converter, which delivers a
    /// reading per [`RTD_CYCLE_S`].
    pub divider: SensorModel,
    /// Plant whose sensor this channel reads (`None`: ambient).
    pub plant: Option<usize>,
}

/// Longest cycle of the firmware's MAX31865 driver, s: it bounds the
/// readings' pace from below.
pub const RTD_CYCLE_S: f64 = 0.083;

/// Cycles in a row a converter's fault bits stand before the driver
/// publishes the end of the scale (the driver's `FAULT_CYCLES`).
const RTD_FAULT_CYCLES: u32 = 2;

/// Where an RTD channel's driver is.
#[derive(Debug, Clone, Copy, Default)]
struct RtdPace {
    /// Cycles finished since boot.
    cycles: u64,
    /// Finished with the fault bits set, in a row.
    faulted: u32,
    /// The next cycle sets the chip up again and reads nothing.
    set_up: bool,
}

/// What the simulated device's thermal side has.
#[derive(Debug, Clone, Default)]
pub struct SimThermalSpec {
    /// Plants.
    pub plants: Vec<PlantParams>,
    /// Channels of the report (`kiseki_board::rtd::Channels`).
    pub channels: Vec<SimChannelSpec>,
    /// Heater outputs in board order: the plant each one heats.
    pub heaters: Vec<Option<usize>>,
    /// PWM outputs in board order: the plants the fan on each one cools.
    pub pwm_outputs: Vec<Vec<usize>>,
    /// ADC noise, uniform ± this many codes.
    pub noise_codes: f64,
    /// Noise seed.
    pub seed: u64,
}

/// A fault injected on a channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChannelFault {
    /// Sensor open (reads full scale on a pull-up divider).
    Open,
    /// Sensor shorted (reads 0).
    Short,
    /// The ADC stalls, or the converter is silent (no new conversions).
    Stalled,
    /// An RTD converter loses its registers once (a power dip): the cycle
    /// that finds them wrong and the next one, which sets it up, give
    /// nothing. Clears itself; an ADC channel takes no notice.
    Reset,
}

/// State of the simulated thermal hardware (shared with the test).
#[derive(Debug, Clone)]
pub struct SimThermal {
    /// Spec.
    pub spec: SimThermalSpec,
    /// Plants (inspect temperatures; set `detached` to inject a sensor
    /// falling off its block).
    pub plants: Vec<Plant>,
    /// Heater output levels as driven by the device.
    pub heater_on: Vec<bool>,
    /// PWM output levels as driven by the device.
    pub pwm_on: Vec<bool>,
    /// Injected: heater switch shorted (heats whatever the device drives).
    pub stuck_on: Vec<bool>,
    /// Injected: heater wire open (never heats).
    pub disconnected: Vec<bool>,
    /// Per plant: heat from outside the heater outputs, as a fraction of
    /// the plant's `power` (0..1), e.g. stepper drivers warming an
    /// electronics bay. Set by tests.
    pub ext_heat: Vec<f64>,
    /// Injected: the fan on a PWM output is dead (never cools).
    pub fan_failed: Vec<bool>,
    /// Injected channel faults.
    pub channel_fault: Vec<Option<ChannelFault>>,
    /// The device called the power cut-off hook (PS-ON / safety relay):
    /// from then on no heater gets power, stuck or not.
    pub power_cut: bool,
    /// Times the hook was called.
    pub cutoffs: u32,
    /// Seconds simulated (device clock, nominal rate).
    pub time: f64,
    /// Time of each heater's level changes, for duty measurements:
    /// accumulated on-seconds per heater.
    pub heater_on_secs: Vec<f64>,
    rtd: Vec<RtdPace>,
    rng: u64,
}

impl SimThermal {
    /// At ambient.
    pub fn new(spec: SimThermalSpec) -> Self {
        let n = spec.heaters.len();
        let f = spec.pwm_outputs.len();
        let c = spec.channels.len();
        Self {
            plants: spec.plants.iter().map(|p| Plant::new(*p)).collect(),
            ext_heat: vec![0.0; spec.plants.len()],
            heater_on: vec![false; n],
            pwm_on: vec![false; f],
            stuck_on: vec![false; n],
            disconnected: vec![false; n],
            fan_failed: vec![false; f],
            channel_fault: vec![None; c],
            power_cut: false,
            cutoffs: 0,
            time: 0.0,
            heater_on_secs: vec![0.0; n],
            rtd: vec![RtdPace::default(); c],
            rng: spec.seed | 1,
            spec,
        }
    }

    /// Advance to `t` seconds with the current output levels.
    pub fn advance(&mut self, t: f64) {
        let dt = t - self.time;
        if dt <= 0.0 {
            return;
        }
        self.time = t;
        for (pi, plant) in self.plants.iter_mut().enumerate() {
            let mut u = self.ext_heat.get(pi).copied().unwrap_or(0.0);
            for (h, &p) in self.spec.heaters.iter().enumerate() {
                if p != Some(pi) {
                    continue;
                }
                let driven = self.heater_on[h] || self.stuck_on[h];
                if driven && !self.disconnected[h] && !self.power_cut {
                    u = 1.0;
                }
            }
            let mut f = 0.0f64;
            for (fi, cools) in self.spec.pwm_outputs.iter().enumerate() {
                if cools.contains(&pi) && self.pwm_on[fi] && !self.fan_failed[fi] {
                    f = 1.0;
                }
            }
            plant.step(dt, u, f);
        }
        for (h, on) in self.heater_on.iter().enumerate() {
            if *on {
                self.heater_on_secs[h] += dt;
            }
        }
    }

    fn noise(&mut self) -> f64 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        ((self.rng >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0) * self.spec.noise_codes
    }

    /// Channel `ch` is an RTD converter's.
    pub fn is_rtd(&self, ch: usize) -> bool {
        let spec = self.spec.channels.get(ch);
        spec.is_some_and(|c| matches!(c.divider, SensorModel::Rtd(_)))
    }

    /// The reading the driver of an RTD channel published since the last
    /// call, if any: the first cycle after boot only sets the chip up.
    fn rtd_reading(&mut self, ch: usize) -> Option<u16> {
        let done = (self.time / RTD_CYCLE_S) as u64;
        let fault = self.channel_fault.get(ch).copied().flatten();
        let pace = self.rtd.get_mut(ch)?;
        if done <= pace.cycles {
            return None;
        }
        let first = pace.cycles == 0;
        pace.cycles = done;
        if first || fault == Some(ChannelFault::Stalled) || std::mem::take(&mut pace.set_up) {
            return None;
        }
        if fault == Some(ChannelFault::Reset) {
            pace.set_up = true;
            if let Some(f) = self.channel_fault.get_mut(ch) {
                *f = None;
            }
            return None;
        }
        if let Some(f) = fault {
            pace.faulted += 1;
            let end = if f == ChannelFault::Open {
                kiseki_thermal::sensor::RTD_RAW_FULL as u16
            } else {
                0
            };
            return (pace.faulted >= RTD_FAULT_CYCLES).then_some(end);
        }
        pace.faulted = 0;
        let t = self.channel_temp(ch);
        // Two raw units per code, noise in codes.
        let raw = self.spec.channels.get(ch)?.divider.raw(t) + 2.0 * self.noise();
        Some(((raw / 2.0).round() * 2.0).clamp(0.0, kiseki_thermal::sensor::RTD_RAW_FULL) as u16)
    }

    /// Cycles of the converter on channel `ch` the device has taken so far:
    /// one more at the poll that takes a reading.
    pub fn rtd_cycles(&self, ch: usize) -> u64 {
        self.rtd.get(ch).map_or(0, |p| p.cycles)
    }

    /// What the sensor on channel `ch` is at, °C.
    fn channel_temp(&self, ch: usize) -> f64 {
        let plant = self.spec.channels.get(ch).and_then(|c| c.plant);
        match plant.and_then(|p| self.plants.get(p)) {
            Some(p) => p.sensor,
            None => self.spec.plants.first().map_or(22.0, |p| p.ambient),
        }
    }

    /// One conversion of channel `ch` now (an RTD converter: its driver's
    /// reading, if there is a new one).
    pub fn convert(&mut self, ch: usize) -> Option<u16> {
        let SensorModel::Divider(divider) = self.spec.channels.get(ch)?.divider.clone() else {
            return self.rtd_reading(ch);
        };
        let full = f64::from((1u32 << divider.bits.min(16)) - 1);
        match self.channel_fault.get(ch).copied().flatten() {
            Some(ChannelFault::Open) => return Some(full as u16),
            Some(ChannelFault::Short) => return Some(0),
            Some(ChannelFault::Stalled) => return None,
            Some(ChannelFault::Reset) | None => {}
        }
        let t = self.channel_temp(ch);
        let one = Divider {
            oversample: 1,
            ..divider
        };
        let mean = one.raw(t) + 0.5;
        let code = (mean + self.noise()).floor().clamp(0.0, full);
        Some(code as u16)
    }

    /// Sensor temperature of the plant heater `h` heats.
    pub fn heater_temp(&self, h: usize) -> Option<f64> {
        let p = (*self.spec.heaters.get(h)?)?;
        self.plants.get(p).map(|p| p.sensor)
    }
}
