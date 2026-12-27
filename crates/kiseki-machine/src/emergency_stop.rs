// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Emergency stop buttons (`emergency-stop`). The device with the button
//! watches it and stops itself (`docs/protocol.md` "Inputs"); the host stops
//! the other devices, tells the machine's owner, and refuses a recover while
//! a button is held.

use crate::MachineError;
use crate::machine::{Inner, Lost};
use kiseki_config::PrinterConfig;
use kiseki_host::relay::HubLink;
use kiseki_host::trigger::Device;
use kiseki_proto::Fault;
use std::sync::{Arc, Mutex, PoisonError};

/// Who asked for an emergency stop the machine reports to its owner
/// ([`crate::Machine::set_stop_notice`]).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StopBy {
    /// `M112` in G-code.
    Gcode,
    /// The button of this name.
    Button(String),
}

/// Told of an emergency stop from inside the machine
/// ([`crate::Machine::set_stop_notice`]). Must not block.
pub type StopNotice = Arc<dyn Fn(StopBy) + Send + Sync>;

/// The owner's notice; a stop from before it was installed waits for it (the
/// devices are watched from the end of the bring-up).
#[derive(Default)]
pub(crate) struct Notice(Mutex<(Option<StopNotice>, Option<StopBy>)>);

impl Notice {
    pub(crate) fn set(&self, notice: Option<StopNotice>) {
        let waiting = {
            let mut g = self.0.lock().unwrap_or_else(PoisonError::into_inner);
            g.0.clone_from(&notice);
            if notice.is_some() { g.1.take() } else { None }
        };
        if let (Some(tell), Some(by)) = (notice, waiting) {
            tell(by);
        }
    }

    pub(crate) fn tell(&self, by: StopBy) {
        let notice = {
            let mut g = self.0.lock().unwrap_or_else(PoisonError::into_inner);
            if g.0.is_none() {
                g.1 = Some(by.clone());
            }
            g.0.clone()
        };
        if let Some(tell) = notice {
            tell(by);
        }
    }
}

/// End what device `dev` watches for an earlier session (`watched`, from the
/// answer to its `ClearFault`): the config may not have the button any more,
/// and one still held raises its fault again in the middle of the bring-up.
/// Returns the fault it raised so meanwhile, cleared.
pub(crate) fn unwatch(
    dev: &mut Device<HubLink>,
    dname: &str,
    watched: u32,
) -> Result<Option<Fault>, MachineError> {
    let err = |source| MachineError::Device {
        device: dname.to_string(),
        source,
    };
    for i in (0..32u8).filter(|i| watched & (1 << i) != 0) {
        dev.client.configure_input(i, None).map_err(err)?;
    }
    let again = dev.client.clear_fault().map_err(err)?;
    // Reported with the faults cleared at bring-up; a button of this session
    // still held raises it anew once it is watched.
    let _ = dev.client.take_stop_pressed();
    Ok(again)
}

/// Have device `di` watch its buttons, those it does not watch yet.
pub(crate) fn watch_buttons(
    dev: &mut Device<HubLink>,
    cfg: &PrinterConfig,
    di: usize,
) -> Result<(), MachineError> {
    let dname = &cfg.devices[di].name;
    let err = |source| MachineError::Device {
        device: dname.clone(),
        source,
    };
    let mut inputs = inputs(cfg, di).peekable();
    if inputs.peek().is_none() {
        return Ok(());
    }
    let watched = dev.client.read_inputs().map_err(err)?.watched;
    for input in inputs.filter(|i| watched & bit(i.index) == 0) {
        crate::machine::configure_input(dev, dname, input, Some(input.active_high))?;
    }
    Ok(())
}

/// The bit of input `index` in a device's masks (none past 31, which the
/// bring-up refuses).
fn bit(index: u8) -> u32 {
    1u32.checked_shl(u32::from(index)).unwrap_or(0)
}

fn inputs(cfg: &PrinterConfig, di: usize) -> impl Iterator<Item = &kiseki_config::EndstopConfig> {
    cfg.emergency_stops
        .iter()
        .map(|b| &b.input)
        .filter(move |i| i.device == di)
}

impl Inner {
    /// A button pressed since the last call, as any reader of the devices'
    /// messages received it: the owner is told, and the machine is to fault
    /// with what is returned.
    pub(crate) fn stop_pressed(&mut self) -> Option<Lost> {
        let mut lost = None;
        for i in 0..self.devs.len() {
            let Some(pressed) = self.devs[i].client.take_stop_pressed() else {
                continue;
            };
            let l = self.button_pressed(i, pressed);
            lost.get_or_insert(l);
        }
        lost
    }

    /// Tell the owner of a press of device `i`'s inputs `pressed`; returns
    /// what the machine is to fault with.
    pub(crate) fn button_pressed(&self, i: usize, pressed: u32) -> Lost {
        let name = self
            .cfg
            .emergency_stops
            .iter()
            .find(|b| b.input.device == i && bit(b.input.index) & pressed != 0)
            .map_or_else(|| self.dname(i), |b| b.name.clone());
        self.stop_notice.tell(StopBy::Button(name.clone()));
        Lost {
            device: Some(i),
            reason: button_reason(&name),
        }
    }

    /// Before a recover: every button is watched (a device that reset forgot
    /// them), none is held, and none was pressed without the owner having
    /// been told: that press faults the machine here, and the next recover
    /// clears it.
    pub(crate) fn stop_buttons_released(&mut self) -> Result<(), MachineError> {
        let cfg = self.cfg.clone();
        let mut held = None;
        for i in 0..self.devs.len() {
            if self.hub.link_failed(i).is_some() || inputs(&cfg, i).next().is_none() {
                continue;
            }
            let dname = self.dname(i);
            let dev = &mut self.devs[i];
            let err = |source| MachineError::Device {
                device: dname.clone(),
                source,
            };
            watch_buttons(dev, &cfg, i)?;
            // Its answer comes after every fault raised before it.
            let levels = dev.client.read_inputs().map_err(err)?.levels;
            let b = cfg.emergency_stops.iter().find(|b| {
                b.input.device == i && (levels & bit(b.input.index) != 0) == b.input.active_high
            });
            if let Some(b) = b {
                held.get_or_insert(MachineError::StopButtonHeld {
                    button: b.name.clone(),
                    input: format!("{dname}:{}", b.input.name),
                });
            }
        }
        if let Some(l) = self.stop_pressed() {
            let e = self.fault_lost(l);
            return Err(held.unwrap_or(e));
        }
        held.map_or(Ok(()), Err)
    }
}

/// The machine's fault reason after a press of button `name`.
pub fn button_reason(name: &str) -> String {
    format!("emergency stop (button `{name}`)")
}
