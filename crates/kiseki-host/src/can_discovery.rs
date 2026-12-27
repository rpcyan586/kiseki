// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Host side of CAN discovery (`docs/protocol.md`, "CAN discovery"; frames
//! and id map in `kiseki_link::can_discovery`).
//!
//! * [`passive_scan`] (`ks-device devices --can`): changes nothing on the
//!   bus. Prefix search over **all** devices (assigned ones answer too),
//!   then per key a twin check (does exactly one device hold it?), a probe
//!   (which node id does it hold?) and its stable identity read by key (no
//!   node id needed).
//! * [`bring_up`] (host start): guard (refuse if the bus is in use), reset
//!   every node id, prefix search over unassigned devices, twin check, node
//!   id assignment, stable identify over each node link (kept for the
//!   session).
//!
//! Every query of the search is for a prefix known to exist (the root
//! excepted), so a missing answer means loss: the query is retried
//! ([`DiscoveryOptions::tries`]), and a device whose answer was lost in a
//! round is found by the next one (assigned devices fall silent in the
//! bring-up search). Every wait goes through the bus's [`Clock`].

use crate::{Client, Event, HostError};
use kiseki_link::BlockingLink;
use kiseki_link::can::{CanFrame, Reassembler};
use kiseki_link::can_discovery::{
    IDENTITY_ID, KEY_NIBBLES, Msg, NODE_BASE_ID, NODES, Scope, TWIN_ROUNDS, is_node_id, key_from,
};
use kiseki_link::mem::BlockingCanIo;
use kiseki_proto::{
    EndpointId, Fault, FaultCode, FaultTopic, Identify, Identity, SCHEMA_HASH, TopicId, VarSeq,
};
use kiseki_time::Clock;
use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};

/// Receiver of progress lines of a long wait (a daemon logs them as
/// events, `ks-device` prints them).
#[derive(Clone)]
pub struct Progress(pub std::sync::Arc<dyn Fn(&str) + Send + Sync>);

impl Progress {
    /// A receiver from a function.
    pub fn new(f: impl Fn(&str) + Send + Sync + 'static) -> Self {
        Self(std::sync::Arc::new(f))
    }
}

impl std::fmt::Debug for Progress {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Progress")
    }
}

/// Timing and retries of discovery.
#[derive(Debug, Clone)]
pub struct DiscoveryOptions {
    /// Wait after the reset before searching.
    pub settle: Duration,
    /// Longest wait for the first answer to a command.
    pub first_reply: Duration,
    /// After an answer: wait this long without a new one before the
    /// command is complete (other devices' answers follow back to back).
    pub quiet: Duration,
    /// Longest wait for a complete identity reply (several frames).
    pub identify_timeout: Duration,
    /// Tries of every command whose answer is known to exist.
    pub tries: u32,
    /// Search queries: once answered, repeat this many more times and add
    /// what the repeats bring (an answer of one of several devices may be
    /// lost while the others arrive, which no retry would notice).
    pub confirm: u32,
    /// Most search walks (at least 2 run: a lost answer of one of several
    /// siblings leaves no other trace). A third or later walk runs only
    /// when the last one saw a loss indicator (a known prefix that stayed
    /// silent) or still found devices.
    pub rounds: u32,
    /// Reset: listen this long first (courtesy check for another host's
    /// traffic: what a host sends on node ids and discovery commands; the
    /// real guard is device-side: busy answers).
    pub guard: Duration,
    /// Reset: while devices answer busy (their host is alive), retry this
    /// long — the longest host-loss timeout on the bus plus a margin —
    /// before giving up.
    pub busy_wait: Duration,
    /// Reset: pause between tries while busy.
    pub busy_retry: Duration,
    /// Progress messages while waiting (e.g. for busy devices).
    pub progress: Option<Progress>,
}

/// Bits on the wire of a classic 8-byte frame with 11-bit id, worst-case
/// stuffing (about 135; used for timeouts).
pub const FRAME_BITS: u32 = 135;

impl DiscoveryOptions {
    /// Timeouts for a bus at `bitrate` bit/s whose devices answer within
    /// `device_latency` (a firmware duty: [`DEVICE_LATENCY`]). A reply
    /// burst is at most 16 frames (one per reply id); an identity reply 11.
    pub fn for_bitrate(bitrate: u32, device_latency: Duration) -> Self {
        let frame =
            Duration::from_nanos(u64::from(FRAME_BITS) * 1_000_000_000 / u64::from(bitrate.max(1)));
        Self {
            settle: device_latency * 2 + frame * 4,
            first_reply: device_latency * 2 + frame * 20,
            quiet: device_latency + frame * 2,
            identify_timeout: device_latency * 2 + frame * 30,
            tries: 3,
            confirm: 0,
            rounds: 3,
            guard: Duration::from_millis(50),
            busy_wait: Duration::from_secs(7),
            busy_retry: Duration::from_millis(500),
            progress: None,
        }
    }
}

/// Default CAN bit rate (PROPOSED): 1 Mbit/s.
pub const DEFAULT_BITRATE: u32 = 1_000_000;
/// Longest time a device may take to answer a discovery command (a
/// firmware duty, PROPOSED).
pub const DEVICE_LATENCY: Duration = Duration::from_millis(1);

impl Default for DiscoveryOptions {
    /// [`DEFAULT_BITRATE`], devices answering within [`DEVICE_LATENCY`].
    fn default() -> Self {
        Self::for_bitrate(DEFAULT_BITRATE, DEVICE_LATENCY)
    }
}

/// A device found on the bus.
#[derive(Debug, Clone)]
pub struct BusDevice {
    /// Discovery key.
    pub key: u64,
    /// Node id it holds (bring-up: the one just assigned).
    pub node: Option<u8>,
    /// Its stable identity, or why it could not be read.
    pub identity: Result<Identity, String>,
}

impl BusDevice {
    /// Device id, if the identity was read.
    pub fn id(&self) -> Option<&str> {
        self.identity.as_ref().ok().map(|i| i.device_id.as_str())
    }
}

/// Result of a scan.
#[derive(Debug, Clone, Default)]
pub struct BusScan {
    /// Devices (key order for a passive scan, node order at bring-up).
    pub devices: Vec<BusDevice>,
    /// Keys held by more than one device (clones with identical UIDs, or
    /// a hash coincidence), never assigned; and the keys of
    /// [`BusScan::shared_nodes`]. None of them gets a link.
    pub collisions: Vec<u64>,
    /// Bring-up: nodes (with the key each was assigned to) refused at the
    /// identify because more than one device may hold them; the warnings
    /// say why.
    pub shared_nodes: Vec<(u8, u64)>,
    /// Anomalies seen (another host, lost answers, ...).
    pub warnings: Vec<String>,
    /// Commands sent.
    pub queries: usize,
}

impl BusScan {
    /// Every found device with id `id`.
    pub fn with_id(&self, id: &str) -> Vec<&BusDevice> {
        self.devices.iter().filter(|d| d.id() == Some(id)).collect()
    }

    /// Device ids found more than once.
    pub fn duplicate_ids(&self) -> Vec<String> {
        let mut seen = BTreeSet::new();
        let mut dup = BTreeSet::new();
        for id in self.devices.iter().filter_map(BusDevice::id) {
            if !seen.insert(id) {
                dup.insert(id.to_string());
            }
        }
        dup.into_iter().collect()
    }

    /// The found ids, for messages ("found: a, b").
    pub fn id_list(&self) -> String {
        let v: Vec<String> = self
            .devices
            .iter()
            .map(|d| match &d.identity {
                Ok(i) => i.device_id.to_string(),
                Err(_) => format!("<key {:012x} unreadable>", d.key),
            })
            .collect();
        if v.is_empty() {
            "none".into()
        } else {
            v.join(", ")
        }
    }

    fn note_duplicates(&mut self) {
        for id in self.duplicate_ids() {
            let keys: Vec<String> = self
                .with_id(&id)
                .iter()
                .map(|d| format!("{:012x}", d.key))
                .collect();
            self.warnings.push(format!(
                "device id `{id}` is used by {} devices (keys {}): give each a unique `id=` in the printer config (`cargo fw build --config <printer config> --device <name>`){}",
                keys.len(),
                keys.join(", "),
                chip_suffix_twin_hint(&id)
            ));
        }
    }
}

/// The extra words of a duplicate-id message when the id may be a
/// chip-suffixed one (`<prefix>-xxxx`): two boards running one
/// chip-suffixed image whose chips give the same 4 hex digits (about 1 in
/// 65536 per pair), or one image built with that full id as a plain id.
/// Empty for other ids.
pub fn chip_suffix_twin_hint(id: &str) -> String {
    match kiseki_proto::identity::split_chip_suffixed_id(id) {
        Some((prefix, suffix)) => format!(
            ". If these boards run one chip-suffixed image (`id-suffix=\"chip\"`, prefix `{prefix}`), their chips give the same \
             suffix `{suffix}` (two Katapult CAN UUIDs starting with {suffix}): build one of them with another prefix (or a plain `id=`)"
        ),
        None if id.ends_with("-none") => ". A chip-suffixed image on chips without a unique id reports `<prefix>-none` on each: give those boards plain ids".into(),
        None => String::new(),
    }
}

struct Bus<'a, IO> {
    io: &'a mut IO,
    clock: &'a Clock,
    opts: DiscoveryOptions,
    warnings: Vec<String>,
    foreign_warned: bool,
    queries: usize,
    /// A known prefix stayed silent in the current round.
    loss: bool,
}

/// What a guard listen saw.
#[derive(Debug, Default, Clone, Copy)]
struct Traffic {
    /// Frames on the host's id of a node pair.
    node: usize,
    commands: usize,
}

impl<IO: BlockingCanIo> Bus<'_, IO>
where
    IO::Error: std::fmt::Debug,
{
    fn send(&mut self, m: Msg) -> Result<(), HostError> {
        self.queries += 1;
        let f = m.to_frame();
        let deadline = self.clock.now() + Duration::from_millis(100);
        loop {
            match self.io.try_send_frame(&f) {
                Ok(()) => return Ok(()),
                Err(kiseki_link::can::TrySendError::Full) if self.clock.now() < deadline => {
                    self.clock.sleep(Duration::from_micros(200));
                }
                Err(kiseki_link::can::TrySendError::Full) => {
                    return Err(HostError::Link("CAN transmit queue full".into()));
                }
                Err(kiseki_link::can::TrySendError::Io(e)) => {
                    return Err(HostError::Link(format!("{e:?}")));
                }
            }
        }
    }

    fn frame(&mut self, until: Instant) -> Result<Option<CanFrame>, HostError> {
        let left = until.saturating_duration_since(self.clock.now());
        self.io
            .recv_frame_timeout(left)
            .map_err(|e| HostError::Link(format!("{e:?}")))
    }

    /// Next discovery reply before `until` (other traffic skipped; a
    /// command seen is another host's).
    fn recv(&mut self, until: Instant) -> Result<Option<Msg>, HostError> {
        loop {
            let Some(f) = self.frame(until)? else {
                return Ok(None);
            };
            match Msg::from_frame(&f) {
                Some(m) if m.is_command() => self.foreign(m),
                Some(m) => return Ok(Some(m)),
                None => {}
            }
            if self.clock.now() >= until {
                return Ok(None);
            }
        }
    }

    fn foreign(&mut self, m: Msg) {
        // We never receive our own frames (SocketCAN default): a command
        // is another host's (or another program's) on this bus.
        if !self.foreign_warned {
            self.foreign_warned = true;
            self.warnings.push(format!(
                "another host is sending discovery commands on this bus ({m:?}); one host per bus is supported"
            ));
        }
    }

    /// Send `m` and collect `pick(reply)` values until quiet, retrying
    /// (when `expect`) while nothing came.
    fn collect<T: Ord>(
        &mut self,
        m: Msg,
        expect: bool,
        pick: impl FnMut(&Msg) -> Option<T>,
    ) -> Result<BTreeSet<T>, HostError> {
        self.collect_confirmed(m, expect, 0, pick)
    }

    /// [`Bus::collect`], then `confirm` more sends once something came,
    /// adding to the set (stops early when a repeat brings nothing new).
    fn collect_confirmed<T: Ord>(
        &mut self,
        m: Msg,
        expect: bool,
        confirm: u32,
        mut pick: impl FnMut(&Msg) -> Option<T>,
    ) -> Result<BTreeSet<T>, HostError> {
        let tries = if expect { self.opts.tries.max(1) } else { 1 };
        let mut got = BTreeSet::new();
        let mut extra = confirm;
        let mut sends = 0;
        loop {
            sends += 1;
            let before = got.len();
            self.send(m)?;
            let mut until = self.clock.now() + self.opts.first_reply;
            while let Some(r) = self.recv(until)? {
                if let Some(v) = pick(&r) {
                    got.insert(v);
                    until = self.clock.now() + self.opts.quiet;
                }
            }
            if got.is_empty() {
                if sends >= tries {
                    break;
                }
                continue;
            }
            if extra == 0 || (sends > 1 && got.len() == before) {
                break;
            }
            extra -= 1;
        }
        Ok(got)
    }

    /// Every key under the root found in one round.
    fn search(&mut self, scope: Scope) -> Result<Vec<u64>, HostError> {
        let mut keys = Vec::new();
        let mut stack = vec![(0u8, 0u64)];
        while let Some((k, p)) = stack.pop() {
            let confirm = self.opts.confirm;
            let nibbles = self.collect_confirmed(
                Msg::Query {
                    scope,
                    k,
                    prefix: p,
                },
                k > 0,
                confirm,
                |r| match *r {
                    Msg::Reply {
                        scope: s,
                        k: rk,
                        prefix: rp,
                        nibble,
                    } if s == scope && rk == k && rp == p => Some(nibble),
                    _ => None,
                },
            )?;
            if nibbles.is_empty() && k > 0 {
                self.loss = true;
                self.warnings.push(format!(
                    "no answer for prefix {p:012x}/{k} after {} tries: a device went away or its answers are lost",
                    self.opts.tries
                ));
            }
            // Depth first, low nibbles first (deterministic order).
            for n in nibbles.into_iter().rev() {
                let shift = 4 * u32::from(KEY_NIBBLES - 1 - k);
                let q = p | (u64::from(n) << shift);
                if k + 1 == KEY_NIBBLES {
                    keys.push(q);
                } else {
                    stack.push((k + 1, q));
                }
            }
        }
        keys.sort_unstable();
        Ok(keys)
    }

    /// Search rounds until a round finds nothing new; `on_round` handles
    /// the new keys of a round. A key whose answers were lost in one round
    /// is found by a later one (passive: everyone answers every round;
    /// bring-up: assigned devices fall silent).
    fn search_rounds(
        &mut self,
        scope: Scope,
        mut on_round: impl FnMut(&mut Self, Vec<u64>) -> Result<(), HostError>,
    ) -> Result<(), HostError> {
        let mut seen: BTreeSet<u64> = BTreeSet::new();
        let rounds = self.opts.rounds.max(1);
        for r in 0..rounds {
            self.loss = false;
            let keys = self.search(scope)?;
            let new: Vec<u64> = keys.into_iter().filter(|k| !seen.contains(k)).collect();
            seen.extend(new.iter().copied());
            let found = !new.is_empty();
            if r > 0 && found {
                self.warnings.push(format!(
                    "search walk {} found {} device(s) the earlier walk missed (a lost answer)",
                    r + 1,
                    new.len()
                ));
            }
            if found {
                on_round(self, new)?;
            }
            // Always a second walk: one lost answer of a device whose
            // siblings answered leaves no loss indicator. A further walk
            // runs only after a loss indicator (a known prefix that stayed
            // silent) or when the last walk still found devices.
            if r > 0 && !self.loss && !found {
                return Ok(());
            }
            if r + 1 == rounds {
                self.warnings.push(format!(
                    "search stopped after {rounds} rounds while still finding devices: some may be missing"
                ));
            }
        }
        Ok(())
    }

    /// Whether more than one device holds `key` (nonce nibbles differ).
    fn twins(&mut self, key: u64) -> Result<bool, HostError> {
        for round in 0..TWIN_ROUNDS {
            let n = self.collect(Msg::Twin { round, key }, true, |r| match *r {
                Msg::TwinReply {
                    round: rr,
                    key: rk,
                    nibble,
                } if rr == round && rk == key => Some(nibble),
                _ => None,
            })?;
            if n.len() > 1 {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Node ids held by devices with `key` (`None`: no node id).
    fn probe(&mut self, key: u64) -> Result<BTreeSet<Option<u8>>, HostError> {
        self.collect(Msg::Probe { key }, true, |r| match *r {
            Msg::Probed { key: k, node } if k == key => Some(node),
            _ => None,
        })
    }

    /// The keys that hold each node id: a search of the assigned devices
    /// (at least two walks, as in [`Bus::search_rounds`]) and a probe of
    /// each.
    fn holders(&mut self) -> Result<Holders, HostError> {
        let mut keys = BTreeSet::new();
        for r in 0..self.opts.rounds.max(2) {
            self.loss = false;
            keys.extend(self.search(Scope::Assigned)?);
            if r > 0 && !self.loss {
                break;
            }
        }
        let mut h = Holders {
            nodes: BTreeMap::new(),
            complete: !self.loss,
        };
        for key in keys {
            let nodes = self.probe(key)?;
            h.complete &= !nodes.is_empty();
            for n in nodes.into_iter().flatten() {
                h.nodes.entry(n).or_default().insert(key);
            }
        }
        Ok(h)
    }

    /// The stable identity of the device with `key`, read by key.
    fn read_id(&mut self, key: u64) -> Result<Identity, String> {
        let mut last = String::from("no answer");
        for _ in 0..self.opts.tries.max(1) {
            self.send(Msg::ReadId { key }).map_err(|e| e.to_string())?;
            let mut ra = Reassembler::new();
            let until = self.clock.now() + self.opts.identify_timeout;
            loop {
                let f = match self.frame(until) {
                    Ok(Some(f)) => f,
                    Ok(None) => break,
                    Err(e) => return Err(e.to_string()),
                };
                if f.id == IDENTITY_ID {
                    if let Some(n) = ra.push(&f).complete {
                        let msg = ra.message().get(..n).unwrap_or(&[]).to_vec();
                        // `key ++ datagram`: a late reply of another
                        // device (another key) is not this one's.
                        match msg.split_at_checked(6) {
                            Some((k, d)) if key_from(k) == Some(key) => {
                                match decode_identity_reply(d) {
                                    Ok(i) => return Ok(i),
                                    Err(e) => last = e,
                                }
                            }
                            _ => {}
                        }
                        // Every read restarts the device's framing.
                        ra.reset();
                    }
                } else if let Some(m) = Msg::from_frame(&f)
                    && m.is_command()
                {
                    self.foreign(m);
                }
                if self.clock.now() >= until {
                    break;
                }
            }
        }
        Err(last)
    }

    /// Listen for `d`: frames a host sends on node ids, and discovery
    /// commands. Frames devices send on node ids are not counted (K-638):
    /// a device keeps sending its reports (thermal, 4 Hz) for as long as
    /// it counts its host alive, also after that host ended its session
    /// (a reload, reconnect or restart of this daemon); whether that host
    /// is still alive is the devices' busy answer to the reset.
    fn listen(&mut self, d: Duration) -> Result<Traffic, HostError> {
        let mut t = Traffic::default();
        let until = self.clock.now() + d;
        while let Some(f) = self.frame(until)? {
            if is_host_node_id(f.id) {
                t.node += 1;
            } else if Msg::from_frame(&f).is_some_and(|m| m.is_command()) {
                t.commands += 1;
            }
            if self.clock.now() >= until {
                break;
            }
        }
        Ok(t)
    }

    fn progress(&self, m: &str) {
        if let Some(p) = &self.opts.progress {
            (p.0)(m);
        }
    }

    /// Reset every node id: a courtesy listen for another host, then
    /// RESET until no device answers busy (bounded by `busy_wait`, unless
    /// `force`), then check that no device still holds a node id (a lost
    /// RESET), retrying the reset; an error names the keys still holding.
    fn reset(&mut self, force: bool) -> Result<(), HostError> {
        let t = self.listen(self.opts.guard)?;
        if t.node + t.commands > 0 {
            let what = format!(
                "{} frame(s) from a host on node ids and {} discovery command(s) in {} ms",
                t.node,
                t.commands,
                self.opts.guard.as_millis()
            );
            if !force {
                return Err(HostError::BusInUse(format!(
                    "the CAN bus is in use ({what}): another host may be running; refusing to reset node ids (force to override)"
                )));
            }
            self.warnings
                .push(format!("bus in use ({what}); reset forced"));
        }
        let start = self.clock.now();
        let mut last_note: Option<Instant> = None;
        let mut tries = 0;
        loop {
            self.send(Msg::Reset { force })?;
            let busy = !self
                .collect_after_send(self.opts.settle, |r| matches!(r, Msg::Busy).then_some(()))?
                .is_empty();
            if !busy && last_note.is_some() {
                self.progress(&format!(
                    "the devices' previous host is gone (their host-loss timeout ran out after {:.0} s); resetting node ids",
                    self.clock.elapsed(start).as_secs_f64()
                ));
            }
            if busy {
                let waited = self.clock.elapsed(start);
                if waited >= self.opts.busy_wait {
                    return Err(HostError::BusInUse(format!(
                        "devices on the CAN bus refuse the reset: their host is alive (heard within their host-loss timeout); waited {} ms. Stop the other host, or force the reset; a device whose host-loss timeout is off refuses until forced (--force / --force-can-reset)",
                        waited.as_millis()
                    )));
                }
                if last_note.is_none_or(|t| self.clock.elapsed(t) >= Duration::from_millis(950)) {
                    last_note = Some(self.clock.now());
                    self.progress(&format!(
                        "devices report a live host; waiting for their host-loss timeout, at most {:.0} s more",
                        (self.opts.busy_wait - waited).as_secs_f64().ceil()
                    ));
                }
                self.clock.sleep(self.opts.busy_retry);
                continue;
            }
            // Did every device reset? Any answer here holds a node id.
            self.send(Msg::Query {
                scope: Scope::Assigned,
                k: 0,
                prefix: 0,
            })?;
            let held = self.collect_after_send(self.opts.first_reply, |r| {
                matches!(
                    r,
                    Msg::Reply {
                        scope: Scope::Assigned,
                        k: 0,
                        ..
                    }
                )
                .then_some(())
            })?;
            if held.is_empty() {
                return Ok(());
            }
            tries += 1;
            if tries >= self.opts.tries.max(1) {
                let keys = self.search(Scope::Assigned)?;
                return Err(HostError::BusInUse(format!(
                    "{} device(s) still hold a node id after {tries} resets (keys {}); not assigning node ids that are in use",
                    keys.len(),
                    keys.iter()
                        .map(|k| format!("{k:012x}"))
                        .collect::<Vec<_>>()
                        .join(", ")
                )));
            }
        }
    }

    /// Collect `pick(reply)` values until `first` passes without any (or
    /// `quiet` after the last), the command already sent.
    fn collect_after_send<T: Ord>(
        &mut self,
        first: Duration,
        mut pick: impl FnMut(&Msg) -> Option<T>,
    ) -> Result<BTreeSet<T>, HostError> {
        let mut got = BTreeSet::new();
        let mut until = self.clock.now() + first;
        while let Some(r) = self.recv(until)? {
            if let Some(v) = pick(&r) {
                got.insert(v);
                until = self.clock.now() + self.opts.quiet;
            }
        }
        Ok(got)
    }

    /// Assign `node` to `key`: number of acknowledgements received (0: no
    /// answer after the tries). More than one: two devices hold the key
    /// (a bus that delivers both copies; a real bus may merge them, which
    /// the twin check before covers).
    fn assign(&mut self, key: u64, node: u8) -> Result<usize, HostError> {
        for _ in 0..self.opts.tries.max(1) {
            self.send(Msg::Assign { node, key })?;
            let mut acks = 0;
            let mut until = self.clock.now() + self.opts.first_reply;
            while let Some(m) = self.recv(until)? {
                if let Msg::Ack { node: n, key: k } = m
                    && n == node
                    && k == key
                {
                    acks += 1;
                    until = self.clock.now() + self.opts.quiet;
                }
            }
            if acks > 0 {
                return Ok(acks);
            }
        }
        Ok(0)
    }
}

/// Whether `id` is the id a host sends on for some node (the first of a
/// node pair, [`kiseki_link::can_discovery::node_ids`]).
fn is_host_node_id(id: u32) -> bool {
    is_node_id(id) && (id - NODE_BASE_ID).is_multiple_of(2)
}

/// Decode an identify reply datagram (header + stable `Identity`).
pub fn decode_identity_reply(msg: &[u8]) -> Result<Identity, String> {
    let (h, body) = kiseki_proto::split(msg).map_err(|e| format!("{e:?}"))?;
    if h.key != Identify::RESP_ID {
        return Err(format!("unexpected key {:#04x}", h.key.0));
    }
    kiseki_proto::identity::decode_identity(body).map_err(|e| format!("{e:?}"))
}

/// What a node link brought during the identify step of bring-up.
#[derive(Default)]
struct Heard {
    /// Sequence numbers of the identify requests sent.
    sent: Vec<u8>,
    /// Sequence numbers of the identify replies.
    replies: Vec<u8>,
    /// A reply that is not the node's device's: another identity, or to no
    /// request of ours.
    stranger: bool,
    /// Messages other than identify replies, whatever their schema.
    other: usize,
    /// A fault was among them.
    faulted: bool,
    /// Those faults that decode.
    faults: Vec<Fault>,
}

impl Heard {
    fn reply(&mut self, id: &Identity, seq: VarSeq, body: &[u8]) {
        match seq {
            VarSeq::Seq1(n)
                if self.sent.contains(&n)
                    && kiseki_proto::identity::decode_identity(body).as_ref() == Ok(id) =>
            {
                self.replies.push(n);
            }
            _ => self.stranger = true,
        }
    }

    fn message(&mut self, id: &Identity, msg: &[u8]) {
        match kiseki_proto::split(msg) {
            Ok((h, body)) if h.key == Identify::RESP_ID => self.reply(id, h.seq_no, body),
            Ok((h, body)) => {
                self.other += 1;
                if h.key == FaultTopic::TOPIC_ID {
                    self.faulted = true;
                    self.faults.extend(kiseki_proto::decode::<Fault>(body));
                }
            }
            Err(_) => self.other += 1,
        }
    }

    /// Take what `c` kept while it waited, then listen until the link is
    /// quiet.
    fn listen<L: BlockingLink>(
        &mut self,
        c: &mut Client<L>,
        id: &Identity,
        opts: &DiscoveryOptions,
    ) -> Result<(), HostError>
    where
        L::Error: std::fmt::Debug,
    {
        self.other += c.discard_reports();
        for e in c.drain_events() {
            match e {
                Event::Response { key, seq, body, .. } if key == Identify::RESP_ID => {
                    self.reply(id, seq, &body);
                }
                Event::Fault(f) => {
                    self.other += 1;
                    self.faulted = true;
                    self.faults.push(f);
                }
                _ => self.other += 1,
            }
        }
        c.drain_input_with(opts.quiet, opts.quiet * 4, |m| self.message(id, m))
    }

    /// Whether two devices answered: two replies to one request, or a reply
    /// of another device. One reply to an earlier request is only late.
    fn several(&self) -> bool {
        self.stranger
            || self
                .sent
                .iter()
                .any(|s| self.replies.iter().filter(|r| *r == s).count() > 1)
    }
}

const SEVERAL: &str = "more than one device answered";

/// Listen on the link of a node whose device answered identify request
/// `seq` with `id`: what came, and an error if the link must not be used.
/// A message other than an identify reply may be the device's own report (a
/// fault latched at boot follows its first reply) or the first trace of a
/// second device, so the host then asks again until one of the new requests
/// is answered; [`Bus::holders`] settles what this cannot see.
fn listen_node<L: BlockingLink>(
    c: &mut Client<L>,
    seq: u8,
    id: &Identity,
    opts: &DiscoveryOptions,
) -> (Heard, Result<(), &'static str>)
where
    L::Error: std::fmt::Debug,
{
    let mut heard = Heard {
        sent: vec![seq],
        replies: vec![seq],
        ..Heard::default()
    };
    // A link that fails here fails its session too.
    let _ = heard.listen(c, id, opts);
    if heard.several() {
        return (heard, Err(SEVERAL));
    }
    if heard.other == 0 {
        return (heard, Ok(()));
    }
    for _ in 0..opts.tries.max(1) {
        let Ok((seq, again)) = c.identify_stable_seq() else {
            continue;
        };
        heard.sent.push(seq);
        match again {
            Ok(a) if a == *id => heard.replies.push(seq),
            Ok(_) => heard.stranger = true,
            Err(_) => {}
        }
        let end = heard.listen(c, id, opts);
        if heard.several() {
            return (heard, Err(SEVERAL));
        }
        if heard.replies.len() > 1 && end.is_ok() {
            return (heard, Ok(()));
        }
    }
    (
        heard,
        Err("unexpected messages, then no clean answer to a second identify (two devices?)"),
    )
}

/// Which keys hold which node, asked of the devices.
struct Holders {
    nodes: BTreeMap<u8, BTreeSet<u64>>,
    /// Every device found said which node it holds, with no answer lost.
    complete: bool,
}

impl Holders {
    /// Whether `key` alone holds `node`; `asked`: the node had unexpected
    /// messages, so doubt refuses it.
    fn check(&self, node: u8, key: u64, asked: bool) -> Result<(), String> {
        let keys = self.nodes.get(&node);
        let others: Vec<String> = keys
            .into_iter()
            .flatten()
            .filter(|k| **k != key)
            .map(|k| format!("{k:012x}"))
            .collect();
        if !others.is_empty() {
            return Err(format!(
                "more than one device (also key {})",
                others.join(", ")
            ));
        }
        if asked && !(self.complete && keys.is_some()) {
            return Err(
                "unexpected messages, and the search for a second device lost answers".into(),
            );
        }
        Ok(())
    }
}

/// A fault in words: code, source, and the cause of a failed boot check.
fn fault_text(f: &Fault) -> String {
    match f.code {
        FaultCode::BootCheck => format!(
            "BootCheck, locked out until reset: {}",
            kiseki_proto::boot_check::describe(f.detail)
        ),
        code => format!("{code:?} ({:?}, detail {:#x})", f.source, f.detail),
    }
}

fn bus<'a, IO>(io: &'a mut IO, clock: &'a Clock, opts: &DiscoveryOptions) -> Bus<'a, IO> {
    Bus {
        io,
        clock,
        opts: opts.clone(),
        warnings: Vec::new(),
        foreign_warned: false,
        queries: 0,
        loss: false,
    }
}

/// Passive scan: every device, its node id (if any) and its stable
/// identity, read by key. Sends only queries, probes, twin checks and
/// identity reads: no node id changes, nothing on node ids.
pub fn passive_scan<IO: BlockingCanIo>(
    io: &mut IO,
    clock: &Clock,
    opts: &DiscoveryOptions,
) -> Result<BusScan, HostError>
where
    IO::Error: std::fmt::Debug,
{
    let mut b = bus(io, clock, opts);
    let mut devices = Vec::new();
    let mut collisions = Vec::new();
    b.search_rounds(Scope::All, |b, keys| {
        for key in keys {
            // No twin check here: identity replies are bit-identical for
            // identical clones (they merge harmlessly); two holders of one
            // key with different node ids answer the probe on different ids.
            let nodes = b.probe(key)?;
            if nodes.len() > 1 {
                collisions.push(key);
                continue;
            }
            let node = match nodes.first() {
                Some(n) => *n,
                None => {
                    b.warnings
                        .push(format!("key {key:012x}: no answer to the node probe"));
                    None
                }
            };
            let identity = b.read_id(key);
            devices.push(BusDevice {
                key,
                node,
                identity,
            });
        }
        Ok(())
    })?;
    devices.sort_by_key(|d| d.key);
    let mut by_node: BTreeMap<u8, Vec<u64>> = Default::default();
    for d in &devices {
        if let Some(n) = d.node {
            by_node.entry(n).or_default().push(d.key);
        }
    }
    for (n, keys) in by_node.into_iter().filter(|(_, k)| k.len() > 1) {
        b.warnings.push(format!(
            "node {n} is held by {} devices (keys {}): a reset was missed; bring the bus up again",
            keys.len(),
            keys.iter()
                .map(|k| format!("{k:012x}"))
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }
    let mut s = BusScan {
        devices,
        collisions,
        shared_nodes: Vec::new(),
        warnings: b.warnings,
        queries: b.queries,
    };
    s.note_duplicates();
    Ok(s)
}

/// Reset every node id on the bus (after the guard: refused with
/// [`HostError::BusInUse`] if another host's traffic is seen, unless
/// `force`). Returns warnings.
pub fn reset<IO: BlockingCanIo>(
    io: &mut IO,
    clock: &Clock,
    opts: &DiscoveryOptions,
    force: bool,
) -> Result<Vec<String>, HostError>
where
    IO::Error: std::fmt::Debug,
{
    let mut b = bus(io, clock, opts);
    b.reset(force)?;
    Ok(b.warnings)
}

/// Host start: guard, reset, find every device, assign node ids `0..` (in
/// key order per round), then read each node's stable identity over a node
/// link from `open(node)`. Returns the scan and, by node, the links that
/// read an identity: use these for the session (a fresh link on the same
/// node would restart the CAN framing counters, which the device would
/// take for duplicates). Keys held by more than one device are never
/// assigned and are listed in [`BusScan::collisions`].
pub fn bring_up<IO, L, F>(
    io: &mut IO,
    clock: &Clock,
    opts: &DiscoveryOptions,
    force: bool,
    mut open: F,
) -> Result<(BusScan, Vec<(u8, L)>), HostError>
where
    IO: BlockingCanIo,
    IO::Error: std::fmt::Debug,
    L: BlockingLink,
    L::Error: std::fmt::Debug,
    F: FnMut(u8) -> Result<L, String>,
{
    let mut b = bus(io, clock, opts);
    b.reset(force)?;
    let mut assigned: Vec<(u64, u8)> = Vec::new();
    let mut collisions: Vec<u64> = Vec::new();
    let mut next: u8 = 0;
    b.search_rounds(Scope::Unassigned, |b, keys| {
        for key in keys {
            if next >= NODES {
                b.warnings.push(format!(
                    "more than {NODES} devices on the bus: key {key:012x} left without a node id"
                ));
                continue;
            }
            if b.twins(key)? {
                collisions.push(key);
                continue;
            }
            match b.assign(key, next)? {
                0 => b.warnings.push(format!(
                    "device with key {key:012x} did not acknowledge node {next}; skipped"
                )),
                n if n > 1 => {
                    // Two devices took the node: free it, never use it.
                    collisions.push(key);
                    b.send(Msg::Forget { node: next })?;
                }
                _ => {
                    assigned.push((key, next));
                    next += 1;
                }
            }
        }
        Ok(())
    })?;
    // A device that reset during discovery answers the search again with
    // a key already assigned: the rounds treat it as seen; re-assign now.
    let lost = b.search(Scope::Unassigned)?;
    for key in lost {
        if let Some(&(_, node)) = assigned.iter().find(|(k, _)| *k == key) {
            b.warnings.push(format!(
                "device with key {key:012x} lost its node id during discovery (reset?); assigned node {node} again"
            ));
            b.assign(key, node)?;
        }
    }
    let mut nodes = Vec::new();
    for (key, node) in assigned {
        let opened = open(node).and_then(|link| {
            let mut c = Client::new(link);
            let t = c.timeout;
            c.timeout = opts.identify_timeout;
            let (seq, id) = c.identify_stable_seq().map_err(|e| e.to_string())?;
            let id = id.map_err(|e| e.to_string())?;
            let (heard, alone) = listen_node(&mut c, seq, &id, opts);
            c.timeout = t;
            Ok((c, id, heard, alone))
        });
        nodes.push((key, node, opened));
    }
    // Something other than identify replies came: a second device on a node
    // may answer late or never, so ask the devices themselves.
    let holders = if nodes
        .iter()
        .any(|(_, _, o)| matches!(o, Ok((_, _, h, Ok(()))) if h.other > 0))
    {
        Some(b.holders()?)
    } else {
        None
    };
    let mut warnings = b.warnings;
    let queries = b.queries;
    let mut devices = Vec::new();
    let mut links = Vec::new();
    let mut shared_nodes = Vec::new();
    for (key, node, opened) in nodes {
        let identity = match opened {
            Err(e) => Err(e),
            Ok((c, id, heard, alone)) => {
                let alone = alone.map_err(String::from).and_then(|()| {
                    holders
                        .as_ref()
                        .map_or(Ok(()), |h| h.check(node, key, heard.other > 0))
                });
                if let Err(why) = alone {
                    if heard.faulted {
                        warnings.push(format!(
                            "a fault was reported on node {node}; which device sent it is not known"
                        ));
                    }
                    warnings.push(format!("{why} on node {node} (key {key:012x})"));
                    collisions.push(key);
                    shared_nodes.push((node, key));
                    continue;
                }
                // Another schema's faults may decode to something else.
                if id.schema_hash == SCHEMA_HASH {
                    for f in &heard.faults {
                        warnings.push(format!(
                            "device `{}` reported a fault: {}",
                            id.device_id,
                            fault_text(f)
                        ));
                    }
                }
                links.push((node, c.into_link()));
                Ok(id)
            }
        };
        devices.push(BusDevice {
            key,
            node: Some(node),
            identity,
        });
    }
    let mut s = BusScan {
        devices,
        collisions,
        shared_nodes,
        warnings,
        queries,
    };
    s.note_duplicates();
    Ok((s, links))
}
