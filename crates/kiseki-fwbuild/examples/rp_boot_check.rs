// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Runs the boot code of an RP2040 image behind Katapult
//! (`fw/kiseki-fw-rp/src/katboot.rs`) as linked, on a small ARMv6-M
//! interpreter with a model of the registers it writes. No hardware.
//!
//! Usage: `rp_boot_check <ELF> <board file> <link>` (`scripts/check-fw.sh`
//! passes the image of `sht36-v3-katapult`).
//!
//! Every run starts from a chip Katapult left in a bad state: the watchdog
//! counting, DMA and PIO out of reset, pad overrides set, an interrupt
//! enabled, SP, VTOR and CONTROL wrong. It checks:
//!  * the whole image reaches `main`: pins at the board's safe levels before
//!    the image is read, the copy in SRAM equal to the image, the core and
//!    the reset controller as `docs/rp2040.md` "Behind Katapult" says;
//!  * the image cut at every 4 KiB sector (the rest erased, or an older
//!    image's bytes), with one bit wrong, or with a bad length, ends in the
//!    request for Katapult and a processor reset, and never runs on; so does
//!    an image cut at every 256-byte page of its first sector (a fault is
//!    taken through the vector table), and a copy into SRAM that does not
//!    read back;
//!  * the image's own ways into Katapult, run by their symbols from the
//!    state at `main`: the third watchdog timeout in a row, and a panic,
//!    fault or unhandled exception with the watchdog off (and not with it
//!    armed); the crash count and the session that clears it;
//!  * `main`'s set-up, up to the executor's first idle: the watchdog armed at
//!    once, before the step output, fed again before and after the rest,
//!    with no long stretch between feeds;
//!  * in every run: interrupts masked before the first register write, no
//!    output enabled before its level, core 0 never held off by the PSM,
//!    the watchdog stopped before a processor reset is asked for.
//!
//! What the interpreter does not know: timing, the ROM, Katapult.

use kiseki_fw_support::boot;
use std::collections::BTreeMap;

const START: u32 = 0x1000_4000;
const SRAM: u32 = 0x2000_0000;
const RESETS: u32 = 0x4000_C000;
const WATCHDOG: u32 = 0x4005_8000;
const SCRATCH0: u32 = WATCHDOG + 0x0C;
const IO_CTRL0: u32 = 0x4001_4004;
const PADS0: u32 = 0x4001_C004;
const VTOR: u32 = 0xE000_ED08;
const AIRCR: u32 = 0xE000_ED0C;
const ICER: u32 = 0xE000_E180;
const SCRATCH1: u32 = WATCHDOG + 0x10;
const PSM_FRCE_ON: u32 = 0x4001_0000;
const PSM_FRCE_OFF: u32 = 0x4001_0004;
const ROSC_CTRL: u32 = 0x4006_0000;
/// The watchdog's ENABLE bit.
const WD_ENABLE: u32 = 1 << 30;
/// The mark `status::start_watchdog` leaves in scratch 0.
const ARMED_MAGIC: u32 = 0x4B53_4B57;
/// The first PIO block, the precise step output's.
const PIO0: u32 = 0x5020_0000;
/// The instructions `main` may take up to arming the watchdog, and between
/// two feeds (some 25 ms on the part; the timeout is 500 ms).
const ARMED_WITHIN: u64 = 5_000;
const FEED_GAP: u64 = 1_000_000;
/// Where a called function returns to.
const RETURN: u32 = 0xFFFF_FF00;

#[derive(Debug, PartialEq, Clone, Copy)]
enum End {
    /// The program counter reached the address asked for.
    Reached,
    /// SYSRESETREQ.
    Reset,
    /// A `wfe` in `main`'s set-up.
    Idle,
}

/// What `main`'s set-up waits for, and what it does when.
#[derive(Clone, Default)]
struct StartUp {
    /// What core 1 sends back.
    fifo: std::collections::VecDeque<u32>,
    /// Words sent to core 1, and when the last one was.
    sent: u32,
    launched: u64,
    armed: Option<u64>,
    step_output: Option<u64>,
    fed: Vec<u64>,
}

impl StartUp {
    /// The registers whose plain memory would hang the set-up.
    fn read(&mut self, a: u32, io: &BTreeMap<u32, u32>, steps: u64) -> Option<u32> {
        let g = |a: u32| io.get(&a).copied().unwrap_or(0);
        Some(match a {
            // The ROM: every table entry and function (`Cpu::run`).
            0..0x4000 => 0x0101_0101,
            // CLOCKS: the source selected for clk_ref and clk_sys.
            0x4000_8038 => 1 << (g(0x4000_8030) & 3),
            0x4000_8044 => 1 << (g(0x4000_803C) & 1),
            // XOSC stable, both PLLs locked.
            0x4002_4004 => 1 << 31,
            0x4002_8000 | 0x4002_C000 => g(a) | 1 << 31,
            // The timer, so that delays pass.
            0x4005_4028 | 0x4005_400C => (steps / 60) as u32,
            0x4005_4024 | 0x4005_4008 => 0,
            // SSI: idle, both FIFOs as a finished transfer leaves them.
            0x1800_0028 => 0xE,
            // PIO FSTAT: the FIFOs empty.
            0x5000_0000..0x5040_0000 if a & 0xFFF == 0x004 => 0x0F00_0F00,
            // The FIFO between the cores.
            0xD000_0050 => 2 | u32::from(!self.fifo.is_empty()),
            0xD000_0058 => self.fifo.pop_front().unwrap_or(0),
            _ => return None,
        })
    }

    fn wrote(&mut self, a: u32, v: u32, armed: bool, steps: u64) {
        if armed {
            self.armed.get_or_insert(steps);
        }
        if a & !0x3000 == WATCHDOG + 4 {
            self.fed.push(steps);
        }
        if (PIO0..PIO0 + 0x1000).contains(&(a & !0x3000)) {
            self.step_output.get_or_insert(steps);
        }
        // Core 1 echoes each word of the launch, and reports after the last.
        if a == 0xD000_0054 {
            self.launched = steps;
            self.sent += 1;
            self.fifo.push_back(v);
            if self.sent == 6 {
                self.fifo.push_back(1);
            }
        }
    }

    /// `from`: the entry of `main`; `idle`: the executor's first `wfe`.
    fn check(&self, from: u64, idle: u64) -> Result<(), &'static str> {
        let armed = self.armed.ok_or("main never arms the watchdog")?;
        let output = self.step_output.ok_or("the step output is not set up")?;
        if armed - from > ARMED_WITHIN || armed > output {
            return Err("the watchdog is armed late");
        }
        // The arming loads it too: then once before the step output is
        // behind, and once after the last step of the set-up.
        let after = |t: u64| self.fed.iter().any(|&f| f > t);
        if !after(output) || !after(self.launched) || self.fed.len() < 3 {
            return Err("the watchdog is not fed through the start-up");
        }
        let times = self.fed.iter().copied().chain([idle]);
        let mut last = armed;
        for t in times.filter(|&t| t > armed) {
            if t - last > FEED_GAP {
                return Err("a long stretch of the start-up without a feed");
            }
            last = t;
        }
        Ok(())
    }
}

#[derive(Clone)]
struct Cpu {
    r: [u32; 16],
    n: bool,
    z: bool,
    c: bool,
    v: bool,
    primask: bool,
    control: u32,
    flash: Vec<u8>,
    sram: Vec<u8>,
    /// Peripheral registers by their base address (aliases resolved).
    io: BTreeMap<u32, u32>,
    out: u32,
    oe: u32,
    /// The board's safe levels (high, low), checked at the first read of
    /// the image past its head.
    safe: Option<(u32, u32)>,
    seen: bool,
    early: bool,
    reset: bool,
    steps: u64,
    /// Steps before a run is given up.
    limit: u64,
    /// Take a fault once, through the head's HardFault vector.
    vector: bool,
    /// An SRAM word that ignores writes.
    stuck: Option<u32>,
    /// A register has been written.
    wrote: bool,
    /// The watchdog was counting when the reset was asked for.
    reset_watched: bool,
    violation: Option<&'static str>,
    start_up: Option<StartUp>,
}

impl Cpu {
    fn new(image: &[u8]) -> Cpu {
        let mut io = BTreeMap::new();
        io.insert(WATCHDOG, 0x4000_1234); // ENABLE, counting
        io.insert(SCRATCH0, ARMED_MAGIC);
        io.insert(ROSC_CTRL, 0x00D1_EAA0); // disabled
        io.insert(RESETS, 0); // everything runs
        io.insert(VTOR, 0);
        io.insert(0xE000_E010, 7); // SysTick on
        for n in 0..30 {
            io.insert(IO_CTRL0 + 8 * n, 0x0000_3307); // PIO1, overrides low
            io.insert(PADS0 + 4 * n, 0x80); // output disabled
        }
        let mut r = [0xDEAD_BEEF; 16];
        r[13] = 0x2003_0000;
        Cpu {
            r,
            n: false,
            z: false,
            c: false,
            v: false,
            primask: false,
            control: 2,
            flash: image.to_vec(),
            sram: vec![0xA5; 0x4_2000],
            io,
            out: 0,
            oe: 0,
            safe: None,
            seen: false,
            early: false,
            reset: false,
            steps: 0,
            limit: 40_000_000,
            vector: false,
            stuck: None,
            wrote: false,
            reset_watched: false,
            violation: None,
            start_up: None,
        }
    }

    fn pins_safe(&self) -> bool {
        let Some((high, low)) = self.safe else {
            return true;
        };
        self.out & high == high
            && self.out & low == 0
            && self.oe & (high | low) == high | low
            && (0..30)
                .filter(|n| (high | low) & 1 << n != 0)
                .all(|n| self.io[&(IO_CTRL0 + 8 * n)] == 5 && self.io[&(PADS0 + 4 * n)] == 0x56)
    }

    fn read(&mut self, a: u32) -> Result<u32, String> {
        if !a.is_multiple_of(4) {
            return Err(format!("unaligned read at {a:#x}"));
        }
        let word = |m: &[u8], o: usize| {
            m.get(o..o + 4)
                .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        };
        if let Some(s) = &mut self.start_up {
            if let Some(v) = s.read(a, &self.io, self.steps) {
                return Ok(v);
            }
            // XIP control and its other windows: plain memory.
            if (0x1100_0000..SRAM).contains(&a) {
                return Ok(self.io.get(&a).copied().unwrap_or(0));
            }
        }
        match a {
            START..0x1100_0000 => {
                if a >= START + 0x400 && !self.seen {
                    self.seen = true;
                    self.early = !self.pins_safe();
                }
                Ok(word(&self.flash, (a - START) as usize).unwrap_or(u32::MAX))
            }
            SRAM..0x2004_2000 => word(&self.sram, (a - SRAM) as usize).ok_or("sram".into()),
            0x4000_C008 => Ok(!self.io[&RESETS]),
            0x4001_000C => Ok(!self.io.get(&PSM_FRCE_OFF).copied().unwrap_or(0)), // PSM DONE
            0xD000_0010 => Ok(self.out),
            0xD000_0020 => Ok(self.oe),
            0xD000_0100..0xD000_0180 => Ok(1), // a spinlock, always free
            0x4000_0000..=0xFFFF_FFFF => Ok(*self.io.get(&a).unwrap_or(&0)),
            _ => Err(format!("read at {a:#x}")),
        }
    }

    fn write(&mut self, a: u32, v: u32) -> Result<(), String> {
        if !a.is_multiple_of(4) {
            return Err(format!("unaligned write at {a:#x}"));
        }
        if !(SRAM..0x2004_2000).contains(&a) {
            if !self.wrote && !self.primask {
                self.violation = Some("a register written with interrupts not masked");
            }
            self.wrote = true;
        }
        match a {
            SRAM..0x2004_2000 => {
                if self.stuck != Some(a) {
                    let o = (a - SRAM) as usize;
                    self.sram[o..o + 4].copy_from_slice(&v.to_le_bytes());
                }
            }
            0x1100_0000..SRAM if self.start_up.is_some() => {
                self.io.insert(a, v);
            }
            0x4000_0000..0x6000_0000 => {
                let base = a & !0x3000;
                let old = self.io.get(&base).copied().unwrap_or(0);
                let new = match a & 0x3000 {
                    0 => v,
                    0x1000 => old ^ v,
                    0x2000 => old | v,
                    _ => old & !v,
                };
                self.io.insert(base, new);
                let off = self.io.get(&PSM_FRCE_OFF).copied().unwrap_or(0);
                if base == PSM_FRCE_ON && old & !new & 1 << 15 != 0 && off != 0 {
                    self.violation = Some("FRCE_ON cleared before FRCE_OFF: core 0 reset");
                }
                // SIO in reset loses its levels and output enables.
                if off & 1 << 14 != 0 {
                    (self.out, self.oe) = (0, 0);
                }
            }
            0xD000_0014 => self.out |= v,
            0xD000_0018 => self.out &= !v,
            0xD000_0024 => {
                if let Some((high, low)) = self.safe
                    && (v & high & !self.out != 0 || v & low & self.out != 0)
                {
                    self.violation = Some("an output enabled before its safe level");
                }
                self.oe |= v;
            }
            0xD000_0028 => self.oe &= !v,
            0xD000_0000..0xE000_0000 => {
                self.io.insert(a, v);
            }
            0xE000_0000..=0xE00F_FFFF => {
                if a == AIRCR && v == 0x05FA_0004 {
                    self.reset = true;
                    self.reset_watched = self.io[&WATCHDOG] & WD_ENABLE != 0;
                }
                self.io.insert(a, v);
            }
            _ => return Err(format!("write at {a:#x}")),
        }
        if let Some(s) = &mut self.start_up {
            let armed = self.io.get(&WATCHDOG).is_some_and(|c| c & WD_ENABLE != 0);
            s.wrote(a, v, armed, self.steps);
        }
        Ok(())
    }

    /// `n` bytes (1, 2 or 4) at `a`.
    fn load(&mut self, a: u32, n: u32) -> Result<u32, String> {
        if n == 4 {
            return self.read(a);
        }
        if !a.is_multiple_of(n) {
            return Err(format!("unaligned read at {a:#x}"));
        }
        let w = self.read(a & !3)? >> (8 * (a & 3));
        Ok(w & if n == 1 { 0xFF } else { 0xFFFF })
    }

    fn store(&mut self, a: u32, v: u32, n: u32) -> Result<(), String> {
        if n == 4 {
            return self.write(a, v);
        }
        // A narrow register write reaches every byte lane.
        if self.start_up.is_some() && !(SRAM..0x2004_2000).contains(&a) {
            return self.write(a & !3, v);
        }
        if !a.is_multiple_of(n) || !(SRAM..0x2004_2000).contains(&a) {
            return Err(format!("{n}-byte write at {a:#x}"));
        }
        let o = (a - SRAM) as usize;
        self.sram[o..o + n as usize].copy_from_slice(&v.to_le_bytes()[..n as usize]);
        Ok(())
    }

    fn sram_word(&self, a: u32) -> u32 {
        let o = (a - SRAM) as usize;
        u32::from_le_bytes([
            self.sram[o],
            self.sram[o + 1],
            self.sram[o + 2],
            self.sram[o + 3],
        ])
    }

    fn nz(&mut self, v: u32) -> u32 {
        (self.n, self.z) = (v >> 31 != 0, v == 0);
        v
    }

    fn add(&mut self, a: u32, b: u32, carry: bool) -> u32 {
        let wide = u64::from(a) + u64::from(b) + u64::from(carry);
        let v = wide as u32;
        self.c = wide >> 32 != 0;
        self.v = (a ^ v) & (b ^ v) & 1 << 31 != 0;
        self.nz(v)
    }

    fn sub(&mut self, a: u32, b: u32) -> u32 {
        self.add(a, !b, true)
    }

    fn cond(&self, c: u16) -> bool {
        let yes = match c >> 1 {
            0 => self.z,
            1 => self.c,
            2 => self.n,
            3 => self.v,
            4 => self.c && !self.z,
            5 => self.n == self.v,
            6 => !self.z && self.n == self.v,
            _ => true,
        };
        yes != (c & 1 == 1)
    }

    fn half(&mut self, a: u32) -> Result<u16, String> {
        let w = self.read(a & !3)?;
        Ok((w >> (8 * (a & 2))) as u16)
    }

    /// Runs from `pc` until it is `until`, or a reset.
    fn run(&mut self, pc: u32, until: u32) -> Result<End, String> {
        self.r[15] = pc & !1;
        while self.r[15] != until & !1 {
            self.steps += 1;
            if self.steps > self.limit {
                return Err(format!("no end, at {:#x}", self.r[15]));
            }
            if self.reset {
                return Ok(End::Reset);
            }
            let at = self.r[15];
            if self.start_up.is_some() {
                // A ROM function: nothing to do but return.
                if at < 0x4000 {
                    (self.r[0], self.r[15]) = (0x101, self.r[14] & !1);
                    continue;
                }
                if self.half(at)? == 0xBF20 {
                    return Ok(End::Idle);
                }
            }
            if let Err(e) = self.step() {
                if !std::mem::take(&mut self.vector) {
                    return Err(format!("{at:#x}: {e}"));
                }
                let table = self.io.get(&VTOR).copied().unwrap_or(0);
                let table = if table == 0 { START } else { table };
                self.r[15] = self.read(table + 12)? & !1;
            }
        }
        Ok(End::Reached)
    }

    /// Calls the function at `f`, up to its return or a reset.
    fn call(&mut self, f: u32, r0: u32, sp: u32) -> Result<End, String> {
        (self.r[0], self.r[13], self.r[14]) = (r0, sp, RETURN | 1);
        self.limit = self.steps + 20_000_000; // a panic's log waits for a host
        self.run(f, RETURN)
    }

    fn step(&mut self) -> Result<(), String> {
        let pc = self.r[15];
        let op = self.half(pc)?;
        self.r[15] = pc + 2;
        let (lo, mid, hi) = (
            usize::from(op & 7),
            usize::from(op >> 3 & 7),
            usize::from(op >> 6 & 7),
        );
        let (rd8, imm8) = (usize::from(op >> 8 & 7), u32::from(op & 0xFF));
        let imm5 = u32::from(op >> 6 & 31);
        let jump = |v: u32| v & !1;
        match op >> 11 {
            0b00000 => {
                let v = self.r[mid];
                if imm5 != 0 {
                    self.c = v >> (32 - imm5) & 1 != 0;
                }
                self.r[lo] = self.nz(v << imm5);
            }
            0b00001 => {
                let v = self.r[mid];
                let n = if imm5 == 0 { 32 } else { imm5 };
                self.c = v >> (n - 1) & 1 != 0;
                self.r[lo] = self.nz(v.checked_shr(n).unwrap_or(0));
            }
            0b00010 => {
                let v = self.r[mid] as i32;
                let n = if imm5 == 0 { 32 } else { imm5 };
                self.c = v >> (n - 1) & 1 != 0;
                self.r[lo] = self.nz((v >> n.min(31)) as u32);
            }
            0b00011 => {
                let b = if op & 0x400 != 0 {
                    hi as u32
                } else {
                    self.r[hi]
                };
                let a = self.r[mid];
                self.r[lo] = if op & 0x200 != 0 {
                    self.sub(a, b)
                } else {
                    self.add(a, b, false)
                };
            }
            0b00100 => self.r[rd8] = self.nz(imm8),
            0b00101 => {
                self.sub(self.r[rd8], imm8);
            }
            0b00110 => self.r[rd8] = self.add(self.r[rd8], imm8, false),
            0b00111 => self.r[rd8] = self.sub(self.r[rd8], imm8),
            0b01000 if op & 0x400 == 0 => {
                let (a, b) = (self.r[lo], self.r[mid]);
                match op >> 6 & 15 {
                    0 => self.r[lo] = self.nz(a & b),
                    1 => self.r[lo] = self.nz(a ^ b),
                    // Shifts by a register.
                    k @ (2..=4 | 7) => {
                        let n = b & 0xFF;
                        let (v, c) = match (k, n) {
                            (_, 0) => (a, self.c),
                            (2, 1..=31) => (a << n, a >> (32 - n) & 1 != 0),
                            (2, _) => (0, n == 32 && a & 1 != 0),
                            (3, 1..=31) => (a >> n, a >> (n - 1) & 1 != 0),
                            (3, _) => (0, n == 32 && a >> 31 != 0),
                            (4, 1..=31) => ((a as i32 >> n) as u32, a >> (n - 1) & 1 != 0),
                            (4, _) => ((a as i32 >> 31) as u32, a >> 31 != 0),
                            _ => {
                                let v = a.rotate_right(n & 31);
                                (v, v >> 31 != 0)
                            }
                        };
                        self.c = c;
                        self.r[lo] = self.nz(v);
                    }
                    5 => self.r[lo] = self.add(a, b, self.c),
                    6 => self.r[lo] = self.add(a, !b, self.c),
                    8 => {
                        self.nz(a & b);
                    }
                    9 => self.r[lo] = self.sub(0, b),
                    10 => {
                        self.sub(a, b);
                    }
                    11 => {
                        self.add(a, b, false);
                    }
                    12 => self.r[lo] = self.nz(a | b),
                    13 => self.r[lo] = self.nz(a.wrapping_mul(b)),
                    14 => self.r[lo] = self.nz(a & !b),
                    _ => self.r[lo] = self.nz(!b),
                }
            }
            0b01000 => {
                let m = usize::from(op >> 3 & 15);
                let d = lo | usize::from(op >> 4 & 8);
                let v = if m == 15 { pc + 4 } else { self.r[m] };
                match op >> 8 & 3 {
                    // As a destination too, the PC reads 4 ahead (jump tables).
                    0 if d == 15 => self.r[d] = (pc + 4).wrapping_add(v),
                    0 => self.r[d] = self.r[d].wrapping_add(v),
                    1 => {
                        self.sub(self.r[d], v);
                    }
                    2 => self.r[d] = v,
                    _ => {
                        if v & 1 == 0 {
                            return Err(format!("jump to {v:#x}: no Thumb bit"));
                        }
                        if op & 0x80 != 0 {
                            self.r[14] = (pc + 2) | 1;
                        }
                        self.r[15] = jump(v);
                    }
                }
                if d == 15 && op >> 8 & 3 != 3 {
                    self.r[15] = jump(self.r[15]);
                }
            }
            0b01001 => self.r[rd8] = self.read(((pc + 4) & !3) + 4 * imm8)?,
            0b01010 | 0b01011 => {
                let a = self.r[mid].wrapping_add(self.r[hi]);
                match op >> 9 & 7 {
                    0 => self.store(a, self.r[lo], 4)?,
                    1 => self.store(a, self.r[lo], 2)?,
                    2 => self.store(a, self.r[lo], 1)?,
                    3 => self.r[lo] = self.load(a, 1)? as u8 as i8 as u32,
                    4 => self.r[lo] = self.load(a, 4)?,
                    5 => self.r[lo] = self.load(a, 2)?,
                    6 => self.r[lo] = self.load(a, 1)?,
                    _ => self.r[lo] = self.load(a, 2)? as u16 as i16 as u32,
                }
            }
            0b01100 => self.store(self.r[mid].wrapping_add(4 * imm5), self.r[lo], 4)?,
            0b01101 => self.r[lo] = self.load(self.r[mid].wrapping_add(4 * imm5), 4)?,
            0b01110 => self.store(self.r[mid].wrapping_add(imm5), self.r[lo], 1)?,
            0b01111 => self.r[lo] = self.load(self.r[mid].wrapping_add(imm5), 1)?,
            0b10000 => self.store(self.r[mid].wrapping_add(2 * imm5), self.r[lo], 2)?,
            0b10001 => self.r[lo] = self.load(self.r[mid].wrapping_add(2 * imm5), 2)?,
            0b10100 => self.r[rd8] = ((pc + 4) & !3) + 4 * imm8,
            0b10101 => self.r[rd8] = self.r[13] + 4 * imm8,
            0b10010 => self.write(self.r[13] + 4 * imm8, self.r[rd8])?,
            0b10011 => self.r[rd8] = self.read(self.r[13] + 4 * imm8)?,
            0b10110 if op >> 8 == 0xB0 => {
                let d = 4 * u32::from(op & 0x7F);
                self.r[13] = if op & 0x80 != 0 {
                    self.r[13] - d
                } else {
                    self.r[13] + d
                };
            }
            0b10110 if op >> 8 == 0xB2 => {
                let v = self.r[mid];
                self.r[lo] = match op >> 6 & 3 {
                    0 => v as u16 as i16 as u32,
                    1 => v as u8 as i8 as u32,
                    2 => v & 0xFFFF,
                    _ => v & 0xFF,
                };
            }
            0b10111 if op >> 8 == 0xBA => {
                let v = self.r[mid];
                self.r[lo] = match op >> 6 & 3 {
                    0 => v.swap_bytes(),
                    1 => v.swap_bytes().rotate_left(16),
                    3 => (v as u16).swap_bytes() as i16 as u32,
                    _ => return Err(format!("instruction {op:#x}")),
                };
            }
            0b10110 if op == 0xB672 => self.primask = true,
            0b10110 if op == 0xB662 => self.primask = false,
            0b10110 if op >> 9 == 0b1011010 => {
                let list = (0..8).filter(|i| op & 1 << i != 0).collect::<Vec<usize>>();
                let lr = op & 0x100 != 0;
                let mut sp = self.r[13] - 4 * (list.len() as u32 + u32::from(lr));
                self.r[13] = sp;
                for i in list.into_iter().chain(lr.then_some(14)) {
                    self.write(sp, self.r[i])?;
                    sp += 4;
                }
            }
            0b10111 if op >> 9 == 0b1011110 => {
                for i in (0..8).filter(|i| op & 1 << i != 0) {
                    self.r[i] = self.read(self.r[13])?;
                    self.r[13] += 4;
                }
                if op & 0x100 != 0 {
                    self.r[15] = jump(self.read(self.r[13])?);
                    self.r[13] += 4;
                }
            }
            0b10111 if op >> 8 == 0xBF && op & 0xF == 0 => {} // nop, wfe, sev
            0b11000 | 0b11001 => {
                let mut a = self.r[rd8];
                for i in (0..8).filter(|i| op & 1 << i != 0) {
                    if op & 0x800 != 0 {
                        self.r[i] = self.read(a)?;
                    } else {
                        self.write(a, self.r[i])?;
                    }
                    a += 4;
                }
                if op & 0x800 == 0 || op & 1 << rd8 == 0 {
                    self.r[rd8] = a;
                }
            }
            0b11010 | 0b11011 => {
                if op >> 9 & 7 == 7 {
                    return Err(format!("{op:#x}: udf or svc"));
                }
                if self.cond(op >> 8 & 15) {
                    self.r[15] = (pc + 4).wrapping_add((i32::from(imm8 as i8) * 2) as u32);
                }
            }
            0b11100 => {
                let d = (i32::from((op << 5) as i16) >> 4) as u32;
                self.r[15] = (pc + 4).wrapping_add(d);
            }
            0b11110 => {
                let low = self.half(pc + 2)?;
                self.r[15] = pc + 4;
                match (op, low) {
                    (0xF3BF, 0x8F40..=0x8F6F) => {} // dsb, dmb, isb
                    (0xF380..=0xF38F, 0x8808) => self.r[13] = self.r[usize::from(op & 15)],
                    (0xF380..=0xF38F, 0x8810) => {
                        self.primask = self.r[usize::from(op & 15)] & 1 != 0;
                    }
                    (0xF380..=0xF38F, 0x8814) => self.control = self.r[usize::from(op & 15)],
                    // mrs: PRIMASK, CONTROL, MSP; the others read 0.
                    (0xF3EF, l) if l & 0xF000 == 0x8000 => {
                        self.r[usize::from(l >> 8 & 15)] = match l & 0xFF {
                            8 => self.r[13],
                            16 => u32::from(self.primask),
                            20 => self.control,
                            _ => 0,
                        };
                    }
                    _ => match bl_target(pc, op, low) {
                        Some(to) => {
                            self.r[14] = (pc + 4) | 1;
                            self.r[15] = to;
                        }
                        None => return Err(format!("{op:#x} {low:#x}")),
                    },
                }
            }
            _ => return Err(format!("instruction {op:#x}")),
        }
        Ok(())
    }
}

/// The target of the `bl` at `at`, if `op` and `low` are one.
fn bl_target(at: u32, op: u16, low: u16) -> Option<u32> {
    if op >> 11 != 0b11110 || low & 0xD000 != 0xD000 {
        return None;
    }
    let s = u32::from(op >> 10 & 1);
    let i = |b: u16| u32::from(low >> b & 1) ^ s ^ 1;
    let d = (s.wrapping_neg() << 24)
        | i(13) << 23
        | i(11) << 22
        | u32::from(op & 0x3FF) << 12
        | u32::from(low & 0x7FF) << 1;
    Some((at + 4).wrapping_add(d))
}

/// The address of the symbol `name` in the ELF's symbol table; with
/// `suffix`, of the one whose (mangled) name ends with `name`.
fn symbol(elf: &[u8], name: &str, suffix: bool) -> Option<u32> {
    let w = |o: usize| Some(u32::from_le_bytes(elf.get(o..o + 4)?.try_into().ok()?));
    let h = |o: usize| {
        Some(usize::from(u16::from_le_bytes(
            elf.get(o..o + 2)?.try_into().ok()?,
        )))
    };
    let section = |i: usize| Some(w(0x20)? as usize + i * h(0x2E)?);
    for i in 0..h(0x30)? {
        let s = section(i)?;
        if w(s + 4)? != 2 {
            continue;
        }
        let strings = w(section(w(s + 24)? as usize)? + 16)? as usize;
        let (at, size) = (w(s + 16)? as usize, w(s + 20)? as usize);
        for e in (at..at + size).step_by(16) {
            let n = strings + w(e)? as usize;
            let all = elf.get(n..)?;
            let all = &all[..all.iter().position(|b| *b == 0)?];
            let hit = if suffix {
                all.ends_with(name.as_bytes())
            } else {
                all == name.as_bytes()
            };
            if hit {
                return w(e + 4).map(|v| v & !1);
            }
        }
    }
    None
}

fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [elf, board, link] = args.as_slice() else {
        return Err("usage: rp_boot_check <ELF> <board file> <link>".into());
    };
    let elf = std::fs::read(elf).map_err(|e| format!("{elf}: {e}"))?;
    let board =
        kiseki_board::Board::load(std::path::Path::new(board)).map_err(|e| format!("{e:?}"))?;
    let device = board.resolve(&kiseki_board::DeviceChoices {
        link: Some(link.clone()),
        ..Default::default()
    })?;
    let safe = kiseki_fw_support::tables::rp2040_safe_words(&device)?;
    let safe = Some((safe.high, safe.low));
    let image = kiseki_flash::image::flat_binary(&elf, START, 0x1020_0000)?;
    let sym = |n: &str| symbol(&elf, n, false).ok_or(format!("no symbol {n}"));
    let rust = |n: &str| symbol(&elf, n, true).ok_or(format!("no symbol *{n}"));
    let main = sym("main")?;
    let word = |o: usize| u32::from_le_bytes([image[o], image[o + 1], image[o + 2], image[o + 3]]);
    let entry = word(4);

    // The whole image, up to the entry point of the Rust program.
    let mut c = Cpu::new(&image);
    c.safe = safe;
    let reset = sym("Reset")?;
    if c.run(entry, reset)? != End::Reached {
        return Err("the whole image was refused".into());
    }
    let check = |ok: bool, what: &str| if ok { Ok(()) } else { Err(what.to_string()) };
    check(
        c.seen && !c.early,
        "the image was read before the pins were safe",
    )?;
    check(c.pins_safe(), "the pins are not at their safe levels")?;
    check(
        c.out & 1 == 1 || link != "can",
        "CAN TX (GPIO0) is not high",
    )?;
    check(
        c.io[&WATCHDOG] & WD_ENABLE == 0,
        "the watchdog still counts",
    )?;
    check(
        c.io[&ROSC_CTRL] >> 12 & 0xFFF != 0xD1E,
        "the ring oscillator is off",
    )?;
    check(c.io[&RESETS] == boot::RP2040_QUIET_RESETS, "RESETS")?;
    check(c.io[&0x4001_0004] == 0, "core 1 or SIO held in reset")?;
    check(c.io[&ICER] == u32::MAX, "interrupts left enabled")?;
    check(c.io[&0xE000_E010] == 0, "SysTick left on")?;
    check(c.io[&VTOR] == START, "VTOR")?;
    check(c.control == 0 && !c.primask, "CONTROL or PRIMASK")?;
    check(c.r[13] == word(0), "SP")?;
    check(
        c.sram.iter().all(|b| *b == 0xA5),
        "RAM written before the check",
    )?;
    let checked = c.steps;
    check(
        c.run(reset, main)? == End::Reached,
        "no way from Reset to main",
    )?;
    check(
        c.pins_safe(),
        "the pins left their safe levels after the check",
    )?;
    let (from, to, load) = (
        sym("__kiseki_ram_start")? - SRAM,
        sym("__kiseki_ram_end")? - SRAM,
        (sym("__kiseki_ram_load")? - START) as usize,
    );
    let len = (to - from) as usize;
    check(
        c.sram[from as usize..to as usize] == image[load..load + len],
        "the SRAM image is not the flash image",
    )?;
    check(c.violation.is_none(), c.violation.unwrap_or_default())?;
    let at_main = c;

    // `main`'s set-up, on a chip whose watchdog the head has stopped.
    let mut c = at_main.clone();
    (c.safe, c.start_up) = (None, Some(StartUp::default()));
    c.limit = c.steps + 30_000_000;
    let from = c.steps;
    check(c.run(main, RETURN)? == End::Idle, "main never idles")?;
    if let Some(s) = &c.start_up {
        s.check(from, c.steps)?;
    }

    // A reset into Katapult: the request, nothing running that Katapult
    // does not expect, no watchdog and no mark.
    let [lo, hi] = boot::katapult_request_words();
    let to_katapult = |c: &Cpu, what: &str| -> Result<(), String> {
        let e = |m: &str| Err(format!("{what}: {m}"));
        let slot = boot::RP2040_KATAPULT_SLOT;
        match () {
            () if !c.reset => e("no processor reset"),
            () if c.reset_watched => e("reset with the watchdog counting"),
            () if c.sram_word(slot) != lo || c.sram_word(slot + 4) != hi => e("no request"),
            () if c.io[&RESETS] != boot::RP2040_HANDOVER_RESETS => e("RESETS"),
            () if c.io[&SCRATCH0] != 0 => e("the watchdog mark"),
            () => c.violation.map_or(Ok(()), e),
        }
    };

    // Every image that must not run.
    let mut n = 0;
    let mut refused = |what: String, bytes: &[u8]| -> Result<(), String> {
        n += 1;
        let mut c = Cpu::new(bytes);
        c.vector = true;
        let e = |m: &str| format!("{what}: {m}");
        match c.run(entry, reset).map_err(|m| e(&m))? {
            End::Reached | End::Idle => return Err(e("started")),
            End::Reset => {}
        }
        let slot = (boot::RP2040_KATAPULT_SLOT - SRAM) as usize;
        let mut want = vec![0xA5; c.sram.len()];
        want[slot..slot + 4].copy_from_slice(&lo.to_le_bytes());
        want[slot + 4..slot + 8].copy_from_slice(&hi.to_le_bytes());
        check(c.sram == want, &e("the request, and nothing else in RAM"))?;
        to_katapult(&c, &what)
    };
    // A first sector cut at a page, after its first: the way to Katapult
    // is whole, the entry may not be.
    for cut in (0x100..0x1000).step_by(0x100) {
        refused(format!("cut at {cut:#x}, erased after it"), &image[..cut])?;
    }
    for cut in (0x1000..image.len()).step_by(0x1000) {
        refused(format!("cut at {cut:#x}, erased after it"), &image[..cut])?;
        let mut old = image.clone();
        old[cut..]
            .iter_mut()
            .for_each(|b| *b = b.rotate_left(3) ^ 0x5A);
        refused(format!("cut at {cut:#x}, another image after it"), &old)?;
    }
    for at in [0, 8, 0x400, image.len() / 2, image.len() - 1] {
        let mut bad = image.clone();
        bad[at] ^= 0x10;
        refused(format!("one bit wrong at {at:#x}"), &bad)?;
    }
    for len in [
        1,
        24,
        image.len() as u32 + 4,
        0x0100_0000,
        u32::MAX,
        u32::MAX - 3,
    ] {
        let mut bad = image.clone();
        bad[16..20].copy_from_slice(&len.to_le_bytes());
        refused(format!("length {len:#x}"), &bad)?;
    }
    // A copy into SRAM that does not read back, of the code or of the
    // vectors.
    for stuck in [sym("__kiseki_ram_start")? + 8, sym("__kiseki_vectors")? + 4] {
        let mut c = Cpu::new(&image);
        c.safe = safe;
        c.stuck = Some(stuck);
        let what = format!("SRAM word {stuck:#x} stuck");
        check(
            c.run(entry, main)? == End::Reset,
            &format!("{what}: ran on"),
        )?;
        to_katapult(&c, &what)?;
    }

    // The ways into Katapult of the running image, from `main`, with the
    // chip such that it shows what they change.
    let ready = |watched: bool| {
        let mut c = at_main.clone();
        c.io.insert(WATCHDOG, if watched { WD_ENABLE } else { 0 });
        c.io.insert(SCRATCH0, ARMED_MAGIC);
        c.io.insert(RESETS, 0);
        (c.reset, c.primask, c.wrote, c.safe) = (false, false, true, None);
        c
    };
    let top = sym("_stack_start")?;
    let stop = rust("6status15stop_crash_loop")?;
    let one = boot::crash_count(0, true).0;
    let two = boot::crash_count(one, true).0;
    for (kept, timed_out, goes) in [(0, true, false), (two, true, true), (two, false, false)] {
        let mut c = ready(true);
        c.io.insert(SCRATCH1, kept);
        if !timed_out {
            c.io.insert(SCRATCH0, 0);
        }
        let what = format!("stop_crash_loop with {kept:#x}, timeout {timed_out}");
        let end = c.call(stop, 0, top)?;
        check(
            c.io[&SCRATCH1] == boot::crash_count(kept, timed_out).0,
            &format!("{what}: the count is not kept"),
        )?;
        if goes {
            to_katapult(&c, &what)?;
        } else {
            check(end == End::Reached, &format!("{what}: reset"))?;
        }
    }

    // A panic, fault or unhandled exception: to Katapult only where no
    // watchdog restarts the chip.
    let panic = rust("4core9panicking18panic_bounds_check")
        .or_else(|_| rust("9panicking18panic_bounds_check"))?;
    // Its `Location`: an empty file name, from RAM above the image.
    let location = 0x2004_1000u32;
    for (name, at, sp) in [
        ("panic", panic, top),
        ("HardFault", sym("HardFault")?, top - 64),
        ("DefaultHandler", sym("DefaultHandler")?, top - 64),
    ] {
        for watched in [false, true] {
            let mut c = ready(watched);
            for i in 0..4 {
                c.write(location + 4 * i, 0)?;
            }
            c.write(location, location)?;
            (c.r[1], c.r[2]) = (0, location);
            c.vector = true;
            let what = format!("{name}, watchdog armed {watched}");
            let end = c.call(at, 0, sp);
            if watched {
                let halted = end.is_err_and(|e| e.starts_with("no end"));
                check(halted && !c.reset, &format!("{what}: does not halt"))?;
                check(
                    c.io[&WATCHDOG] & WD_ENABLE != 0,
                    &format!("{what}: stops the watchdog"),
                )?;
            } else {
                check(end? == End::Reset, &format!("{what}: no reset"))?;
                to_katapult(&c, &what)?;
            }
        }
    }

    // The count is cleared by a host session of ten seconds without a
    // break, and by no shorter one.
    let period = rust("6status14session_period")?;
    let assigned = rust("15can_link_common8ASSIGNED.0")?;
    let mut c = ready(true);
    let periods = |c: &mut Cpu, open: bool, times: u32| -> Result<(), String> {
        c.store(assigned, u32::from(open), 1)?;
        for _ in 0..times {
            check(c.call(period, 0, top)? == End::Reached, "session_period")?;
        }
        Ok(())
    };
    let full = boot::SESSION_CLEARS_COUNT_MS / kiseki_fw_support::status_led::STEP_MS as u32;
    for _ in 0..2 {
        c.io.insert(SCRATCH1, two);
        periods(&mut c, true, full - 1)?;
        check(c.io[&SCRATCH1] == two, "a short session clears the count")?;
        periods(&mut c, true, 1)?;
        check(
            c.io[&SCRATCH1] == 0,
            "a long session does not clear the count",
        )?;
        periods(&mut c, false, 1)?;
    }

    // What the runs above cannot reach: the image calls these.
    let (from, to) = (sym("__kiseki_ram_start")?, sym("__kiseki_ram_end")?);
    let called = |f: u32| {
        (from..to - 3).step_by(2).any(|a| {
            let w = at_main.sram_word(a & !3) >> (8 * (a & 2));
            let low = if a & 2 == 0 {
                at_main.sram_word(a) >> 16
            } else {
                at_main.sram_word(a + 2) & 0xFFFF
            };
            bl_target(a, w as u16, low as u16) == Some(f)
        })
    };
    for (name, f) in [("stop_crash_loop", stop), ("session_period", period)] {
        check(called(f), &format!("nothing calls {name}"))?;
    }

    println!(
        "rp_boot_check: {} bytes start after {checked} instructions with the pins safe; {n} damaged images go back to Katapult, as do a failed copy, three crashes and a crash with the watchdog off",
        image.len()
    );
    Ok(())
}
