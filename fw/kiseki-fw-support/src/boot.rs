// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Reboot-to-bootloader rules (no_std, host-testable).
//!
//! * The Katapult bootloader-request convention as an interface fact (see
//!   `docs/katapult-interface.md`): a 64-bit request value left in the last
//!   8 bytes of RAM across a system reset.
//! * The USB CDC-ACM "1200-baud touch": the host opens the port, sets the line
//!   coding to [`TOUCH_BAUD`] and closes it (DTR drops). Only that falling DTR
//!   edge while the line coding is 1200 baud asks for the bootloader, so an
//!   ordinary session (any other baud rate, or a 1200-baud port that stays
//!   open) never triggers it.

use core::sync::atomic::{AtomicU32, Ordering};

/// The delay the reply to `kiseki/bootloader/enter` states
/// (`kiseki_fw_core::BOOTLOADER_REBOOT_DELAY_MS`).
pub const REBOOT_DELAY_MS: u32 = 100;

/// Line coding that marks a bootloader request.
pub const TOUCH_BAUD: u32 = 1200;

/// Katapult's "stay in the bootloader" request value (64 bit).
pub const KATAPULT_REQUEST: u64 = 0x5984_E3FA_6CA1_589B;

/// Bytes at the top of RAM that Katapult reads the request from.
pub const KATAPULT_SLOT_BYTES: u32 = 8;

/// Where Katapult on an RP2040 reads the request: 1 KiB below the end of
/// the 264 KiB, in SRAM5, not the last 8 bytes
/// (`docs/katapult-interface.md`, "RP2040"). The image's RAM ends at
/// 0x2004_0000, and the ROM's own use of SRAM5 is its last 256 bytes.
pub const RP2040_KATAPULT_SLOT: u32 = 0x2004_1C00;

/// RP2040 RESETS bits (datasheet 2.14.3, Table 202) an image puts in reset
/// when it hands the chip to Katapult by a processor reset, which leaves
/// every peripheral as it is: all but IO_QSPI (6) and PADS_QSPI (9), which
/// the flash is read through, the two PLLs (12, 13), which may clock the
/// core, and SYSCFG (18).
pub const RP2040_HANDOVER_RESETS: u32 =
    0x01FF_FFFF & !(1 << 6 | 1 << 9 | 1 << 12 | 1 << 13 | 1 << 18);

/// The same while the image boots and holds its safe pins: IO_BANK0 (5) and
/// PADS_BANK0 (8) stay out of reset.
pub const RP2040_QUIET_RESETS: u32 = RP2040_HANDOVER_RESETS & !(1 << 5 | 1 << 8);

/// Watchdog timeouts in a row, with no host session between them, after
/// which an image behind Katapult waits there instead of starting again.
pub const CRASH_LIMIT: u32 = 3;

/// The upper bits of a crash count in a scratch register, whose content
/// after a power-on is not relied on ("KC").
const CRASH_MAGIC: u32 = 0x4b43_0000;

/// The crash count at boot: `kept` is the scratch register's content,
/// `timed_out` whether this boot follows a timeout of this firmware's own
/// watchdog. Returns the register's new content, and whether to go to the
/// bootloader now; the count then starts again, so that the next image, or
/// this one after a power cycle, gets its three starts.
pub const fn crash_count(kept: u32, timed_out: bool) -> (u32, bool) {
    if !timed_out {
        return (0, false);
    }
    let before = if kept & 0xFFFF_0000 == CRASH_MAGIC {
        kept & 0xFFFF
    } else {
        0
    };
    let now = before.saturating_add(1);
    if now >= CRASH_LIMIT {
        (0, true)
    } else {
        (CRASH_MAGIC | now, false)
    }
}

/// The request as the two little-endian 32-bit words in address order
/// (Cortex-M is little-endian): low word at the slot address, high word 4
/// bytes above.
pub const fn katapult_request_words() -> [u32; 2] {
    [KATAPULT_REQUEST as u32, (KATAPULT_REQUEST >> 32) as u32]
}

/// Leave the request in `slot`, the last 8 bytes of RAM; a system reset then
/// starts Katapult.
pub fn store_katapult_request(slot: &[AtomicU32; 2]) {
    for (s, v) in slot.iter().zip(katapult_request_words()) {
        s.store(v, Ordering::Relaxed);
    }
}

/// When a device that answered `kiseki/bootloader/enter` resets: the reply
/// needs time to leave.
#[derive(Clone, Copy, Debug, Default)]
pub struct RebootTimer(Option<u32>);

impl RebootTimer {
    /// Whether to reset now, `REBOOT_DELAY_MS` after `pending` was first
    /// seen. Call it in every pass of the loop with the device tick.
    pub fn due(&mut self, pending: bool, now: u32, ticks_per_ms: u32) -> bool {
        if !pending {
            return false;
        }
        let since = now.wrapping_sub(*self.0.get_or_insert(now));
        since > REBOOT_DELAY_MS.saturating_mul(ticks_per_ms)
    }
}

/// Address of the request slot for RAM at `origin` of `len` bytes: the last
/// 8 bytes. `None` if RAM is too small or the end would overflow.
pub const fn katapult_slot_addr(origin: u32, len: u32) -> Option<u32> {
    match origin.checked_add(len) {
        Some(end) if len >= KATAPULT_SLOT_BYTES => end.checked_sub(KATAPULT_SLOT_BYTES),
        _ => None,
    }
}

/// A Katapult image's RAM ([`katapult_layout`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KatapultLayout {
    /// Start of the region `.data`, `.bss` and the rest link into (the
    /// linker's `RAM`).
    pub ram_origin: u32,
    /// Its length in bytes.
    pub ram_len: u32,
    /// The request slot's address (8 bytes).
    pub slot: u32,
    /// The stack on its own below the slot, as (lowest address, top =
    /// `slot`), when the application's RAM is above the slot; `None`: the
    /// stack at the end of `RAM` as usual.
    pub stack: Option<(u32, u32)>,
}

/// A Katapult image's RAM: the region the application links into, the
/// request slot and where the stack goes, for a part with `part_len` bytes
/// of RAM at `origin` whose Katapult build was configured with
/// `katapult_len` bytes there (the slot is the last 8 bytes of Katapult's
/// RAM, `docs/katapult-interface.md`).
///
/// * Katapult sized for the whole RAM (every chip with a build row): the RAM
///   less its last 8 bytes, the slot above it, the stack at the top of
///   that RAM (cortex-m-rt's default). No stack region. (Where
///   [`crate::chip::stack_below_statics`] says so, the F103, `build.rs`
///   then puts the stack at the bottom of that RAM instead, K-618.)
/// * Katapult sized for less (its STM32F103 build: 20 KiB on every F103
///   but the x6, while an F103xE has 64; no xE has a build row since the
///   toolhead read as an xB, K-549): both parts are used when the part
///   above Katapult's RAM is the larger (ksk-151w, user 2026-12-08): the
///   application's RAM (`.data`, `.bss`) from the end of Katapult's RAM to
///   the end of the part, and the stack below the slot, from the slot down
///   to `origin`, so a stack overflow runs off the bottom of the SRAM
///   instead of over the statics. Otherwise (a part not larger than twice
///   Katapult's RAM) the part below the slot with the stack at its top, as
///   for the whole RAM.
///
/// `None` if Katapult's RAM is larger than the part's, too small for the
/// slot, or an address would overflow.
pub const fn katapult_layout(
    origin: u32,
    part_len: u32,
    katapult_len: u32,
) -> Option<KatapultLayout> {
    if katapult_len > part_len {
        return None;
    }
    let Some(slot) = katapult_slot_addr(origin, katapult_len) else {
        return None;
    };
    // Neither saturates: `slot` exists, so katapult_len >= 8, and
    // katapult_len <= part_len.
    let below = katapult_len.saturating_sub(KATAPULT_SLOT_BYTES);
    let above = part_len.saturating_sub(katapult_len);
    if above > below {
        match slot.checked_add(KATAPULT_SLOT_BYTES) {
            Some(start) => Some(KatapultLayout {
                ram_origin: start,
                ram_len: above,
                slot,
                // `below` > 0 is not guaranteed (Katapult's RAM of exactly
                // 8 bytes): no stack region then.
                stack: if below > 0 {
                    Some((origin, slot))
                } else {
                    None
                },
            }),
            None => None,
        }
    } else {
        Some(KatapultLayout {
            ram_origin: origin,
            ram_len: below,
            slot,
            stack: None,
        })
    }
}

/// What a control-line change means.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LineEvent {
    /// DTR changed: a host session opened or closed the port.
    pub session_changed: bool,
    /// The host asked for the bootloader (DTR fell while at 1200 baud).
    pub bootloader_request: bool,
}

/// Tracks DTR across CDC-ACM control changes.
#[derive(Clone, Copy, Debug, Default)]
pub struct TouchDetector {
    dtr: bool,
}

impl TouchDetector {
    /// No session open.
    pub const fn new() -> Self {
        Self { dtr: false }
    }

    /// USB disconnected or reset: forget DTR. A disconnect is never a request.
    pub fn reset(&mut self) {
        self.dtr = false;
    }

    /// The host changed the line coding (`baud`) and/or DTR (`dtr`).
    pub fn update(&mut self, baud: u32, dtr: bool) -> LineEvent {
        let was = core::mem::replace(&mut self.dtr, dtr);
        LineEvent {
            session_changed: was != dtr,
            bootloader_request: was && !dtr && baud == TOUCH_BAUD,
        }
    }
}

/// Behind Katapult: how long a host session must last without a break
/// before it clears the crash count, so that a crash that the host's own
/// traffic causes still counts.
pub const SESSION_CLEARS_COUNT_MS: u32 = 10_000;

/// One supervisor period of `period_ms` with `held_ms` of session before
/// it: the new length of the session, and whether it clears the count.
pub const fn session_held(held_ms: u32, open: bool, period_ms: u32) -> (u32, bool) {
    if !open {
        return (0, false);
    }
    let ms = held_ms.saturating_add(period_ms);
    (ms, ms >= SESSION_CLEARS_COUNT_MS)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Boots in order (`true`: after a watchdog timeout); the boots that
    /// went to the bootloader.
    fn boots(first: u32, timeouts: &[bool]) -> Vec<usize> {
        let mut kept = first;
        let mut to_bootloader = Vec::new();
        for (i, &t) in timeouts.iter().enumerate() {
            let (k, go) = crash_count(kept, t);
            kept = k;
            if go {
                to_bootloader.push(i);
            }
        }
        to_bootloader
    }

    #[test]
    fn three_timeouts_in_a_row_go_to_the_bootloader() {
        // Power-on, then a crash loop: the third timeout, then every third.
        assert_eq!(boots(0, &[false, true, true, true]), [3]);
        assert_eq!(boots(0, &[true; 7]), [2, 5]);
        // Any other reset between them starts the count again.
        assert!(boots(0, &[true, true, false, true, true]).is_empty());
        // So does a host session, which clears the register.
        let (two, _) = crash_count(crash_count(0, true).0, true);
        assert!(crash_count(two, true).1);
        assert!(!crash_count(0, true).1);
        // What the register holds by chance is no count.
        for junk in [1, 2, 3, 0xFFFF_FFFF, 0x4b53_4b57, 0x4b44_0002] {
            assert!(boots(junk, &[true, true]).is_empty(), "{junk:#x}");
        }
        // A count that cannot be: to the bootloader, no overflow.
        assert!(crash_count(CRASH_MAGIC | 0xFFFF, true).1);
    }

    #[test]
    fn only_a_session_of_ten_seconds_without_a_break_clears_the_count() {
        let mut ms = 0;
        for i in 1..=300 {
            let (m, clear) = session_held(ms, true, 100);
            assert_eq!(clear, i >= 100, "period {i}");
            ms = m;
        }
        assert_eq!(session_held(ms, false, 100), (0, false));
        assert_eq!(session_held(9_800, true, 100), (9_900, false));
        assert_eq!(session_held(u32::MAX, true, 100), (u32::MAX, true));
    }

    #[test]
    fn words_are_little_endian_halves() {
        assert_eq!(katapult_request_words(), [0x6CA1_589B, 0x5984_E3FA]);
        let [lo, hi] = katapult_request_words();
        let mut b = [0u8; 8];
        b[..4].copy_from_slice(&lo.to_le_bytes());
        b[4..].copy_from_slice(&hi.to_le_bytes());
        assert_eq!(u64::from_le_bytes(b), KATAPULT_REQUEST);
    }

    #[test]
    fn the_rp2040_hands_over_all_but_flash_plls_and_syscfg() {
        // DS 2.14.3, Table 202: 25 blocks, bits 0 to 24.
        assert_eq!(RP2040_HANDOVER_RESETS, 0x01FB_CDBF);
        assert_eq!(RP2040_QUIET_RESETS, 0x01FB_CC9F);
        for (bit, held) in [
            (2, true),
            (10, true),
            (11, true),
            (14, true),
            (24, true),
            (6, false),
        ] {
            assert_eq!(RP2040_HANDOVER_RESETS & 1 << bit != 0, held, "bit {bit}");
            assert_eq!(RP2040_QUIET_RESETS & 1 << bit != 0, held, "bit {bit}");
        }
        // Above the image's 256 KiB, below the 256 bytes the ROM uses.
        const { assert!(RP2040_KATAPULT_SLOT >= 0x2004_0000 && RP2040_KATAPULT_SLOT < 0x2004_1F00) };
    }

    #[test]
    fn the_stored_request_is_what_katapult_reads() {
        let slot = [AtomicU32::new(7), AtomicU32::new(7)];
        store_katapult_request(&slot);
        let [lo, hi] = slot.map(|w| u64::from(w.into_inner()));
        assert_eq!(hi << 32 | lo, KATAPULT_REQUEST);
    }

    #[test]
    fn the_reboot_waits_for_the_reply_across_the_tick_wrap() {
        let mut r = RebootTimer::default();
        let t = u32::MAX - 1_000;
        assert!(!r.due(false, t.wrapping_sub(900_000), 1_000));
        assert!(!r.due(true, t, 1_000));
        assert!(!r.due(true, t.wrapping_add(100_000), 1_000));
        assert!(r.due(true, t.wrapping_add(100_001), 1_000));
    }

    #[test]
    fn slot_is_last_8_bytes() {
        // STM32G0B1: 144 KiB at 0x2000_0000.
        assert_eq!(
            katapult_slot_addr(0x2000_0000, 144 * 1024),
            Some(0x2002_3FF8)
        );
        assert_eq!(katapult_slot_addr(0x2000_0000, 4), None);
        assert_eq!(katapult_slot_addr(u32::MAX - 3, 16), None);
    }

    fn l(ram_origin: u32, ram_len: u32, slot: u32, stack: Option<(u32, u32)>) -> KatapultLayout {
        KatapultLayout {
            ram_origin,
            ram_len,
            slot,
            stack,
        }
    }

    #[test]
    fn katapult_for_the_whole_ram_puts_the_slot_at_its_end() {
        // STM32G0B1: unchanged from the slot rule above, the stack at the
        // top of RAM (no stack region).
        assert_eq!(
            katapult_layout(0x2000_0000, 144 * 1024, 144 * 1024),
            Some(l(0x2000_0000, 144 * 1024 - 8, 0x2002_3FF8, None))
        );
    }

    #[test]
    fn a_smaller_katapult_ram_uses_both_sides_of_the_slot() {
        // STM32F103xE (64 KiB) with Katapult's F103 build (20 KiB): the
        // slot at 0x2000_4FF8, .data/.bss in the 44 KiB above it, the
        // stack in the 20 KiB below it (ksk-151w).
        assert_eq!(
            katapult_layout(0x2000_0000, 64 * 1024, 20 * 1024),
            Some(l(
                0x2000_5000,
                44 * 1024,
                0x2000_4FF8,
                Some((0x2000_0000, 0x2000_4FF8))
            ))
        );
        // The stack top is the slot (8-aligned, as cortex-m-rt asserts).
        let k = katapult_layout(0x2000_0000, 64 * 1024, 20 * 1024).unwrap();
        assert_eq!(k.stack.unwrap().1 % 8, 0);
        // The same Katapult on a 20 KiB part (F103C8/CB): the old layout.
        assert_eq!(
            katapult_layout(0x2000_0000, 20 * 1024, 20 * 1024),
            Some(l(0x2000_0000, 20 * 1024 - 8, 0x2000_4FF8, None))
        );
        // A small part above a large Katapult RAM: below wins, no stack region.
        assert_eq!(
            katapult_layout(0x2000_0000, 24 * 1024, 20 * 1024),
            Some(l(0x2000_0000, 20 * 1024 - 8, 0x2000_4FF8, None))
        );
        // Katapult's RAM only the slot: nothing below it for a stack.
        assert_eq!(
            katapult_layout(0x2000_0000, 1024, 8),
            Some(l(0x2000_0008, 1016, 0x2000_0000, None))
        );
    }

    #[test]
    fn impossible_katapult_layouts_are_refused() {
        assert_eq!(katapult_layout(0x2000_0000, 20 * 1024, 64 * 1024), None);
        assert_eq!(katapult_layout(0x2000_0000, 1024, 4), None);
        assert_eq!(katapult_layout(u32::MAX - 15, 16, 16), None);
    }

    #[test]
    fn touch_sequence_requests_bootloader() {
        let mut t = TouchDetector::new();
        // Open (DTR up) at the previous rate, set 1200, close.
        assert!(t.update(115_200, true).session_changed);
        assert!(!t.update(1200, true).bootloader_request);
        let e = t.update(1200, false);
        assert!(e.session_changed && e.bootloader_request);
    }

    #[test]
    fn coalesced_change_still_requests() {
        let mut t = TouchDetector::new();
        t.update(9600, true);
        assert!(t.update(1200, false).bootloader_request);
    }

    #[test]
    fn normal_use_never_requests() {
        let mut t = TouchDetector::new();
        for baud in [9600, 115_200, 250_000] {
            assert!(!t.update(baud, true).bootloader_request);
            assert!(!t.update(baud, false).bootloader_request);
        }
        // 1200 set while closed, or opened at 1200 and kept open.
        assert!(!t.update(1200, false).bootloader_request);
        assert!(!t.update(1200, true).bootloader_request);
        assert!(!t.update(1200, true).bootloader_request);
        // Disconnect forgets DTR: re-enumeration is not a close.
        t.reset();
        assert!(!t.update(1200, false).bootloader_request);
    }
}
