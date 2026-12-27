// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! An image behind Katapult (`bootloader "katapult"`; `docs/rp2040.md`,
//! "Behind Katapult"): the first instructions, the completeness check and
//! the way back into the bootloader.
//!
//! Katapult starts the application after a processor reset, which on this
//! chip resets neither the peripherals nor the clocks (RP2040 datasheet
//! 2.4.2.5), by loading VTOR, SP and the reset vector from 0x1000_4000. It
//! starts whatever is there, a partly written image too. So `.kiseki_head`
//! (the linker region HEAD, 1 KiB at the image's start, inside the first
//! 4 KiB flash sector) is complete in itself: four vectors, the stamp, and
//! the code up to the check. It calls nothing outside itself. The way to
//! Katapult comes first, inside the first 256-byte flash page. Then the
//! entry, in order:
//!
//! 1. Interrupts masked, the watchdog stopped, the ring oscillator on, SIO
//!    and core 1 reset (as `ramimage.rs` steps W and 0).
//! 2. The safe levels, CAN TX high among them: IO_BANK0 and PADS_BANK0 out
//!    of reset, SIO levels and output enables, each safe pin's pad control
//!    at its reset value (DS 2.19.6.3, Table 346: 0x56; Katapult may have
//!    left an output disabled), then `GPIOn_CTRL` = SIO without overrides.
//! 3. Every other block that can act by itself held in reset ([`QUIET`]:
//!    DMA first of all, which could write into the SRAM copy; PIO, PWM,
//!    USB, the timer). `embassy_rp::init` resets and releases them again,
//!    and restarts the clocks from the ring oscillator.
//! 4. NVIC lines disabled and cleared, SysTick stopped, PendSV and SysTick
//!    not pending, VTOR at the head's own vectors, thread mode on MSP, SP
//!    at the image's stack.
//! 5. The check: CRC-32 over the image in flash against the stamp
//!    (`kiseki_flash::image`, written by `cargo fw build` after the link). Equal: cortex-m-rt's `Reset`, which goes on with
//!    the SRAM copy (`ramimage.rs`). Different, or a fault on the way: the
//!    request for Katapult and a processor reset ("to Katapult" below).
//!
//! **To Katapult**, from here, from a failed SRAM copy and from
//! [`reboot`]: the watchdog stopped, the request in
//! [`KATAPULT_REQUEST_SLOT`], every block of [`HANDOVER`] in reset, then
//! SYSRESETREQ. The blocks matter because the reset does not touch them:
//! the terminal force's pad overrides would keep CAN TX high under
//! Katapult, which could then never answer, and a running DMA channel or
//! PIO program would go on beside it. The pins are then in their reset
//! state (inputs, pull-down) until Katapult sets them up.
//!
//! The one `unsafe` item is the `global_asm!` (`docs/decisions.md`,
//! `unsafe` register).

use core::sync::atomic::AtomicU32;
use embassy_rp::pac;
use kiseki_fw_support::boot::{
    RP2040_HANDOVER_RESETS as HANDOVER, RP2040_QUIET_RESETS as QUIET, katapult_request_words,
    store_katapult_request,
};

/// The Katapult request (8 bytes, low word first). `memory.x` places it at
/// Katapult's address by its symbol name: keep the name.
#[used]
static KATAPULT_REQUEST_SLOT: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// Reboot into Katapult; does not return. The caller has let its reply
/// leave. Core 0: thread mode, or the HardFault or default handler.
#[inline(never)] // `rp_boot_check` runs it by its symbol.
pub fn reboot() -> ! {
    cortex_m::interrupt::disable();
    // The pads by their overrides first, then core 1 held in reset, so
    // that nothing drives an output between here and the block resets.
    crate::safe::force_terminal();
    crate::core1::stop();
    // Katapult is not known to feed a watchdog, and the block keeps
    // counting through a processor reset.
    pac::WATCHDOG.ctrl().modify(|w| w.set_enable(false));
    // Asked for, not a timeout (`status::reset_cause`).
    crate::status::clear_armed_mark();
    pac::RESETS.reset().modify(|r| r.0 |= HANDOVER);
    store_katapult_request(&KATAPULT_REQUEST_SLOT);
    cortex_m::peripheral::SCB::sys_reset()
}

/// WATCHDOG scratch 0 (`status::ARMED_SCRATCH`; DS 4.7.6).
const WATCHDOG_SCRATCH0: u32 = 0x4005_800C;
/// ROSC CTRL through its atomic set alias, and the ENABLE code ENABLE
/// (0xFAB, bits 23:12; DS 2.17.7, Table 266).
const ROSC_CTRL_SET: u32 = 0x4006_0000 + 0x2000;
const ROSC_ENABLE: u32 = 0xFAB << 12;
/// RESETS: atomic set alias of RESET (DS 2.14.3).
const RESETS_SET: u32 = 0x4000_C000 + 0x2000;
/// PADS_BANK0 `GPIO0` (`GPIOn` at + 4n; DS 2.19.6.3).
const PADS_GPIO0: u32 = 0x4001_C004;
/// The system control space: SysTick CSR, NVIC ICER and ICPR, ICSR, VTOR,
/// AIRCR (ARMv6-M ARM, DDI 0419C, B3.2 to B3.4).
const SYST_CSR: u32 = 0xE000_E010;
const NVIC_ICER: u32 = 0xE000_E180;
const NVIC_ICPR: u32 = 0xE000_E280;
const SCB_ICSR: u32 = 0xE000_ED04;
/// ICSR PENDSVCLR and PENDSTCLR.
const PEND_CLR: u32 = (1 << 27) | (1 << 25);
/// AIRCR VECTKEY and SYSRESETREQ.
const AIRCR_RESET: u32 = 0x05FA_0004;

// SAFETY: defines the image's first bytes and its entry, reached only from
// a processor reset (Katapult's jump), before any Rust code and before RAM
// is initialised. It uses no memory but registers: the only RAM write is
// the 8-byte request slot, a region of its own that holds nothing else
// (build.rs ASSERTs). Register writes: WATCHDOG CTRL.ENABLE (cleared) and
// scratch 0, ROSC CTRL (ENABLE bits set), PSM FRCE_ON/FRCE_OFF, RESETS, the safe pins' SIO, pad and
// IO_BANK0 registers, SysTick, NVIC, ICSR, VTOR (to the head, 256-byte
// aligned), AIRCR. It reads the image in flash, from the head to a length
// it has checked against the flash window. It leaves with SP at the top of
// the stack region, thread mode, PRIMASK clear, to `Reset`, or never (a
// reset).
#[allow(unsafe_code)]
mod head {
    use crate::ramimage;
    use kiseki_fw_support::boot::RP2040_KATAPULT_SLOT;

    core::arch::global_asm!(
        ".section .kiseki_head, \"ax\"",
        ".balign 256",
        ".global kiseki_head",
        "kiseki_head:",
        "    .word _stack_start",
        "    .word kiseki_boot_entry",
        "    .word kiseki_to_katapult", // NMI
        "    .word kiseki_to_katapult", // HardFault
        // Length in bytes and CRC-32 of the image; both 0 as linked.
        ".global IMAGE_STAMP",
        ".type IMAGE_STAMP, %object",
        ".size IMAGE_STAMP, 8",
        "IMAGE_STAMP:",
        "    .word 0, 0",
        // The request, then the reset. Also the head's NMI and HardFault,
        // and `__pre_init`'s failed copy (ramimage.rs). With its literals
        // inside the image's first flash page of 256 bytes, so that it
        // works when only that page was written; it stops the watchdog
        // itself, as the entry below may not have run.
        ".global kiseki_to_katapult",
        ".type kiseki_to_katapult, %function",
        ".thumb_func",
        "kiseki_to_katapult:",
        "    cpsid i",
        "    ldr r0, ={wd_clr}",
        "    ldr r1, ={wd_enable}",
        "    str r1, [r0]",
        "    ldr r0, ={scratch0}",
        "    movs r1, #0",
        "    str r1, [r0]",
        "    ldr r0, ={resets_set}",
        "    ldr r1, ={handover}",
        "    str r1, [r0]",
        "    ldr r0, ={slot}",
        "    ldr r1, ={request_lo}",
        "    str r1, [r0]",
        "    ldr r1, ={request_hi}",
        "    str r1, [r0, #4]",
        "    dsb",
        "    ldr r0, ={icsr} + 8", // AIRCR
        "    ldr r1, ={aircr_reset}",
        "    str r1, [r0]",
        "    dsb",
        "9:  b 9b",
        "    .ltorg",
        "kiseki_to_katapult_end:",
        // 1. Interrupts, watchdog, SIO and core 1.
        ".global kiseki_boot_entry",
        ".type kiseki_boot_entry, %function",
        ".thumb_func",
        "kiseki_boot_entry:",
        "    cpsid i",
        "    ldr r0, ={wd_clr}",
        "    ldr r1, ={wd_enable}",
        "    str r1, [r0]",
        // The ring oscillator on, which `embassy_rp::init` switches to
        // and waits for without a limit (DS 2.17.7, Table 266: any
        // ENABLE code but DISABLE enables, so setting bits is enough).
        "    ldr r0, ={rosc_set}",
        "    ldr r1, ={rosc_enable}",
        "    str r1, [r0]",
        "    ldr r0, ={psm_on}",
        "    ldr r1, ={proc0}",
        "    bl kiseki_head_write_wait",
        "    ldr r0, ={psm_on} + 4",
        "    ldr r1, ={sio_proc1}",
        "    bl kiseki_head_write_wait",
        "    movs r1, #0",
        "    bl kiseki_head_write_wait",
        "    ldr r0, ={psm_on}",
        "    movs r1, #0",
        "    bl kiseki_head_write_wait",
        // 2. The safe levels.
        "    ldr r0, ={resets_clr}",
        "    ldr r1, ={bank0}",
        "    str r1, [r0]",
        "    ldr r0, ={resets_done}",
        "    ldr r3, ={spin}",
        "2:  ldr r2, [r0]",
        "    ands r2, r1",
        "    cmp r2, r1",
        "    beq 3f",
        "    subs r3, #1",
        "    bne 2b",
        "3:  ldr r0, ={sio}",
        "    ldr r1, ={high}",
        "    str r1, [r0, #0x14]", // GPIO_OUT_SET
        "    ldr r2, ={low}",
        "    str r2, [r0, #0x18]", // GPIO_OUT_CLR
        "    orrs r1, r2",
        "    str r1, [r0, #0x24]", // GPIO_OE_SET
        "    ldr r0, ={io_ctrl0}",
        "    ldr r4, ={pads0}",
        "    movs r2, #5",    // FUNCSEL SIO, no override
        "    movs r5, #0x56", // the pad's reset value
        "    movs r3, #30",
        "4:  lsrs r1, r1, #1",
        "    bcc 5f",
        "    str r5, [r4]",
        "    str r2, [r0]",
        "5:  adds r0, #8",
        "    adds r4, #4",
        "    subs r3, #1",
        "    bne 4b",
        // 3. Nothing else acts by itself.
        "    ldr r0, ={resets_set}",
        "    ldr r1, ={quiet}",
        "    str r1, [r0]",
        // 4. The core as after a reset.
        "    movs r1, #0",
        "    ldr r0, ={syst_csr}",
        "    str r1, [r0]",
        "    mvns r2, r1",
        "    ldr r0, ={icer}",
        "    str r2, [r0]",
        "    ldr r0, ={icpr}",
        "    str r2, [r0]",
        "    ldr r0, ={icsr}",
        "    ldr r2, ={pend_clr}",
        "    str r2, [r0]",
        "    ldr r2, =kiseki_head",
        "    str r2, [r0, #4]", // VTOR
        "    msr CONTROL, r1",
        "    isb",
        "    ldr r0, =_stack_start",
        "    msr MSP, r0",
        "    dsb",
        "    isb",
        // 5. The check. r7 = the head, r8 = length, r9 = CRC, r10 = stamp.
        "    ldr r7, =kiseki_head",
        "    ldr r4, =IMAGE_STAMP",
        "    ldr r5, [r4]",
        "    ldr r6, [r4, #4]",
        // No stamp (both words 0): not checked.
        "    movs r0, r5",
        "    orrs r0, r6",
        "    beq 8f",
        // A length that is no whole number of words, ends inside the
        // head's vectors, or leaves the flash window.
        "    lsls r0, r5, #30",
        "    bne kiseki_refuse",
        "    cmp r5, #24",
        "    bls kiseki_refuse",
        "    ldr r0, =__kiseki_image_max",
        "    cmp r5, r0",
        "    bhi kiseki_refuse",
        "    mov r8, r5",
        "    mov r9, r6",
        "    mov r10, r4",
        "    movs r0, #0",
        "    mvns r0, r0",
        "    movs r1, r7",
        "    movs r2, r4",
        "    bl kiseki_head_crc",
        "    mov r1, r10",
        "    adds r1, #8",
        "    mov r2, r8",
        "    adds r2, r2, r7",
        "    bl kiseki_head_crc",
        "    mvns r0, r0",
        "    cmp r0, r9",
        "    bne kiseki_refuse",
        "8:  cpsie i",
        "    ldr r0, =Reset",
        "    bx r0",
        // Near enough for the check's conditional branches.
        "kiseki_refuse:",
        "    b kiseki_to_katapult",
        // r0 = CRC so far, over the words [r1, r2); reflected CRC-32, a
        // nibble at a time. Clobbers r1, r3-r6.
        ".type kiseki_head_crc, %function",
        ".thumb_func",
        "kiseki_head_crc:",
        "    ldr r6, =kiseki_head_crc_table",
        "11: cmp r1, r2",
        "    bhs 13f",
        "    ldm r1!, {{r3}}",
        "    eors r0, r3",
        "    movs r5, #8",
        "    movs r4, #15",
        "12: movs r3, r0",
        "    ands r3, r4",
        "    lsls r3, r3, #2",
        "    ldr r3, [r6, r3]",
        "    lsrs r0, r0, #4",
        "    eors r0, r3",
        "    subs r5, #1",
        "    bne 12b",
        "    b 11b",
        "13: bx lr",
        // r0 = register, r1 = value: store, then read until it reads back
        // (at most `spin` reads). Clobbers r2, r3.
        ".type kiseki_head_write_wait, %function",
        ".thumb_func",
        "kiseki_head_write_wait:",
        "    str r1, [r0]",
        "    ldr r3, ={spin}",
        "14: ldr r2, [r0]",
        "    cmp r2, r1",
        "    beq 15f",
        "    subs r3, #1",
        "    bne 14b",
        "15: bx lr",
        "    .ltorg",
        "    .balign 4",
        "kiseki_head_crc_table:",
        "    .word 0x00000000, 0x1db71064, 0x3b6e20c8, 0x26d930ac",
        "    .word 0x76dc4190, 0x6b6b51f4, 0x4db26158, 0x5005713c",
        "    .word 0xedb88320, 0xf00f9344, 0xd6d6a3e8, 0xcb61b38c",
        "    .word 0x9b64c2b0, 0x86d3d2d4, 0xa00ae278, 0xbdbdf21c",
        wd_clr = const ramimage::WATCHDOG_CTRL_CLR,
        wd_enable = const ramimage::WATCHDOG_ENABLE,
        scratch0 = const super::WATCHDOG_SCRATCH0,
        rosc_set = const super::ROSC_CTRL_SET,
        rosc_enable = const super::ROSC_ENABLE,
        psm_on = const ramimage::PSM_FRCE_ON,
        proc0 = const ramimage::PSM_PROC0,
        sio_proc1 = const ramimage::PSM_SIO_PROC1,
        resets_set = const super::RESETS_SET,
        resets_clr = const ramimage::RESETS_RESET_CLR,
        resets_done = const ramimage::RESETS_RESET_DONE,
        bank0 = const ramimage::BANK0_BITS,
        spin = const ramimage::RESET_SPIN,
        sio = const ramimage::SIO_BASE,
        high = const crate::board::SAFE_HIGH | crate::board::SPI_CS,
        low = const crate::board::SAFE_LOW,
        io_ctrl0 = const ramimage::IO_GPIO0_CTRL,
        pads0 = const super::PADS_GPIO0,
        quiet = const super::QUIET,
        handover = const super::HANDOVER,
        syst_csr = const super::SYST_CSR,
        icer = const super::NVIC_ICER,
        icpr = const super::NVIC_ICPR,
        icsr = const super::SCB_ICSR,
        pend_clr = const super::PEND_CLR,
        slot = const RP2040_KATAPULT_SLOT,
        request_lo = const super::katapult_request_words()[0],
        request_hi = const super::katapult_request_words()[1],
        aircr_reset = const super::AIRCR_RESET,
    );
}
