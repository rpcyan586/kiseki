// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Clocks, pins, timers, watchdog and reset of the STM32F042 (RM0091 Rev 10).

use core::sync::atomic::{AtomicU32, Ordering};
use kiseki_fw_support::boot::store_katapult_request;
use kiseki_fw_support::boot_check::{self, Fail};
use kiseki_proto::{ResetCause, boot_check as cause};
use stm32_metapac as pac;

/// Device tick rate: TIM2 at the system clock.
pub const TICK_HZ: u32 = 48_000_000;
/// Device ticks per microsecond.
pub const TICKS_PER_US: u32 = TICK_HZ / 1_000_000;

/// The internal oscillator the chip starts on.
const HSI_PER_US: u32 = 8;
/// Longest wait for the crystal. The datasheet gives 2 ms as typical.
const CRYSTAL_US: u32 = 100_000;

/// The interrupt vectors' copy at the start of the SRAM.
#[used]
static RAM_VECTORS: [AtomicU32; VECTORS] = [const { AtomicU32::new(0) }; VECTORS];
/// 16 system vectors and 32 interrupts.
const VECTORS: usize = 48;

/// The lowest words of the stack: anything but [`GUARD`] in them means it
/// overflowed. As many as an exception stacks, so an overflow by one lands
/// here and not in the vectors below. A frame that skips them unwritten is
/// not seen.
#[used]
static STACK_GUARD: [AtomicU32; 8] = [const { AtomicU32::new(0) }; 8];
const GUARD: u32 = 0x5AFE_57AC;

/// Katapult's request, the last 8 bytes of the SRAM.
#[used]
static KATAPULT_SLOT: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// The device tick.
pub fn now() -> u32 {
    pac::TIM2.cnt().read()
}

/// Busy-wait at least `us` µs.
pub fn wait_us(us: u32) {
    let t = now();
    while now().wrapping_sub(t) <= us * TICKS_PER_US {}
}

/// Wait for `f`, at most `us` µs.
pub fn within(us: u32, f: impl Fn() -> bool) -> bool {
    let t = now();
    while !f() {
        if now().wrapping_sub(t) > us * TICKS_PER_US {
            return f();
        }
    }
    true
}

/// Stop here with the interrupts off: the watchdog resets the chip.
pub fn halt() -> ! {
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::nop();
    }
}

/// Start the independent watchdog, 500 ms (LSI 30 to 50 kHz: 0.4 to
/// 0.7 s).
pub fn watchdog_start() {
    let w = pac::IWDG;
    w.kr().write_value(pac::iwdg::regs::Kr(0xCCCC));
    w.kr().write_value(pac::iwdg::regs::Kr(0x5555));
    w.pr().write_value(pac::iwdg::regs::Pr(3));
    w.rlr().write_value(pac::iwdg::regs::Rlr(625));
    // The values pass to the LSI's domain within a few of its periods.
    for _ in 0..10_000 {
        if w.sr().read().0 == 0 {
            break;
        }
    }
    watchdog_feed();
}

/// Feed it.
pub fn watchdog_feed() {
    pac::IWDG.kr().write_value(pac::iwdg::regs::Kr(0xAAAA));
}

/// Before anything touches the stack: thread mode runs on the main stack
/// pointer, which `Reset` has just set. A bootloader that jumped on the
/// process stack pointer would leave the image on the bootloader's stack.
#[allow(unsafe_code)]
// SAFETY: `Reset` calls this symbol once, before the RAM is initialised. The
// body uses `r0`, which the call may change, and no stack or memory.
#[unsafe(naked)]
#[unsafe(no_mangle)]
unsafe extern "C" fn __pre_init() {
    core::arch::naked_asm!("movs r0, #0", "msr CONTROL, r0", "isb", "bx lr")
}

/// First thing of all: no interrupt, pending or enabled, is left from the
/// bootloader. They stay off until [`interrupts_on`].
pub fn interrupts_off() {
    use cortex_m::peripheral::{NVIC, SCB, SYST};
    cortex_m::interrupt::disable();
    // SAFETY: the image has one context until `interrupts_on`, so nothing
    // else uses these registers; masking and clearing breaks no
    // critical section.
    #[allow(unsafe_code)]
    unsafe {
        (*SYST::PTR).csr.write(0);
        (*NVIC::PTR).icer[0].write(u32::MAX);
        (*NVIC::PTR).icpr[0].write(u32::MAX);
    }
    SCB::clear_pendst();
    SCB::clear_pendsv();
}

/// Interrupts on, whatever the mask was at the jump into the image: with it
/// left set the link would be deaf and the watchdog fed.
pub fn interrupts_on() {
    // SAFETY: called once, at the end of the start, outside any critical
    // section; the handlers share only atomics with the loop.
    #[allow(unsafe_code)]
    unsafe {
        cortex_m::interrupt::enable();
    }
}

/// Copy the vectors to the SRAM and map it to address 0 (the core has no
/// vector offset register), and arm the stack guard.
pub fn vectors_to_ram() {
    let table = crate::VECTORS_IN_FLASH as *const [u32; VECTORS];
    // SAFETY: the linker script starts the image, and so the flash region,
    // with the 48-word vector table; nothing writes the flash.
    #[allow(unsafe_code)]
    let table = unsafe { &*table };
    for (to, from) in RAM_VECTORS.iter().zip(table) {
        to.store(*from, Ordering::Relaxed);
    }
    pac::RCC.apb2enr().write(|w| w.set_syscfgen(true));
    // The clock runs once this is read: a write before that can be lost.
    let _ = pac::RCC.apb2enr().read();
    // Written whole: no remap of the bootloader's stays.
    pac::SYSCFG
        .cfgr1()
        .write(|w| w.set_mem_mode(pac::syscfg::vals::MemMode::SRAM));
    // Interrupts would go through the bootloader's vectors.
    if pac::SYSCFG.cfgr1().read().mem_mode() != pac::syscfg::vals::MemMode::SRAM {
        halt();
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    for w in &STACK_GUARD {
        w.store(GUARD, Ordering::Relaxed);
    }
}

/// Whether the guard is whole.
pub fn stack_ok() -> bool {
    STACK_GUARD
        .iter()
        .all(|w| w.load(Ordering::Relaxed) == GUARD)
}

/// Why the chip was reset; clears the flags.
pub fn reset_cause() -> ResetCause {
    let c = pac::RCC.csr().read();
    pac::RCC.csr().modify(|w| w.set_rmvf(true));
    ResetCause {
        power: c.porrstf(),
        pin: c.pinrstf(),
        software: c.sftrstf(),
        independent_watchdog: c.iwdgrstf(),
        window_watchdog: c.wwdgrstf(),
        low_power: c.lpwrrstf(),
        option_byte: c.oblrstf(),
    }
}

/// The peripherals the image uses, clocked and as a reset leaves them,
/// whatever the bootloader did with them; every other one without a clock.
/// Starts the device tick.
fn peripherals() {
    let r = pac::RCC;
    // Whole registers: this also stops the bootloader's DMA.
    r.ahbenr().write(|w| {
        w.set_sramen(true);
        w.set_flashen(true);
        w.set_gpioaen(true);
        w.set_gpioben(true);
    });
    r.apb1enr().write(|w| {
        w.set_tim2en(true);
        w.set_tim3en(true);
        w.set_tim14en(true);
        w.set_i2c1en(true);
        #[cfg(link_can)]
        w.set_canen(true);
        #[cfg(link_usb)]
        w.set_usben(true);
    });
    r.ahbrstr().write(|w| {
        w.set_gpioarst(true);
        w.set_gpiobrst(true);
    });
    r.ahbrstr().write(|_| {});
    r.apb1rstr().write(|w| {
        w.set_tim2rst(true);
        w.set_tim3rst(true);
        w.set_tim14rst(true);
        w.set_i2c1rst(true);
        w.set_canrst(true);
        w.set_usbrst(true);
        w.set_crsrst(true);
    });
    r.apb1rstr().write(|_| {});
    pac::TIM2.arr().write_value(u32::MAX);
    pac::TIM2.cr1().modify(|w| w.set_cen(true));
}

/// The clock tree as a reset leaves it: on the internal oscillator, the PLL
/// and the crystal's off. The PLL's settings and the crystal's bypass can be
/// written only then (RM0091 Rev 10, 6.4.1, 6.4.2), so a tree left running
/// by the bootloader would stay as it is. `Err`: the step that failed.
fn clocks_as_reset() -> Result<(), u32> {
    use pac::rcc::regs::{Cfgr, Cfgr2, Cfgr3, Cir, Cr};
    let r = pac::RCC;
    // HSION and the middle HSITRIM.
    const RESET: Cr = Cr(0x83);
    r.cr().modify(|w| {
        w.set_hsion(true);
        w.set_hsitrim(16);
    });
    if !within(100, || r.cr().read().hsirdy()) {
        return Err(0);
    }
    r.cfgr().write_value(Cfgr(0));
    if !within(100, || r.cfgr().read().sws().to_bits() == 0) {
        return Err(1);
    }
    r.cr().write_value(RESET);
    let stopped = || {
        let c = r.cr().read();
        !c.pllrdy() && !c.hserdy()
    };
    if !within(100, stopped) {
        return Err(2);
    }
    // Again, for the bits that were locked until now.
    r.cr().write_value(RESET);
    r.cfgr().write_value(Cfgr(0));
    r.cfgr2().write_value(Cfgr2(0));
    r.cfgr3().write_value(Cfgr3(0));
    r.cir().write_value(Cir(0));
    Ok(())
}

/// System clock 48 MHz from the crystal by the PLL, the device tick
/// on TIM2, the peripherals' clocks on. Without the crystal, or with one of
/// another frequency, the chip runs from its 48 MHz oscillator, so that the
/// link can say so, and the failure is returned: that clock is no reference
/// for a height.
pub fn clocks() -> Result<(), Fail> {
    use pac::rcc::vals::{Icsw, Pllmul, Pllsrc, Prediv, Sw, Usbsw};
    let r = pac::RCC;
    // Before the clock can rise, by the bootloader's settings or these.
    pac::FLASH.acr().modify(|w| {
        w.set_latency(pac::flash::vals::Latency::WS1);
        w.set_prftbe(true);
    });
    peripherals();
    let reset = |step| Fail::new(cause::RCC_RESET, step, "");
    let limit = |us: u32| us / TICKS_PER_US * HSI_PER_US;
    let mut fail = Fail::new(cause::HSE_START, 0, "");
    let mut ok = true;
    if let Err(step) = clocks_as_reset() {
        fail = reset(step);
        ok = false;
    }
    if ok {
        r.cr().modify(|w| w.set_hseon(true));
        ok = within(limit(CRYSTAL_US), || r.cr().read().hserdy());
    }
    if ok {
        r.cfgr2().modify(|w| w.set_prediv(Prediv::DIV1));
        r.cfgr().modify(|w| {
            w.set_pllsrc(Pllsrc::HSE_DIV_PREDIV);
            w.set_pllmul(Pllmul::from_bits(crate::board::PLL_MUL - 2));
        });
        r.cr().modify(|w| w.set_pllon(true));
        ok = within(limit(CRYSTAL_US), || r.cr().read().pllrdy());
    }
    // The frequency check compares with the internal oscillator, so it says
    // nothing about a PLL that runs from that one.
    if ok
        && !boot_check::f0_pll_from_crystal(
            r.cfgr().read().0,
            r.cfgr2().read().0,
            crate::board::PLL_MUL,
        )
    {
        fail = reset(3);
        ok = false;
    }
    if ok && !switch_to(Sw::PLL1_P) {
        fail = reset(4);
        ok = false;
    }
    if ok {
        let ticks = ticks_per_hsi_window();
        if !boot_check::hsi_window_ok(ticks) {
            fail = Fail::new(cause::CRYSTAL_AFTER, u32::from(ticks), "");
            ok = false;
        }
    }
    // I2C from the system clock (RM0091 Table 95's timings are for 48 MHz).
    r.cfgr3().modify(|w| {
        w.set_i2c1sw(Icsw::SYS);
        w.set_usbsw(if ok { Usbsw::PLL1_P } else { Usbsw::HSI48 });
    });
    if ok {
        // The clock security system: a crystal that stops later raises the
        // NMI, which resets the chip.
        r.cr().modify(|w| w.set_csson(true));
        Ok(())
    } else {
        r.cr2().modify(|w| w.set_hsi48on(true));
        while !r.cr2().read().hsi48rdy() {}
        let _ = switch_to(Sw::HSI48);
        // Trimmed by the USB host's start-of-frame packets.
        r.apb1enr().modify(|w| w.set_crsen(true));
        pac::CRS.cr().modify(|w| {
            w.set_autotrimen(true);
            w.set_cen(true);
        });
        Err(fail)
    }
}

/// The system clock from `sw`, which must be running; whether it is.
fn switch_to(sw: pac::rcc::vals::Sw) -> bool {
    let r = pac::RCC;
    r.cfgr().modify(|w| w.set_sw(sw));
    within(100, || r.cfgr().read().sws().to_bits() == sw.to_bits())
}

/// Ticks of the system clock in [`boot_check::HSI_WINDOW_US`] of the internal
/// 8 MHz oscillator, which does not depend on the crystal; 0 when nothing
/// was counted. TIM14 captures every 8th edge of the clock output, the
/// oscillator divided by 128; the output reaches no pin (RM0091 Rev 10,
/// 6.2.13 "Internal/external clock measurement with TIM14").
fn ticks_per_hsi_window() -> u16 {
    use pac::rcc::vals::{Mcopre, Mcosel};
    pac::RCC.cfgr().modify(|w| {
        w.set_mcosel(Mcosel::HSI);
        w.set_mcopre(Mcopre::DIV128);
    });
    let t = pac::TIM14;
    t.or().write_value(3);
    t.arr().write_value(pac::timer::regs::ArrCore(0xFFFF));
    t.ccmr_input(0).write(|w| {
        w.set_ccs(0, pac::timer::vals::CcmrInputCcs::TI4);
        w.set_icpsc(0, 3);
    });
    t.ccer().write(|w| w.set_cce(0, true));
    t.cr1().write(|w| w.set_cen(true));
    let edge = || {
        let _ = within(4 * boot_check::HSI_WINDOW_US, || t.sr().read().ccif(0));
        let missing = !t.sr().read().ccif(0);
        // Reading the capture clears its flag.
        (t.ccr(0).read().0 as u16, missing)
    };
    // The first capture may be the prescaler's start.
    edge();
    let (a, _) = edge();
    let (b, missing) = edge();
    t.cr1().write(|_| {});
    if missing { 0 } else { b.wrapping_sub(a) }
}

/// The LDC1612's reference on its CLKIN: the timer clock divided, half of
/// each period high, from TIM3 channel 1. Nothing stops it again.
pub fn reference_clock() {
    use pac::timer::vals::Ocm;
    alternate(pac::GPIOB, 4, 1);
    let t = pac::TIM3;
    t.arr()
        .write_value(pac::timer::regs::ArrCore(crate::board::CLKIN_DIV - 1));
    t.ccr(0)
        .write_value(pac::timer::regs::Ccr1ch(crate::board::CLKIN_DIV / 2));
    t.ccmr_output(0).modify(|w| w.set_ocm(0, Ocm::PWM_MODE1));
    t.ccer().modify(|w| w.set_cce(0, true));
    t.cr1().modify(|w| w.set_cen(true));
}

/// Pin `n` as a fast alternate-function output.
pub fn alternate(g: pac::gpio::Gpio, n: usize, af: u8) {
    use pac::gpio::vals::{Moder, Ospeedr};
    g.afr(n / 8).modify(|w| w.set_afr(n % 8, af));
    g.ospeedr()
        .modify(|w| w.set_ospeedr(n, Ospeedr::VERY_HIGH_SPEED));
    g.moder().modify(|w| w.set_moder(n, Moder::ALTERNATE));
}

/// The GPIO block of a board file's port: 0 is GPIOA, else GPIOB.
fn port(p: u8) -> pac::gpio::Gpio {
    if p == 0 { pac::GPIOA } else { pac::GPIOB }
}

/// A board file's pin as an output at `high`.
#[cfg(accelerometer)]
pub fn output_pin((p, n): (u8, u8), high: bool) {
    output(port(p), usize::from(n), high);
}

/// Pin `n` as an output at `high`.
pub fn output(g: pac::gpio::Gpio, n: usize, high: bool) {
    g.bsrr().write(|w| {
        if high {
            w.set_bs(n, true)
        } else {
            w.set_br(n, true)
        }
    });
    g.moder()
        .modify(|w| w.set_moder(n, pac::gpio::vals::Moder::OUTPUT));
}

/// Drive a board file's `hold` pin at its level.
pub fn hold(pin: Option<(u8, u8, bool)>) {
    if let Some((p, n, high)) = pin {
        output(port(p), usize::from(n), high);
    }
}

/// Reset into Katapult.
pub fn reboot_to_bootloader() -> ! {
    cortex_m::interrupt::disable();
    store_katapult_request(&KATAPULT_SLOT);
    cortex_m::asm::dsb();
    cortex_m::peripheral::SCB::sys_reset()
}

/// The chip's unique id.
pub fn uid() -> [u8; 12] {
    let mut out = [0; 12];
    for (i, o) in out.chunks_mut(4).enumerate() {
        o.copy_from_slice(&pac::UID.uid(i).read().to_le_bytes());
    }
    out
}
