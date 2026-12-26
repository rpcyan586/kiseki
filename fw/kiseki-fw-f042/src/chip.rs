// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Clocks, pins, timers, watchdog and reset of the STM32F042 (RM0091 Rev 10).

use core::sync::atomic::{AtomicU32, Ordering};
use kiseki_fw_support::boot::katapult_request_words;
use kiseki_fw_support::boot_check::Fail;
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

/// Lowest word of the stack: anything but [`GUARD`] means it overflowed.
#[used]
static STACK_GUARD: AtomicU32 = AtomicU32::new(0);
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
    pac::RCC.apb2enr().modify(|w| w.set_syscfgen(true));
    pac::SYSCFG
        .cfgr1()
        .modify(|w| w.set_mem_mode(pac::syscfg::vals::MemMode::SRAM));
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    STACK_GUARD.store(GUARD, Ordering::Relaxed);
}

/// Whether the stack has kept to its region.
pub fn stack_ok() -> bool {
    STACK_GUARD.load(Ordering::Relaxed) == GUARD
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

/// System clock 48 MHz from the crystal by the PLL, the device tick
/// on TIM2, the peripherals' clocks on. Without the crystal the chip runs
/// from its 48 MHz oscillator, so that the link can say so, and the failure
/// is returned: that clock is no reference for a height.
pub fn clocks() -> Result<(), Fail> {
    use pac::rcc::vals::{Icsw, Pllmul, Pllsrc, Prediv, Sw, Usbsw};
    let r = pac::RCC;
    r.apb1enr().modify(|w| {
        w.set_tim2en(true);
        w.set_tim3en(true);
        w.set_i2c1en(true);
        #[cfg(link_can)]
        w.set_canen(true);
        #[cfg(link_usb)]
        w.set_usben(true);
    });
    r.ahbenr().modify(|w| {
        w.set_gpioaen(true);
        w.set_gpioben(true);
    });
    pac::TIM2.arr().write_value(u32::MAX);
    pac::TIM2.cr1().modify(|w| w.set_cen(true));

    pac::FLASH.acr().modify(|w| {
        w.set_latency(pac::flash::vals::Latency::WS1);
        w.set_prftbe(true);
    });
    r.cr().modify(|w| w.set_hseon(true));
    let limit = |us: u32| us / TICKS_PER_US * HSI_PER_US;
    let mut ok = within(limit(CRYSTAL_US), || r.cr().read().hserdy());
    if ok {
        r.cfgr2().modify(|w| w.set_prediv(Prediv::DIV1));
        r.cfgr().modify(|w| {
            w.set_pllsrc(Pllsrc::HSE_DIV_PREDIV);
            w.set_pllmul(Pllmul::from_bits(crate::board::PLL_MUL - 2));
        });
        r.cr().modify(|w| w.set_pllon(true));
        ok = within(limit(CRYSTAL_US), || r.cr().read().pllrdy());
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
        r.cfgr().modify(|w| w.set_sw(Sw::PLL1_P));
    } else {
        r.cr2().modify(|w| w.set_hsi48on(true));
        while !r.cr2().read().hsi48rdy() {}
        r.cfgr().modify(|w| w.set_sw(Sw::HSI48));
        // Trimmed by the USB host's start-of-frame packets.
        r.apb1enr().modify(|w| w.set_crsen(true));
        pac::CRS.cr().modify(|w| {
            w.set_autotrimen(true);
            w.set_cen(true);
        });
    }
    let sw = r.cfgr().read().sw().to_bits();
    let _ = within(100, || r.cfgr().read().sws().to_bits() == sw);
    if ok {
        Ok(())
    } else {
        Err(Fail::new(cause::HSE_START, 0, ""))
    }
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
    if let Some((port, n, high)) = pin {
        let g = if port == 0 { pac::GPIOA } else { pac::GPIOB };
        output(g, usize::from(n), high);
    }
}

/// Reset into Katapult.
pub fn reboot_to_bootloader() -> ! {
    cortex_m::interrupt::disable();
    for (s, v) in KATAPULT_SLOT.iter().zip(katapult_request_words()) {
        s.store(v, Ordering::Relaxed);
    }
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
