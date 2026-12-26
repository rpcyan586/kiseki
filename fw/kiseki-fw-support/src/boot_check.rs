// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Boot checks (clocks, the device tick's timer clock, supplies): what a
//! failure means for the boot (no_std, host-testable).
//!
//! A failed check never stops the boot (user requirement 2026-11-28: the
//! link must always come up so the board can be identified, report its
//! fault and be sent to its bootloader without a debug probe). The
//! device is locked out instead (`FaultCode::BootCheck`, detail
//! [`Fail::detail`]), and the link is started whenever it can run
//! ([`Fail::link_ok`]). The first failure is the one latched; every
//! failure is logged.

use kiseki_proto::boot_check as cause;

/// One failed check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fail {
    /// `kiseki_proto::boot_check` cause.
    pub cause: u8,
    /// Cause-specific value (see the cause).
    pub value: u32,
    /// For the log.
    pub why: &'static str,
}

impl Fail {
    /// A failure.
    pub const fn new(cause: u8, value: u32, why: &'static str) -> Self {
        Self { cause, value, why }
    }

    /// The fault's `detail`.
    pub const fn detail(&self) -> u32 {
        cause::detail(self.cause, self.value)
    }

    /// Whether the link can run after this failure. Every clock failure
    /// leaves a valid link clock: USB runs from HSI48 trimmed by the CRS
    /// (no crystal involved), the crystal-free fallback tree keeps that,
    /// and CAN takes the crystal on the G0, which no G0 check fails, and
    /// APB1 on the F103 and F4, which the fallback tree clocks. Only a
    /// missing USB transceiver supply leaves no link.
    pub const fn link_ok(&self) -> bool {
        self.cause != cause::USB_SUPPLY
    }
}

/// The device tick timer's clock `hz` against the build's `expected`.
pub const fn tick_clock(hz: u32, expected: u32) -> Result<(), Fail> {
    if hz == expected {
        Ok(())
    } else {
        Err(Fail::new(
            cause::TICK_CLOCK,
            hz / 1000,
            "TIM2 clock differs from the chip's TIM2_CLOCK_HZ: device tick rate wrong",
        ))
    }
}

/// A timer's prescaler as read back after init (`read`) against the value
/// its setup wrote (`expected`), the timer counting `timer_hz`. A
/// prescaler that did not take (the GD32F425 defines only word access to
/// its timer registers, and the HAL writes PSC as a halfword) makes the
/// tick rate wrong as surely as a wrong clock, so it locks out with the
/// same cause; the value is then the rate the read prescaler counts at,
/// in kHz.
pub const fn tick_prescaler(
    read: u16,
    expected: u16,
    timer_hz: u32,
    why: &'static str,
) -> Result<(), Fail> {
    if read == expected {
        Ok(())
    } else {
        let hz = match timer_hz.checked_div((read as u32).saturating_add(1)) {
            Some(hz) => hz,
            None => 0,
        };
        Err(Fail::new(cause::TICK_CLOCK, hz / 1000, why))
    }
}

/// The STM32F042's crystal check: the time its 8 MHz oscillator measures, in
/// that oscillator's microseconds (1024 of its periods).
pub const HSI_WINDOW_US: u32 = 128;

/// Whether `ticks` of a 48 MHz clock made from the crystal fit in the
/// window: within 5 % of what the oscillator says, which is itself within
/// -2.8 % to 3.8 % over temperature (DocID025832 Rev 5, HSI
/// characteristics). So a clock that is off by -7.7 % to 9.0 % can pass, and
/// one further off never does; a right one always passes. A tighter window
/// would gain little: the oscillator alone needs -3.7 % to 2.9 % of it. A
/// crystal of 25 MHz in place of 24 MHz passes; neither USB nor CAN works
/// with an error of a percent, so no host ever takes a height from it.
pub const fn hsi_window_ok(ticks: u16) -> bool {
    const RIGHT: u16 = (HSI_WINDOW_US * 48) as u16;
    ticks.abs_diff(RIGHT) <= RIGHT / 20
}

/// Whether the STM32F042's PLL runs from its crystal, undivided, times `mul`,
/// and the buses at its rate, by RCC_CFGR and RCC_CFGR2 as read back
/// (RM0091 Rev 10, 6.4.2 and 6.4.12). Hardware ignores a write of the PLL's
/// settings while it runs, and [`hsi_window_ok`] cannot see a PLL that runs
/// from the internal oscillator itself.
pub const fn f0_pll_from_crystal(cfgr: u32, cfgr2: u32, mul: u8) -> bool {
    // PLLMUL, PLLXTPRE (PREDIV's bit 0), PLLSRC, PPRE, HPRE.
    const MASK: u32 = 0xF << 18 | 1 << 17 | 3 << 15 | 7 << 8 | 0xF << 4;
    const HSE: u32 = 2 << 15;
    cfgr & MASK == HSE | (mul as u32).wrapping_sub(2) << 18 && cfgr2 & 0xF == 0
}

/// The boot's outcome from every check, in boot order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Outcome {
    /// The fault to latch (the first failure), if any.
    pub lock_out: Option<Fail>,
    /// Start the link.
    pub link: bool,
}

/// Combine the checks' results (boot order).
pub fn decide(checks: &[Result<(), Fail>]) -> Outcome {
    let mut lock_out = None;
    let mut link = true;
    for f in checks.iter().filter_map(|r| r.err()) {
        if lock_out.is_none() {
            lock_out = Some(f);
        }
        link &= f.link_ok();
    }
    Outcome { lock_out, link }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn f(c: u8) -> Result<(), Fail> {
        Err(Fail::new(c, 7, "x"))
    }

    #[test]
    fn all_pass() {
        assert_eq!(
            decide(&[Ok(()), Ok(()), Ok(())]),
            Outcome {
                lock_out: None,
                link: true
            }
        );
    }

    #[test]
    fn each_cause_locks_out_and_keeps_the_link_but_the_usb_supply() {
        for c in 1..=8u8 {
            let o = decide(&[Ok(()), f(c), Ok(())]);
            assert_eq!(o.lock_out.map(|x| x.cause), Some(c));
            assert_eq!(o.link, c != cause::USB_SUPPLY, "cause {c}");
            assert_eq!(o.lock_out.unwrap().detail(), cause::detail(c, 7));
        }
    }

    #[test]
    fn first_failure_latched_any_linkless_failure_drops_the_link() {
        let o = decide(&[
            f(cause::CRYSTAL_BEFORE),
            f(cause::TICK_CLOCK),
            f(cause::USB_SUPPLY),
        ]);
        assert_eq!(o.lock_out.unwrap().cause, cause::CRYSTAL_BEFORE);
        assert!(!o.link);
    }

    #[test]
    fn tick_clock_check() {
        assert!(tick_clock(200_000_000, 200_000_000).is_ok());
        let e = tick_clock(64_000_000, 200_000_000).unwrap_err();
        assert_eq!(e.detail(), cause::detail(cause::TICK_CLOCK, 64_000));
    }

    #[test]
    fn hsi_window() {
        // Ticks counted with a crystal of `mhz` for 24 and the oscillator
        // off by `permille`.
        let ticks = |mhz: u32, permille: i32| {
            (HSI_WINDOW_US * 48 * mhz / 24) * 1000 / 1000u32.checked_add_signed(permille).unwrap()
        };
        for off in [-28, 0, 38] {
            assert!(hsi_window_ok(ticks(24, off) as u16), "{off}");
            for mhz in [8, 12, 16, 20, 27, 32, 48] {
                assert!(!hsi_window_ok(ticks(mhz, off) as u16), "{mhz} MHz, {off}");
            }
        }
        // Nothing counted, or the PLL at another factor.
        assert!(!hsi_window_ok(0));
        assert!(!hsi_window_ok(3 * 128 * 24));
    }

    /// The figures of [`hsi_window_ok`]: what clock error can pass.
    #[test]
    fn hsi_window_with_the_oscillators_own_error() {
        // The clock and the oscillator off by so many tenths of a percent.
        let ticks = |clock: i32, osc: i32| {
            let r = f64::from(HSI_WINDOW_US * 48);
            (r * f64::from(1000 + clock) / f64::from(1000 + osc)) as u16
        };
        let passes = |clock| (-28..=38).any(|osc| hsi_window_ok(ticks(clock, osc)));
        assert!(passes(-76) && passes(89));
        assert!(!passes(-78) && !passes(91));
        assert!((-28..=38).all(|osc| hsi_window_ok(ticks(0, osc))));
    }

    #[test]
    fn a_pll_from_another_source_is_not_the_crystals() {
        // 24 MHz times 2; SW, SWS and the clock output do not matter.
        let good = 2 << 15;
        assert!(f0_pll_from_crystal(good, 0, 2));
        assert!(f0_pll_from_crystal(good | 0x0700_000A, 0, 2));
        assert!(f0_pll_from_crystal(good | 4 << 18, 0, 6));
        for (cfgr, cfgr2) in [
            // HSI/2 x12, HSI x6, HSI48/2 x2: 48 MHz each.
            (10 << 18, 0),
            (1 << 15 | 4 << 18, 0),
            (3 << 15 | 1 << 17, 1),
            // The other sources, all else as it should be.
            (0, 0),
            (1 << 15, 0),
            (3 << 15, 0),
            // The crystal divided, another factor, divided buses.
            (good | 1 << 17, 1),
            (good, 3),
            (good | 1 << 18, 0),
            (good | 8 << 4, 0),
            (good | 4 << 8, 0),
        ] {
            assert!(!f0_pll_from_crystal(cfgr, cfgr2, 2), "{cfgr:#x} {cfgr2}");
        }
    }

    #[test]
    fn tick_prescaler_check() {
        // The F4's TIM2: 72 MHz, PSC 8 -> 8 MHz.
        assert!(tick_prescaler(8, 8, 72_000_000, "x").is_ok());
        // A dropped write leaves PSC 0: counting at 72 MHz.
        let e = tick_prescaler(0, 8, 72_000_000, "x").unwrap_err();
        assert_eq!(e.cause, cause::TICK_CLOCK);
        assert_eq!(e.detail(), cause::detail(cause::TICK_CLOCK, 72_000));
        assert!(e.link_ok());
        // Any other value, the largest included, fails without overflow.
        let e = tick_prescaler(u16::MAX, 71, 72_000_000, "x").unwrap_err();
        assert_eq!(e.value, 72_000_000 / 65_536 / 1000);
    }
}
