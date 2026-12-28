// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The coefficients of the eddy probe's contact trigger
//! ([`TriggerCondition::EddyContact`], `docs/eddy-probe.md` "Contact trigger").
//!
//! The band-pass is a Butterworth design: the second-order low-pass
//! prototype (poles at angles of 135 and 225 degrees on the unit circle)
//! turned into a band-pass by `s -> (s^2 + w0^2) / (B s)`, its edges
//! pre-warped, and mapped by the bilinear transform `s = 2 fs (z - 1) /
//! (z + 1)`. That gives two sections of second order, each with its zeros at
//! `z = 1` and `z = -1`.

use kiseki_proto::{
    EDDY_CONTACT_COEF_BITS, EDDY_CONTACT_DROP_SHIFT, TriggerCondition, eddy_contact_pack,
};
use std::f64::consts::{FRAC_1_SQRT_2, PI};

/// The pass band's edges (-3 dB), Hz.
pub const BAND: (f64, f64) = (5.0, 25.0);

/// The conversion rates served, per second. Below, the band's upper edge
/// comes too close to half the rate; above, 16-bit coefficients are too
/// coarse.
const RATES: std::ops::RangeInclusive<f64> = 60.0..=1000.0;

/// The contact trigger for `eddy_probe`, which converts `rate` times a
/// second: a fall of `drop` raw counts, looked for from the raw reading
/// `from` on. `None` for a rate outside 60 to 1000 a second, or a fall that
/// does not fit the message.
pub fn contact_trigger(
    eddy_probe: u8,
    rate: f64,
    from: u32,
    drop: u32,
) -> Option<TriggerCondition> {
    let (lo, hi) = BAND;
    if !RATES.contains(&rate) {
        return None;
    }
    let warp = |f: f64| 2.0 * rate * (PI * f / rate).tan();
    let (w1, w2) = (warp(lo), warp(hi));
    let (w0sq, b) = (w1 * w2, w2 - w1);
    // The prototype's upper pole p gives two poles, the roots of
    // s^2 - p B s + w0^2; its conjugate gives their conjugates.
    let pb = (-FRAC_1_SQRT_2 * b, FRAC_1_SQRT_2 * b);
    let root = sqrt((pb.0 * pb.0 - pb.1 * pb.1 - 4.0 * w0sq, 2.0 * pb.0 * pb.1));
    let centre = 2.0 * (w0sq.sqrt() / (2.0 * rate)).atan();
    let section = |sign: f64| {
        let s = ((pb.0 + sign * root.0) / 2.0, (pb.1 + sign * root.1) / 2.0);
        let z = div((2.0 * rate + s.0, s.1), (2.0 * rate - s.0, -s.1));
        let a = [-2.0 * z.0, z.0 * z.0 + z.1 * z.1];
        // The gain that makes this section's response 1 at the centre.
        let (e1, e2) = (
            (centre.cos(), -centre.sin()),
            ((2.0 * centre).cos(), -(2.0 * centre).sin()),
        );
        let num = (1.0 - e2.0, -e2.1);
        let den = (1.0 + a[0] * e1.0 + a[1] * e2.0, a[0] * e1.1 + a[1] * e2.1);
        (a, den.0.hypot(den.1) / num.0.hypot(num.1))
    };
    let fixed = |v: f64| (v * f64::from(1u32 << EDDY_CONTACT_COEF_BITS)).round() as i16;
    let ((first, g1), (second, g2)) = (section(1.0), section(-1.0));
    let drop = f64::from(drop) / (g1 * g2) / f64::from(1u32 << EDDY_CONTACT_DROP_SHIFT);
    if !(1.0..=f64::from(u16::MAX)).contains(&drop) {
        return None;
    }
    Some(TriggerCondition::EddyContact {
        eddy_probe,
        drop: drop.round() as u16,
        from,
        first: eddy_contact_pack(fixed(first[0]), fixed(first[1])),
        second: eddy_contact_pack(fixed(second[0]), fixed(second[1])),
    })
}

/// A complex number.
type C = (f64, f64);
fn div(a: C, b: C) -> C {
    let d = b.0 * b.0 + b.1 * b.1;
    ((a.0 * b.0 + a.1 * b.1) / d, (a.1 * b.0 - a.0 * b.1) / d)
}
fn sqrt(a: C) -> C {
    let r = a.0.hypot(a.1);
    let re = ((r + a.0) / 2.0).max(0.0).sqrt();
    let im = ((r - a.0) / 2.0).max(0.0).sqrt();
    (re, if a.1 < 0.0 { -im } else { im })
}

#[cfg(test)]
mod tests {
    use super::*;
    use kiseki_proto::eddy_contact_unpack;

    /// 800 Hz with a 12 MHz reference and a FIN divider of 4.
    const DROP: u32 = 4474;

    /// The size of the trigger's response at `f` Hz, from what goes to the
    /// device, for a fall of [`DROP`]: 1 when a wave of that size is just
    /// seen.
    fn response(c: &TriggerCondition, f: f64, rate: f64) -> f64 {
        let &TriggerCondition::EddyContact {
            drop,
            first,
            second,
            ..
        } = c
        else {
            panic!("{c:?}");
        };
        let real = |v: i16| f64::from(v) / f64::from(1u32 << EDDY_CONTACT_COEF_BITS);
        let w = 2.0 * PI * f / rate;
        let num = (1.0 - (2.0 * w).cos()).hypot((2.0 * w).sin());
        let gain = f64::from(DROP) / f64::from(u32::from(drop) << EDDY_CONTACT_DROP_SHIFT);
        [first, second].into_iter().fold(gain, |r, v| {
            let (a1, a2) = eddy_contact_unpack(v);
            let (a1, a2) = (real(a1), real(a2));
            let re = 1.0 + a1 * w.cos() + a2 * (2.0 * w).cos();
            let im = a1 * w.sin() + a2 * (2.0 * w).sin();
            r * num / re.hypot(im)
        })
    }

    /// The device's tests run recorded descents with these.
    #[test]
    fn the_coefficients_at_250_a_second() {
        assert_eq!(
            contact_trigger(0, 249.979, 7, DROP),
            Some(TriggerCondition::EddyContact {
                eddy_probe: 0,
                drop: 1515,
                from: 7,
                first: eddy_contact_pack(-30228, 14152),
                second: eddy_contact_pack(-21786, 9328),
            })
        );
    }

    #[test]
    fn the_coefficients_pass_the_band_and_nothing_else() {
        for rate in [60.0, 100.0, 249.8, 500.0, 1000.0] {
            let c = contact_trigger(0, rate, 1, DROP).unwrap();
            let at = |f| response(&c, f, rate);
            // Butterworth: flat in the middle, -3 dB at both edges.
            for (f, want) in [(5.0, FRAC_1_SQRT_2), (11.0, 1.0), (25.0, FRAC_1_SQRT_2)] {
                assert!((at(f) - want).abs() < 0.03, "{rate}, {f} Hz: {}", at(f));
            }
            assert!(at(0.5) < 0.02, "{rate}: {}", at(0.5));
        }
        for rate in [0.0, 59.9, 1001.0, f64::NAN, f64::INFINITY] {
            assert_eq!(contact_trigger(0, rate, 1, DROP), None, "{rate}");
        }
        for drop in [0, 1 << 28] {
            assert_eq!(contact_trigger(0, 250.0, 1, drop), None, "{drop}");
        }
    }
}
