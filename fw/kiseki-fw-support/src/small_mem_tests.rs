// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
//! The routines against the language's own, for every alignment.

#![allow(unsafe_code, clippy::indexing_slicing, clippy::arithmetic_side_effects)]

use super::*;

const N: usize = 24;

/// Aligned to a word, whatever the interpreter does with a bare array.
#[repr(align(4))]
#[derive(Clone, Copy, PartialEq, Debug)]
struct Buf([u8; N]);

fn pattern() -> Buf {
    Buf(core::array::from_fn(|i| i as u8 + 1))
}

#[test]
fn copies_what_the_slice_copy_does() {
    let from = pattern();
    for d in 0..5 {
        for s in 0..5 {
            for n in 0..=N - 5 {
                let mut a = Buf([0xEE; N]);
                let mut b = a;
                // SAFETY: both ranges are inside their arrays.
                unsafe { copy(a.0.as_mut_ptr().add(d), from.0.as_ptr().add(s), n) };
                b.0[d..d + n].copy_from_slice(&from.0[s..s + n]);
                assert_eq!(a, b, "{d} {s} {n}");
            }
        }
    }
}

#[test]
fn copies_overlapping_ranges_either_way() {
    for d in 0..9 {
        for s in 0..9 {
            for n in 0..=N - 9 {
                let (mut a, mut b) = (pattern(), pattern());
                let p = a.0.as_mut_ptr();
                // SAFETY: both ranges are inside the array.
                unsafe { copy_any(p.add(d), p.add(s), n) };
                b.0.copy_within(s..s + n, d);
                assert_eq!(a, b, "{d} {s} {n}");
            }
        }
    }
}

#[test]
fn fills() {
    for d in 0..5 {
        for n in 0..=N - 5 {
            let (mut a, mut b) = (pattern(), pattern());
            // SAFETY: the range is inside the array.
            unsafe { fill(a.0.as_mut_ptr().add(d), 0xA5, n) };
            b.0[d..d + n].fill(0xA5);
            assert_eq!(a, b, "{d} {n}");
        }
    }
}

// No `unsafe` in it, and slow in the interpreter.
#[test]
#[cfg_attr(miri, ignore)]
fn divides() {
    let mut edges = [0u32; 64];
    for i in 0..32 {
        edges[2 * i] = 1 << i;
        edges[2 * i + 1] = u32::MAX >> i;
    }
    let mut x = 0x1234_5677u32;
    for a in edges {
        for b in edges {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            for (n, d) in [(a, b), (a - 1, b), (x, b), (a, x | 1), (a, b | 1)] {
                let want = u64::from(n % d) << 32 | u64::from(n / d);
                assert_eq!(divide(n, d), want, "{n} / {d}");
            }
        }
    }
    assert_eq!(divide(7, 0) as u32, u32::MAX);
}
