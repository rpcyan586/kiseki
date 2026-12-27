// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Memory and division routines for an image where size counts more than
//! speed (the STM32F042's). compiler-builtins' own are unrolled and take
//! 2.8 KB. The firmware crate gives them the names the compiler calls
//! (`fw/kiseki-fw-f042/src/mem.rs`).
//!
//! The accesses are volatile: the compiler turns a plain loop that copies
//! or fills into a call of `memcpy` or `memset`, which would call itself.

/// Copy `n` bytes from the end down, words while everything is aligned.
///
/// # Safety
/// `src` is valid for reads and `dest` for writes of `n` bytes. They may
/// overlap if `dest` is not below `src`.
#[allow(unsafe_code)]
#[inline(always)]
pub unsafe fn copy(dest: *mut u8, src: *const u8, mut n: usize) {
    if (dest.addr() | src.addr() | n).is_multiple_of(4) {
        while n != 0 {
            n = n.wrapping_sub(4);
            // SAFETY: `n` is below the length and a multiple of 4, and both
            // pointers are aligned to 4 (checked above); the caller vouches
            // for the ranges.
            unsafe {
                let w = src.add(n).cast::<u32>().read_volatile();
                dest.add(n).cast::<u32>().write_volatile(w);
            }
        }
    } else {
        while n != 0 {
            n = n.wrapping_sub(1);
            // SAFETY: `n` is below the length; the caller vouches for the
            // ranges.
            unsafe { dest.add(n).write_volatile(src.add(n).read_volatile()) }
        }
    }
}

/// Copy `n` bytes between ranges that may overlap either way.
///
/// # Safety
/// `src` is valid for reads and `dest` for writes of `n` bytes.
#[allow(unsafe_code)]
#[inline(always)]
pub unsafe fn copy_any(dest: *mut u8, src: *const u8, n: usize) {
    if dest.addr() >= src.addr() {
        // SAFETY: as the caller vouches, and `dest` is not below `src`.
        return unsafe { copy(dest, src, n) };
    }
    let mut i = 0;
    while i != n {
        // SAFETY: `i` is below the length; the caller vouches for the
        // ranges.
        unsafe { dest.add(i).write_volatile(src.add(i).read_volatile()) }
        i = i.wrapping_add(1);
    }
}

/// Fill `n` bytes with `value`.
///
/// # Safety
/// `dest` is valid for writes of `n` bytes.
#[allow(unsafe_code)]
#[inline(always)]
pub unsafe fn fill(dest: *mut u8, value: u8, mut n: usize) {
    while n != 0 {
        n = n.wrapping_sub(1);
        // SAFETY: `n` is below the length; the caller vouches for the range.
        unsafe { dest.add(n).write_volatile(value) }
    }
}

/// `n / d` in the low word and `n % d` in the high one, a bit a round (the
/// order of the ARM run-time ABI's result registers). By zero: all ones and
/// `n`.
#[inline(always)]
pub fn divide(n: u32, d: u32) -> u64 {
    let (mut q, mut r) = (n, 0u32);
    for _ in 0..32 {
        // `r` stays below `d`, so its lost top bit matters only for a
        // divisor above half the range.
        let lost = r >> 31 != 0;
        r = r << 1 | q >> 31;
        q <<= 1;
        if lost || r >= d {
            r = r.wrapping_sub(d);
            q |= 1;
        }
    }
    u64::from(r) << 32 | u64::from(q)
}

#[cfg(test)]
#[path = "small_mem_tests.rs"]
mod tests;
