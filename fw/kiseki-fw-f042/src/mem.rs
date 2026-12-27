// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
//! The small routines of `kiseki_fw_support::small_mem` under the names the
//! compiler calls, in place of compiler-builtins' (whose are weak). The
//! linker folds the identical ones into one.
//!
//! Names and argument orders: the ARM run-time ABI (RTABI, 4.3.1 and 4.3.4)
//! and the C library.
#![allow(unsafe_code)]

use core::ffi::{c_int, c_void};
use kiseki_fw_support::small_mem::{copy, copy_any, divide, fill};

/// Functions `$name` with one body.
macro_rules! export {
    ([$($name:ident)*] $args:tt -> $ret:ty $body:block) => {
        $(export!(@ $name $args -> $ret $body);)*
    };
    (@ $name:ident ($($a:ident: $t:ty),*) -> $ret:ty $body:block) => {
        // SAFETY: the image has no other strong symbol of this name, and the
        // signature is the ABI's.
        #[unsafe(no_mangle)]
        unsafe extern "C" fn $name($($a: $t),*) -> $ret $body
    };
}

// Copy; returns `dest`, which the ABI's versions may.
export! {
    [memcpy __aeabi_memcpy __aeabi_memcpy4 __aeabi_memcpy8]
    (dest: *mut c_void, src: *const c_void, n: usize) -> *mut c_void {
        // SAFETY: the caller's contract is `copy`'s, without overlap.
        unsafe { copy(dest.cast(), src.cast(), n) };
        dest
    }
}
// Copy between ranges that may overlap.
export! {
    [memmove __aeabi_memmove __aeabi_memmove4 __aeabi_memmove8]
    (dest: *mut c_void, src: *const c_void, n: usize) -> *mut c_void {
        // SAFETY: the caller's contract is `copy_any`'s.
        unsafe { copy_any(dest.cast(), src.cast(), n) };
        dest
    }
}
// Fill, the C order of arguments.
export! {
    [memset]
    (dest: *mut c_void, value: c_int, n: usize) -> *mut c_void {
        // SAFETY: the caller's contract is `fill`'s.
        unsafe { fill(dest.cast(), value as u8, n) };
        dest
    }
}
// Fill, the ABI's order.
export! {
    [__aeabi_memset __aeabi_memset4 __aeabi_memset8]
    (dest: *mut c_void, n: usize, value: c_int) -> () {
        // SAFETY: the caller's contract is `fill`'s.
        unsafe { fill(dest.cast(), value as u8, n) };
    }
}
// Fill with zeros.
export! {
    [__aeabi_memclr __aeabi_memclr4 __aeabi_memclr8]
    (dest: *mut c_void, n: usize) -> () {
        // SAFETY: the caller's contract is `fill`'s.
        unsafe { fill(dest.cast(), 0, n) };
    }
}
// The quotient in r0 and the remainder in r1.
export! {
    [__aeabi_uidiv __aeabi_uidivmod]
    (n: u32, d: u32) -> u64 {
        divide(n, d)
    }
}
