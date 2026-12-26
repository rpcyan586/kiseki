// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
//! Small memory and division routines in place of compiler-builtins' (whose
//! are weak): those are unrolled for speed and take 2.8 KB, more than a
//! tenth of this image.

// SAFETY: plain functions of the ARM run-time ABI (RTABI 4.3.4) and
// the C library, which touch only `[dest, dest + n)` and `[src, src + n)`,
// r0 to r3 and r12. They are assembly because the compiler turns such loops
// in Rust into calls to these very functions.
#[allow(unsafe_code)]
mod routines {
    core::arch::global_asm!(
        ".section .text.kiseki_mem, \"ax\"",
        ".macro kiseki_fn name",
        ".global \\name",
        ".type \\name, %function",
        ".thumb_func",
        "\\name:",
        ".endm",
        // memcpy(dest, src, n): words while both are aligned, then bytes,
        // from the end down. Returns dest.
        "kiseki_fn __aeabi_memcpy",
        "kiseki_fn __aeabi_memcpy4",
        "kiseki_fn __aeabi_memcpy8",
        "kiseki_fn memcpy",
        "    mov r3, r0",
        "    orrs r3, r1",
        "    orrs r3, r2",
        "    lsls r3, r3, #30",
        "    bne 2f",
        "1:  subs r2, #4",
        "    bcc 9f",
        "    ldr r3, [r1, r2]",
        "    str r3, [r0, r2]",
        "    b 1b",
        "2:  subs r2, #1",
        "    bcc 9f",
        "    ldrb r3, [r1, r2]",
        "    strb r3, [r0, r2]",
        "    b 2b",
        // memmove(dest, src, n): bytes, in the direction that is safe.
        "kiseki_fn __aeabi_memmove",
        "kiseki_fn __aeabi_memmove4",
        "kiseki_fn __aeabi_memmove8",
        "kiseki_fn memmove",
        "    cmp r0, r1",
        "    bhs 2b",
        "    mov r12, r0",
        "3:  subs r2, #1",
        "    bcc 4f",
        "    ldrb r3, [r1]",
        "    strb r3, [r0]",
        "    adds r1, #1",
        "    adds r0, #1",
        "    b 3b",
        "4:  mov r0, r12",
        "9:  bx lr",
        // memclr(dest, n), then memset in the two argument orders.
        "kiseki_fn __aeabi_memclr",
        "kiseki_fn __aeabi_memclr4",
        "kiseki_fn __aeabi_memclr8",
        "    movs r2, #0",
        // __aeabi_memset(dest, n, c)
        "kiseki_fn __aeabi_memset",
        "kiseki_fn __aeabi_memset4",
        "kiseki_fn __aeabi_memset8",
        "5:  subs r1, #1",
        "    bcc 9b",
        "    strb r2, [r0, r1]",
        "    b 5b",
        // memset(dest, c, n)
        "kiseki_fn memset",
        "    mov r3, r1",
        "    mov r1, r2",
        "    mov r2, r3",
        "    b 5b",
        // __aeabi_uidivmod(n, d): the quotient in r0 and the remainder in
        // r1, one bit a round. A zero divisor gives all ones, as nothing
        // here divides by one.
        "kiseki_fn __aeabi_uidiv",
        "kiseki_fn __aeabi_uidivmod",
        "    push {{lr}}",
        "    movs r2, #0",
        "    movs r3, #32",
        "6:  adds r0, r0, r0",
        "    adcs r2, r2",
        "    cmp r2, r1",
        "    blo 7f",
        "    subs r2, r2, r1",
        "    adds r0, #1",
        "7:  subs r3, #1",
        "    bne 6b",
        "    mov r1, r2",
        "    pop {{pc}}",
        ".purgem kiseki_fn",
    );
}
