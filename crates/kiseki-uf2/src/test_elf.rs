// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Small firmware-shaped ELF files for tests, here and in the crates that
//! read images (feature `test-support`).
#![allow(clippy::unwrap_used, clippy::missing_panics_doc)]

use crate::image::*;

/// A minimal 32-bit little-endian ARM ELF with `segs` as `PT_LOAD`
/// program headers (physical address, bytes).
pub fn elf(segs: &[(u32, &[u8])]) -> Vec<u8> {
    let ph_off = 52usize;
    let data_off = ph_off + 32 * segs.len();
    let mut e = vec![0u8; data_off];
    e[0..4].copy_from_slice(b"\x7fELF");
    e[4] = 1; // 32-bit
    e[5] = 1; // little endian
    e[6] = 1;
    e[16..18].copy_from_slice(&2u16.to_le_bytes()); // EXEC
    e[18..20].copy_from_slice(&40u16.to_le_bytes()); // ARM
    e[20..24].copy_from_slice(&1u32.to_le_bytes());
    e[28..32].copy_from_slice(&(ph_off as u32).to_le_bytes());
    e[40..42].copy_from_slice(&52u16.to_le_bytes());
    e[42..44].copy_from_slice(&32u16.to_le_bytes());
    e[44..46].copy_from_slice(&(segs.len() as u16).to_le_bytes());
    let mut off = data_off;
    for (i, (addr, bytes)) in segs.iter().enumerate() {
        let h = ph_off + 32 * i;
        let w = |e: &mut Vec<u8>, o: usize, v: u32| {
            e[h + o..h + o + 4].copy_from_slice(&v.to_le_bytes())
        };
        w(&mut e, 0, 1); // PT_LOAD
        w(&mut e, 4, off as u32);
        w(&mut e, 8, *addr);
        w(&mut e, 12, *addr);
        w(&mut e, 16, bytes.len() as u32);
        w(&mut e, 20, bytes.len() as u32);
        off += bytes.len();
    }
    for (_, b) in segs {
        e.extend_from_slice(b);
    }
    e
}

/// [`elf`] with a symbol table holding `name` at `addr` (8 bytes): the
/// shape of a firmware ELF's build-identity static.
pub fn elf_with_symbol(segs: &[(u32, &[u8])], name: &str, addr: u32) -> Vec<u8> {
    elf_with_symbols(segs, &[(name, addr, 8)])
}

/// [`elf`] with a symbol table holding `syms` (name, address, size),
/// in order, after the null symbol.
pub fn elf_with_symbols(segs: &[(u32, &[u8])], syms: &[(&str, u32, u32)]) -> Vec<u8> {
    let mut e = elf(segs);
    let mut strtab = vec![0u8];
    let mut names = Vec::new();
    for (name, _, _) in syms {
        names.push(strtab.len() as u32);
        strtab.extend_from_slice(name.as_bytes());
        strtab.push(0);
    }
    let str_off = e.len();
    e.extend_from_slice(&strtab);
    while !e.len().is_multiple_of(4) {
        e.push(0);
    }
    let sym_off = e.len();
    e.extend_from_slice(&[0u8; 16]); // the null symbol
    for ((_, addr, size), name) in syms.iter().zip(names) {
        let mut sym = [0u8; 16];
        sym[0..4].copy_from_slice(&name.to_le_bytes());
        sym[4..8].copy_from_slice(&addr.to_le_bytes());
        sym[8..12].copy_from_slice(&size.to_le_bytes());
        sym[12] = 1; // STT_OBJECT, local
        sym[14..16].copy_from_slice(&1u16.to_le_bytes()); // defined (section 1)
        e.extend_from_slice(&sym);
    }
    let sh_off = e.len();
    let sh = |kind: u32, off: usize, size: usize, link: u32| {
        let mut h = [0u8; 40];
        h[4..8].copy_from_slice(&kind.to_le_bytes());
        h[16..20].copy_from_slice(&(off as u32).to_le_bytes());
        h[20..24].copy_from_slice(&(size as u32).to_le_bytes());
        h[24..28].copy_from_slice(&link.to_le_bytes());
        h
    };
    let null = sh(0, 0, 0, 0);
    let symtab = sh(2, sym_off, 16 * (syms.len() + 1), 2);
    let strs = sh(3, str_off, strtab.len(), 0);
    for h in [null, symtab, strs] {
        e.extend_from_slice(&h);
    }
    e[0x20..0x24].copy_from_slice(&(sh_off as u32).to_le_bytes());
    e[0x2E..0x30].copy_from_slice(&40u16.to_le_bytes());
    e[0x30..0x32].copy_from_slice(&3u16.to_le_bytes());
    e
}

/// A firmware-shaped ELF: `bytes` at `start` with `hash` written at
/// offset 16 and the build-identity symbol (v0-mangled, as rustc names
/// it) pointing there.
pub fn firmware_elf(start: u32, bytes: &[u8], hash: u64) -> Vec<u8> {
    let mut b = bytes.to_vec();
    b[16..24].copy_from_slice(&hash.to_le_bytes());
    elf_with_symbol(
        &[(start, &b)],
        "_RNvCs646AefCybHB_15kiseki_fw_stm3216IMAGE_BUILD_HASH",
        start + 16,
    )
}

/// [`firmware_elf`] with the image-id static at offset 24 too
/// (`bytes` at least 28 long), stamped as `ks-fw build` does: the
/// shape of an image built since K-475.
pub fn stamped_firmware_elf(start: u32, bytes: &[u8], hash: u64) -> Vec<u8> {
    let mut b = bytes.to_vec();
    b[16..24].copy_from_slice(&hash.to_le_bytes());
    let mut e = elf_with_symbols(
        &[(start, &b)],
        &[
            (
                "_RNvCs646AefCybHB_15kiseki_fw_stm3216IMAGE_BUILD_HASH",
                start + 16,
                8,
            ),
            (
                "_RNvCs646AefCybHB_15kiseki_fw_stm328IMAGE_ID",
                start + 24,
                4,
            ),
        ],
    );
    stamp_image_id(&mut e).unwrap();
    e
}

/// An RP2040 image behind Katapult, `len` bytes from 0x1000_4000 with
/// its stamp at 16, its hash at 24 and its id at 32, stamped; the hash's low byte is in
/// every other byte, so two hashes give images that differ throughout.
pub fn katapult_rp_elf(len: usize, hash: u64) -> Vec<u8> {
    const START: u32 = 0x1000_4000;
    let mut b: Vec<u8> = (0..len)
        .map(|i| (i * 7 + i / 256) as u8 ^ hash as u8)
        .collect();
    b[16..24].fill(0);
    b[24..32].copy_from_slice(&hash.to_le_bytes());
    b[32..36].fill(0);
    let mut e = elf_with_symbols(
        &[(START, &b)],
        &[
            (IMAGE_STAMP_SYMBOL, START + 16, 8),
            (BUILD_HASH_SYMBOL, START + 24, 8),
            (IMAGE_ID_SYMBOL, START + 32, 4),
        ],
    );
    stamp_image_id(&mut e).unwrap();
    e
}

/// Whether an RP2040's boot code would start what `flash` (from the
/// application start) holds: the check of `kiseki-fw-rp/src/katboot.rs`,
/// for the tests of an interrupted write.
pub fn boots(flash: &[u8]) -> bool {
    let word = |o: usize| u32::from_le_bytes([flash[o], flash[o + 1], flash[o + 2], flash[o + 3]]);
    let len = word(16) as usize;
    len > 24
        && len <= flash.len()
        && image_stamp(&flash[..len], 16).is_some_and(|s| s == flash[16..24])
}
