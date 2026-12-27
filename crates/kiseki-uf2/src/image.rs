// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The raw image a bootloader writes: the firmware ELF's loadable bytes as
//! one flat binary from the application start (what `objcopy -O binary`
//! gives), from the same `PT_LOAD` reading as `kiseki-uf2`.

/// Flat binary of `elf` starting at `app_start`. Refused: an ELF without
/// loadable bytes, any byte below `app_start` (it would overwrite the
/// bootloader), or past `flash_end`. Gaps between segments are `0xFF`
/// (erased flash).
pub fn flat_binary(elf: &[u8], app_start: u32, flash_end: u32) -> Result<Vec<u8>, String> {
    let segs = crate::load_segments(elf)?;
    let segs: Vec<_> = segs.into_iter().filter(|(_, b)| !b.is_empty()).collect();
    let Some(lo) = segs.iter().map(|(a, _)| *a).min() else {
        return Err("the ELF has no loadable bytes".into());
    };
    if lo != app_start {
        return Err(format!(
            "the image starts at {lo:#010x}, not at the bootloader's application start {app_start:#010x} \
             (built for another bootloader offset?){}",
            if lo < app_start {
                ": it would overwrite the bootloader"
            } else {
                ""
            }
        ));
    }
    let mut end = app_start;
    for (a, b) in &segs {
        let e = u64::from(*a) + b.len() as u64;
        if e > u64::from(flash_end) {
            return Err(format!(
                "the image ends at {e:#x}, past the end of flash {flash_end:#010x}: it does not fit"
            ));
        }
        end = end.max(e as u32);
    }
    let mut out = vec![0xFF; (end - app_start) as usize];
    for (a, b) in &segs {
        let o = (a - app_start) as usize;
        out[o..o + b.len()].copy_from_slice(b);
    }
    Ok(out)
}

/// The name of the firmware's build-identity static (`IMAGE_BUILD_HASH` in
/// `kiseki-fw-stm32` and `kiseki-fw-rp` `main.rs`): an 8-byte little-endian
/// `u64` in flash, the build hash the image reports in Identify.
pub const BUILD_HASH_SYMBOL: &str = "IMAGE_BUILD_HASH";

/// The firmware crates that define the build-identity static.
const BUILD_HASH_CRATES: &[&str] = &["kiseki_fw_stm32", "kiseki_fw_rp", "kiseki_fw_f042"];

/// Whether a symbol table name is the root static `symbol` of a firmware
/// crate: unmangled, or rustc's mangled name of `symbol` at the root of one
/// of the firmware crates ([`BUILD_HASH_CRATES`]): v0
/// `_R..._<n><crate><len><symbol>` (the crate's disambiguator ends in
/// `_`), legacy `_ZN<n><crate><len><symbol>17h<hash>E`.
fn is_root_static(name: &[u8], symbol: &str) -> bool {
    if name == symbol.as_bytes() {
        return true;
    }
    BUILD_HASH_CRATES.iter().any(|c| {
        let path = format!("{}{c}{}{symbol}", c.len(), symbol.len());
        let v0 = format!("_{path}");
        let legacy = format!("_ZN{path}17h");
        (name.starts_with(b"_R") && name.ends_with(v0.as_bytes()))
            || (name.starts_with(legacy.as_bytes()) && name.ends_with(b"E"))
    })
}

fn u16_at(b: &[u8], o: usize) -> Option<u16> {
    Some(u16::from_le_bytes(
        b.get(o..o.checked_add(2)?)?.try_into().ok()?,
    ))
}

fn u32_at(b: &[u8], o: usize) -> Option<u32> {
    Some(u32::from_le_bytes(
        b.get(o..o.checked_add(4)?)?.try_into().ok()?,
    ))
}

/// The load (physical) address of a firmware ELF's [`BUILD_HASH_SYMBOL`]
/// static: the one defined 8-byte data symbol of that name in the symbol
/// table, its (virtual) address mapped through the `PT_LOAD` segment whose
/// file bytes hold it to where those bytes are written. `Err` says why there
/// is none (not a 32-bit little-endian ELF, no symbol table, no such symbol
/// or more than one, wrong size, not in exactly one loadable segment).
pub fn build_hash_address(elf: &[u8]) -> Result<u32, String> {
    static_location(elf, BUILD_HASH_SYMBOL, 8)?
        .map(|(at, _)| at)
        .ok_or_else(|| format!("the ELF has no `{BUILD_HASH_SYMBOL}` symbol"))
}

/// Where a firmware crate's root static `symbol` of `size` bytes is: its
/// load address and the offset of its bytes in the ELF file. `Ok(None)`:
/// the symbol table has no such symbol; `Err` as for
/// [`build_hash_address`].
fn static_location(elf: &[u8], symbol: &str, size: u32) -> Result<Option<(u32, usize)>, String> {
    let bad = || "not a 32-bit little-endian ELF (truncated or another format)".to_string();
    if elf.get(0..4) != Some(b"\x7fELF".as_slice())
        || elf.get(4) != Some(&1)
        || elf.get(5) != Some(&1)
    {
        return Err(bad());
    }
    let shoff = u32_at(elf, 0x20).ok_or_else(bad)? as usize;
    let shentsize = usize::from(u16_at(elf, 0x2E).ok_or_else(bad)?);
    let shnum = usize::from(u16_at(elf, 0x30).ok_or_else(bad)?);
    let section = |i: usize| -> Option<(u32, usize, usize, usize)> {
        let h = shoff.checked_add(i.checked_mul(shentsize)?)?;
        let field = |k: usize| u32_at(elf, h.checked_add(k)?);
        Some((
            field(4)?,
            field(16)? as usize,
            field(20)? as usize,
            field(24)? as usize,
        ))
    };
    let mut found: Vec<(u32, u32)> = Vec::new();
    let mut symtab = false;
    for i in 0..shnum {
        let (kind, off, size, link) = section(i).ok_or_else(bad)?;
        if kind != 2 {
            continue; // SHT_SYMTAB only
        }
        symtab = true;
        let (_, str_off, str_size, _) = section(link).ok_or_else(bad)?;
        let strtab = elf
            .get(str_off..str_off.saturating_add(str_size))
            .ok_or_else(bad)?;
        let syms = elf.get(off..off.saturating_add(size)).ok_or_else(bad)?;
        for s in syms.as_chunks::<16>().0 {
            let (Some(name), Some(value), Some(sz), Some(shndx)) =
                (u32_at(s, 0), u32_at(s, 4), u32_at(s, 8), u16_at(s, 14))
            else {
                continue;
            };
            // A defined data object (STT_OBJECT), not an undefined
            // reference, a section or a file symbol of that name.
            if s[12] & 0xF != 1 || shndx == 0 {
                continue;
            }
            let Some(rest) = strtab.get(name as usize..) else {
                continue;
            };
            let name = &rest[..rest.iter().position(|&c| c == 0).unwrap_or(rest.len())];
            if is_root_static(name, symbol) {
                found.push((value, sz));
            }
        }
    }
    if !symtab {
        return Err("the ELF has no symbol table (stripped?)".into());
    }
    let (addr, sz) = match found.as_slice() {
        [] => return Ok(None),
        [one] => *one,
        _ => {
            return Err(format!("the ELF has {} `{symbol}` symbols", found.len()));
        }
    };
    if sz != size {
        return Err(format!("`{symbol}` is {sz} bytes, not {size}"));
    }
    // The program headers: the PT_LOAD segment whose file bytes hold it.
    let phoff = u32_at(elf, 0x1C).ok_or_else(bad)? as usize;
    let phentsize = usize::from(u16_at(elf, 0x2A).ok_or_else(bad)?);
    let phnum = usize::from(u16_at(elf, 0x2C).ok_or_else(bad)?);
    let mut lma = Vec::new();
    for i in 0..phnum {
        let h = i
            .checked_mul(phentsize)
            .and_then(|o| o.checked_add(phoff))
            .ok_or_else(bad)?;
        let field = |k: usize| h.checked_add(k).and_then(|o| u32_at(elf, o));
        let (Some(kind), Some(offset), Some(vaddr), Some(paddr), Some(filesz)) =
            (field(0), field(4), field(8), field(12), field(16))
        else {
            return Err(bad());
        };
        if kind != 1
            || addr < vaddr
            || u64::from(addr) + u64::from(size) > u64::from(vaddr) + u64::from(filesz)
        {
            continue;
        }
        let at = u64::from(paddr) + u64::from(addr - vaddr);
        let file =
            usize::try_from(u64::from(offset) + u64::from(addr - vaddr)).map_err(|_| bad())?;
        if file
            .checked_add(size as usize)
            .is_none_or(|e| e > elf.len())
        {
            return Err(bad());
        }
        lma.push((u32::try_from(at).map_err(|_| bad())?, file));
    }
    match lma.as_slice() {
        [one] => Ok(Some(*one)),
        [] => Err(format!(
            "`{symbol}` at {addr:#010x} is in no loadable segment"
        )),
        _ => Err(format!(
            "`{symbol}` at {addr:#010x} is in {} loadable segments",
            lma.len()
        )),
    }
}

/// The name of the firmware's image-id static (`IMAGE_ID` in
/// `kiseki-fw-stm32` and `kiseki-fw-rp` `main.rs`, K-475): 4 bytes in
/// flash, 0 as built, the image id ([`kiseki_proto::ImageId`]) once
/// [`stamp_image_id`] wrote it.
pub const IMAGE_ID_SYMBOL: &str = "IMAGE_ID";

/// The image id a firmware ELF carries in its [`IMAGE_ID_SYMBOL`] static
/// (the bytes that are written to flash there). `Ok(None)`: an image from
/// before the image id (no such static); `Ok(Some(ImageId::NONE))`: one
/// whose id was never written (not built by `ks-fw build`).
pub fn image_id(elf: &[u8]) -> Result<Option<kiseki_proto::ImageId>, String> {
    let Some((_, file)) = static_location(elf, IMAGE_ID_SYMBOL, 4)? else {
        return Ok(None);
    };
    elf.get(file..file + 4)
        .and_then(|b| b.try_into().ok())
        .map(|b| Some(kiseki_proto::ImageId(b)))
        .ok_or_else(|| format!("`{IMAGE_ID_SYMBOL}` lies outside the file"))
}

/// The name of the stamp in the head of an image behind Katapult on an
/// RP2040 (`kiseki-fw-rp/src/katboot.rs`): length and CRC-32, 0 as linked.
pub const IMAGE_STAMP_SYMBOL: &str = "IMAGE_STAMP";

/// The stamp `flat` (the image as it is written) must carry at `at`: its
/// length, and the CRC-32 (IEEE 802.3) over it without the stamp's own 8
/// bytes. The boot code computes the same before it starts the image.
/// `None`: no whole number of words, or `at` outside it.
pub(crate) fn image_stamp(flat: &[u8], at: usize) -> Option<[u8; 8]> {
    let before = flat.get(..at)?;
    let after = flat.get(at.checked_add(8)?..)?;
    if !flat.len().is_multiple_of(4) {
        return None;
    }
    let crc = !before.iter().chain(after).fold(u32::MAX, |crc, b| {
        (0..8).fold(crc ^ u32::from(*b), |c, _| {
            (c >> 1) ^ (0xEDB8_8320 & (c & 1).wrapping_neg())
        })
    });
    let mut s = [0; 8];
    s[..4].copy_from_slice(&u32::try_from(flat.len()).ok()?.to_le_bytes());
    s[4..].copy_from_slice(&crc.to_le_bytes());
    Some(s)
}

/// Where the ELF's stamp is in the file, the stamp there and the one its
/// loadable bytes ask for. `Ok(None)`: an image without one (every image
/// but an RP2040's behind Katapult).
#[allow(clippy::type_complexity)]
fn stamps(elf: &[u8]) -> Result<Option<(usize, [u8; 8], [u8; 8])>, String> {
    let Some((at, file)) = static_location(elf, IMAGE_STAMP_SYMBOL, 8)? else {
        return Ok(None);
    };
    let start = crate::load_segments(elf)?
        .iter()
        .filter(|(_, b)| !b.is_empty())
        .map(|(a, _)| *a)
        .min()
        .unwrap_or(at);
    let flat = flat_binary(elf, start, start.saturating_add(0x0100_0000))?;
    let want = image_stamp(&flat, (at - start) as usize)
        .ok_or("the image is no whole number of words: it cannot be stamped")?;
    let is = elf
        .get(file..file + 8)
        .and_then(|b| b.try_into().ok())
        .ok_or_else(|| format!("`{IMAGE_STAMP_SYMBOL}` lies outside the file"))?;
    Ok(Some((file, is, want)))
}

/// Refuse an RP2040 image for Katapult that its own boot code would not
/// start (a stamp that does not match) or would start unchecked (none).
pub fn check_image_stamp(elf: &[u8]) -> Result<(), String> {
    match stamps(elf)? {
        Some((_, is, want)) if is == want => Ok(()),
        Some((_, [0, 0, 0, 0, 0, 0, 0, 0], _)) => {
            Err("the image's length and check value were never written into it".into())
        }
        Some(_) => Err("the image does not match the check value it carries".into()),
        None => {
            Err("the image has no check value: it was not built to start behind Katapult".into())
        }
    }
}

/// Compute a firmware ELF's image id over its loadable bytes
/// ([`kiseki_proto::identity::compute_image_id`], the static's own bytes
/// and the [`IMAGE_STAMP_SYMBOL`] stamp taken as zero) and write it into
/// its [`IMAGE_ID_SYMBOL`] static, in the file; then the stamp, over the
/// image with its id. Idempotent: stamping a stamped image writes the same
/// bytes. `Err` when the ELF has no image-id static (a firmware crate
/// without it) or it is not in the loadable bytes.
pub fn stamp_image_id(elf: &mut [u8]) -> Result<kiseki_proto::ImageId, String> {
    let outside = || format!("`{IMAGE_ID_SYMBOL}` lies outside the file");
    let (at, file) = static_location(elf, IMAGE_ID_SYMBOL, 4)?
        .ok_or_else(|| format!("the ELF has no `{IMAGE_ID_SYMBOL}` symbol"))?;
    if let Some((stamp, ..)) = stamps(elf)? {
        elf[stamp..stamp + 8].fill(0);
    }
    let owned = crate::load_segments(elf)?;
    let mut segs: Vec<(u32, &[u8])> = owned.iter().map(|(a, b)| (*a, b.as_slice())).collect();
    let id = kiseki_proto::identity::compute_image_id(&mut segs, at);
    elf.get_mut(file..file + 4)
        .ok_or_else(outside)?
        .copy_from_slice(&id.0);
    if let Some((stamp, _, want)) = stamps(elf)? {
        elf[stamp..stamp + 8].copy_from_slice(&want);
    }
    Ok(id)
}

/// The build hash in `flat`, the image as it will be written from
/// `app_start` ([`flat_binary`]): the 8 bytes at the static's load address
/// ([`build_hash_address`]), so the hash checked is in the bytes written.
pub fn build_hash_in(elf: &[u8], flat: &[u8], app_start: u32) -> Result<u64, String> {
    let at = build_hash_address(elf)?;
    at.checked_sub(app_start)
        .and_then(|o| flat.get(o as usize..(o as usize).checked_add(8)?))
        .and_then(|b| b.try_into().ok())
        .map(u64::from_le_bytes)
        .ok_or_else(|| {
            format!("`{BUILD_HASH_SYMBOL}` loads at {at:#010x}, outside the image written")
        })
}

/// The build hash a firmware ELF carries: the 8 bytes at the static's load
/// address ([`build_hash_address`]), read from the one loadable segment
/// whose load range holds them (segments never overlap,
/// `crate::load_segments`), so they are the bytes the flat image puts
/// there ([`flat_binary`], what is written). Nothing is flattened, so a
/// segment far from the others costs nothing here (the bounded
/// [`flat_binary`] refuses it afterwards).
pub fn build_hash(elf: &[u8]) -> Result<u64, String> {
    let at = u64::from(build_hash_address(elf)?);
    crate::load_segments(elf)?
        .iter()
        .find_map(|(a, b)| {
            let o = at.checked_sub(u64::from(*a))?;
            let o = usize::try_from(o).ok()?;
            b.get(o..o.checked_add(8)?)?.try_into().ok()
        })
        .map(u64::from_le_bytes)
        .ok_or_else(|| {
            format!("`{BUILD_HASH_SYMBOL}` loads at {at:#010x}, outside the image written")
        })
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
    use super::*;
    use crate::test_elf::*;

    /// The check value is the usual CRC-32, over everything but itself.
    #[test]
    fn the_stamp_is_length_and_crc32() {
        let mut flat = b"1234????????56789abc".to_vec();
        assert_eq!(image_stamp(&flat, 4).unwrap()[..4], 20u32.to_le_bytes());
        // "123456789" has the check value 0xCBF43926 in every CRC-32 table.
        let s = image_stamp(b"1234????????5678", 4).unwrap();
        assert_eq!(s[4..], 0x9AE0_DAAFu32.to_le_bytes()); // "12345678"
        assert_eq!(image_stamp(&flat[..19], 4), None);
        assert_eq!(image_stamp(&flat, 13), None);
        let before = image_stamp(&flat, 4);
        flat[5] = 0; // the stamp's own bytes do not count
        assert_eq!(image_stamp(&flat, 4), before);
    }

    #[test]
    fn a_katapult_rp2040_image_is_stamped_and_checked() {
        let e = katapult_rp_elf(20_000, 0x55);
        check_image_stamp(&e).unwrap();
        let mut again = e.clone();
        stamp_image_id(&mut again).unwrap();
        assert_eq!(again, e, "idempotent");
        let (file, ..) = stamps(&e).unwrap().unwrap();
        // One bit anywhere, the id included.
        for at in [0, 16, 20, 32, 4_096, 19_999] {
            let mut bad = e.clone();
            bad[file - 16 + at] ^= 1;
            assert!(
                check_image_stamp(&bad)
                    .unwrap_err()
                    .contains("does not match"),
                "{at}"
            );
        }
        let mut never = e.clone();
        never[file..file + 8].fill(0);
        assert!(
            check_image_stamp(&never)
                .unwrap_err()
                .contains("never written")
        );
        let other = stamped_firmware_elf(0x0800_2000, &[7u8; 64], 1);
        assert!(
            check_image_stamp(&other)
                .unwrap_err()
                .contains("not built to start behind")
        );
    }

    /// `stamp_image_id` writes the id of the loadable bytes into the
    /// static, in the file, where the flat image (what is written) has it;
    /// `image_id` reads it back; stamping again changes nothing; an image
    /// from before the static has none and cannot be stamped.
    #[test]
    fn image_id_is_stamped_and_read_back() {
        let start = 0x0800_2000;
        let bytes: Vec<u8> = (0..64u8).collect();
        let e = stamped_firmware_elf(start, &bytes, 0x55);
        let id = image_id(&e).unwrap().unwrap();
        assert_ne!(id, kiseki_proto::ImageId::NONE);
        // The flat image carries it at the static's load address.
        let flat = flat_binary(&e, start, start + 0x1000).unwrap();
        assert_eq!(&flat[24..28], &id.0);
        // It is the id of those bytes, its own 4 taken as zero.
        let mut segs = [(start, flat.as_slice())];
        assert_eq!(
            kiseki_proto::identity::compute_image_id(&mut segs, start + 24),
            id
        );
        // Idempotent.
        let mut again = e.clone();
        assert_eq!(stamp_image_id(&mut again).unwrap(), id);
        assert_eq!(again, e);
        // Another byte of code or another build hash: another id.
        let mut other = bytes.clone();
        other[40] ^= 1;
        assert_ne!(
            image_id(&stamped_firmware_elf(start, &other, 0x55))
                .unwrap()
                .unwrap(),
            id
        );
        assert_ne!(
            image_id(&stamped_firmware_elf(start, &bytes, 0x56))
                .unwrap()
                .unwrap(),
            id
        );
        // Unstamped: the static is there and says none.
        let mut b = bytes.clone();
        b[16..24].copy_from_slice(&0x55u64.to_le_bytes());
        let unstamped = elf_with_symbols(
            &[(start, &b)],
            &[
                ("IMAGE_BUILD_HASH", start + 16, 8),
                ("IMAGE_ID", start + 24, 4),
            ],
        );
        // (bytes 24..28 of `b` are 24..27, not zero: what is there is read.)
        assert_eq!(
            image_id(&unstamped).unwrap(),
            Some(kiseki_proto::ImageId([24, 25, 26, 27]))
        );
        // An image from before the static: none, and no stamp.
        let old = firmware_elf(start, &bytes, 0x55);
        assert_eq!(image_id(&old).unwrap(), None);
        let mut o = old.clone();
        assert!(
            stamp_image_id(&mut o)
                .unwrap_err()
                .contains("no `IMAGE_ID`")
        );
        assert_eq!(o, old);
        // The wrong size is refused, not read.
        let bad = elf_with_symbols(&[(start, &b)], &[("IMAGE_ID", start + 24, 8)]);
        assert!(image_id(&bad).unwrap_err().contains("not 4"));
        // Every truncation: an error or nothing, no panic.
        for n in 0..e.len() {
            let _ = image_id(&e[..n]);
            let mut t = e[..n].to_vec();
            let _ = stamp_image_id(&mut t);
        }
    }

    #[test]
    fn build_hash_from_the_symbol_table() {
        let e = firmware_elf(0x0800_2000, &[7u8; 64], 0x1122_3344_5566_7788);
        assert_eq!(build_hash(&e).unwrap(), 0x1122_3344_5566_7788);
        // Legacy mangling and the plain name are found too.
        for name in [
            "_ZN15kiseki_fw_stm3216IMAGE_BUILD_HASH17h0123456789abcdefE",
            "IMAGE_BUILD_HASH",
        ] {
            let mut b = [0u8; 32];
            b[8..16].copy_from_slice(&5u64.to_le_bytes());
            let e = elf_with_symbol(&[(0x1000_0000, &b)], name, 0x1000_0008);
            assert_eq!(build_hash(&e).unwrap(), 5, "{name}");
        }
        // The RP2040 crate's v0 name.
        let mut b = [0u8; 32];
        b[8..16].copy_from_slice(&6u64.to_le_bytes());
        let e = elf_with_symbol(
            &[(0x1000_0000, &b)],
            "_RNvCsk3F9a_12kiseki_fw_rp16IMAGE_BUILD_HASH",
            0x1000_0008,
        );
        assert_eq!(build_hash(&e).unwrap(), 6);
        // A longer identifier that merely starts or ends with the name, the
        // name in another crate, or under a module: not it (review of
        // ksk-uxyw, finding 7).
        for name in [
            "_RNvC1a18IMAGE_BUILD_HASH_X",
            "_RNvCs1_3foo20XX16IMAGE_BUILD_HASH",
            "_RNvCs1_3foo16IMAGE_BUILD_HASH",
            "_RNvNtCs1_15kiseki_fw_stm323mod16IMAGE_BUILD_HASH",
            "_ZN3foo16IMAGE_BUILD_HASH17h0123456789abcdefE",
            "XIMAGE_BUILD_HASH",
        ] {
            let e = elf_with_symbol(&[(0x0800_0000, &[0u8; 32])], name, 0x0800_0000);
            let m = build_hash(&e).unwrap_err();
            assert!(m.contains("no `IMAGE_BUILD_HASH` symbol"), "{name}: {m}");
        }
        // No symbol table at all (an image from before the identity).
        let m = build_hash(&elf(&[(0x0800_0000, &[0u8; 32])])).unwrap_err();
        assert!(m.contains("no symbol table"), "{m}");
        // The symbol outside every loadable segment.
        let e = elf_with_symbol(
            &[(0x0800_0000, &[0u8; 32])],
            "IMAGE_BUILD_HASH",
            0x0800_001C,
        );
        let m = build_hash(&e).unwrap_err();
        assert!(m.contains("no loadable segment"), "{m}");
        // Not an ELF, and every truncation of a good one: an error, no panic.
        assert!(build_hash(b"nope").is_err());
        let good = firmware_elf(0x0800_2000, &[7u8; 64], 9);
        for n in 0..good.len() {
            let _ = build_hash(&good[..n]);
        }
    }

    /// The symbol's `st_info`/`st_shndx` (the second entry of the table).
    fn patch_symbol(e: &mut [u8], info: u8, shndx: u16) {
        let shoff = u32::from_le_bytes(e[0x20..0x24].try_into().unwrap()) as usize;
        let symtab = shoff + 40;
        let sym = u32::from_le_bytes(e[symtab + 16..symtab + 20].try_into().unwrap()) as usize + 16;
        e[sym + 12] = info;
        e[sym + 14..sym + 16].copy_from_slice(&shndx.to_le_bytes());
    }

    /// An undefined reference, a section or a function symbol of the name
    /// is not the static (review of ksk-uxyw, finding 9).
    #[test]
    fn only_a_defined_data_symbol_counts() {
        let good = firmware_elf(0x0800_2000, &[7u8; 64], 5);
        for (info, shndx) in [(1u8, 0u16), (3, 1), (2, 1), (4, 1)] {
            let mut e = good.clone();
            patch_symbol(&mut e, info, shndx);
            let m = build_hash(&e).unwrap_err();
            assert!(m.contains("no `IMAGE_BUILD_HASH`"), "{info} {shndx}: {m}");
        }
        let mut e = good.clone();
        patch_symbol(&mut e, 0x11, 1); // global object
        assert_eq!(build_hash(&e).unwrap(), 5);
    }

    /// The hash is read where the image puts it: a segment whose load
    /// (physical) address differs from its virtual one is followed to its
    /// load address; two segments over the same bytes are refused, so the
    /// checked bytes are the written bytes (review of ksk-uxyw, finding 5).
    #[test]
    fn the_hash_is_read_from_the_bytes_written() {
        const START: u32 = 0x0800_2000;
        let mut b = vec![7u8; 64];
        b[16..24].copy_from_slice(&0x600du64.to_le_bytes());
        // Two segments over the same flash bytes, the second with another hash.
        let e = elf_with_symbol(
            &[(START, &b), (START + 16, &0xbadu64.to_le_bytes())],
            "IMAGE_BUILD_HASH",
            START + 16,
        );
        assert!(build_hash(&e).is_err());
        assert!(
            flat_binary(&e, START, 0x0808_0000)
                .unwrap_err()
                .contains("overlap")
        );
        // VMA (the symbol's address) != LMA: the bytes land 0x100 higher;
        // the hash is read there, in the flat image.
        let lead = vec![0xEEu8; 0x100];
        let mut e = elf_with_symbol(
            &[(START, &lead), (0x2000_0000, &b)],
            "IMAGE_BUILD_HASH",
            0x2000_0010,
        );
        let h = 52 + 32; // the second program header: paddr after `lead`
        e[h + 12..h + 16].copy_from_slice(&(START + 0x100).to_le_bytes());
        assert_eq!(build_hash_address(&e).unwrap(), START + 0x110);
        let flat = flat_binary(&e, START, 0x0808_0000).unwrap();
        assert_eq!(build_hash_in(&e, &flat, START).unwrap(), 0x600d);
        assert_eq!(build_hash(&e).unwrap(), 0x600d);
        // The flat image's bytes at that address are what is read: change
        // them and the hash changes.
        let mut other = flat.clone();
        other[0x110] ^= 1;
        assert_eq!(build_hash_in(&e, &other, START).unwrap(), 0x600c);
        // A symbol that loads outside the image given: refused.
        let m = build_hash_in(&e, &flat[..0x110], START).unwrap_err();
        assert!(m.contains("outside the image written"), "{m}");
        // Two segments whose file bytes hold the symbol's address: refused.
        let e = elf_with_symbol(
            &[(START, &b), (START + 0x1000, &b)],
            "IMAGE_BUILD_HASH",
            START + 16,
        );
        let mut e = e;
        let h = 52 + 32;
        e[h + 8..h + 12].copy_from_slice(&START.to_le_bytes()); // vaddr as the first
        let m = build_hash_address(&e).unwrap_err();
        assert!(m.contains("in 2 loadable segments"), "{m}");
    }

    /// A segment loaded far above the others (0xFFFF_0000) costs nothing:
    /// the hash is read from its own segment, and the bounded flat image is
    /// refused before it allocates (review of ksk-uxyw, delta finding 1).
    #[test]
    fn a_far_segment_is_refused_without_a_large_allocation() {
        const START: u32 = 0x0800_2000;
        let mut b = vec![7u8; 64];
        b[16..24].copy_from_slice(&0x600du64.to_le_bytes());
        let e = elf_with_symbol(
            &[(START, &b), (0xFFFF_0000, &[1u8; 16])],
            "IMAGE_BUILD_HASH",
            START + 16,
        );
        assert_eq!(build_hash(&e).unwrap(), 0x600d);
        let m = flat_binary(&e, START, 0x0808_0000).unwrap_err();
        assert!(m.contains("past the end of flash"), "{m}");
        // The symbol in the far segment: read from it, still no span.
        let mut far = [0u8; 16];
        far[0..8].copy_from_slice(&0xbeefu64.to_le_bytes());
        let e = elf_with_symbol(
            &[(START, &b), (0xFFFF_0000, &far)],
            "IMAGE_BUILD_HASH",
            0xFFFF_0000,
        );
        assert_eq!(build_hash(&e).unwrap(), 0xbeef);
    }

    #[test]
    fn flat_binary_with_a_gap_and_the_checks() {
        let e = elf(&[(0x0800_2000, &[1, 2, 3, 4]), (0x0800_2008, &[9, 9])]);
        assert_eq!(
            flat_binary(&e, 0x0800_2000, 0x0808_0000).unwrap(),
            vec![1, 2, 3, 4, 0xFF, 0xFF, 0xFF, 0xFF, 9, 9]
        );
        let low = elf(&[(0x0800_0000, &[1, 2, 3, 4])]);
        let m = flat_binary(&low, 0x0800_2000, 0x0808_0000).unwrap_err();
        assert!(m.contains("overwrite the bootloader"), "{m}");
        let high = elf(&[(0x0800_3000, &[1])]);
        assert!(flat_binary(&high, 0x0800_2000, 0x0808_0000).is_err());
        let big = elf(&[(0x0800_2000, &[0; 16])]);
        let m = flat_binary(&big, 0x0800_2000, 0x0800_2008).unwrap_err();
        assert!(m.contains("does not fit"), "{m}");
        assert!(flat_binary(b"nope", 0, 1).is_err());
    }
}
