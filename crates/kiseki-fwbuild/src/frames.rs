// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Stack frame guard for the images with the stack below the statics
//! (K-618: the STM32F103 and the STM32F042), no hardware needed. `ks-fw`
//! runs it on every image it links whose chip has that layout, and the
//! build fails when it fails. It reads the output of the Rust toolchain's
//! own LLVM tools and needs no shell, so it is the same check on Linux,
//! macOS and Windows.
//!
//! **Why.** In those images the stack starts at the bottom of the SRAM
//! (0x2000_0000: `.kiseki_stack`, or on an F103xE behind Katapult the
//! stack below the Katapult slot, build.rs) and an overflow is caught only
//! because its first write below the SRAM faults. Below the SRAM of every
//! STM32F103 here lie 0x1FFF_F810..0x1FFF_FFFF, reserved (2032 bytes),
//! then the option bytes (0x1FFF_F800..0x1FFF_F80F) and the system memory
//! (0x1FFF_F000..0x1FFF_F7FF, the ROM bootloader) (RM0008 Rev 21, section
//! 3.3, p. 50, and Table 5, p. 55; DS5319 Rev 20, Figure 11, p. 34, the
//! x8/xB; DS5792 Rev 13, Figure 9, p. 40, the xC/xD/xE). What a data write
//! to the reserved range does is not stated by ST (hwtest 363, K-619,
//! measures it); what a write to the option bytes or the system memory
//! does is not stated either, and if it is ignored the function runs on
//! with ROM bytes for locals. So the first write below the SRAM must land
//! in the reserved 2032 bytes, and that is guaranteed only when no stretch
//! of stack below the last write can be longer than that. The ways SP
//! moves past memory not yet written:
//!
//! - a frame's adjustment (`sub sp`): the frame below the pushes is
//!   written by the function's own stores, in any order;
//! - a push writes at once, within 56 bytes of the SP before it;
//! - a call writes nothing, so a callee runs on from the caller's frame:
//!   its push writes within 56 bytes of that; a leaf that adjusts SP
//!   without a push (no write at its top) adds its whole frame;
//! - an exception's stacking writes within 36 bytes of SP (32-byte frame,
//!   4 bytes of alignment; no FPU on the M3).
//!
//! Hence two budgets: every frame (pushes plus adjustments) at most 1536
//! bytes, and a frame with an adjustment not preceded by a push (a leaf
//! whose top is unwritten, or code after the function's epilogue that
//! adjusts SP again) at most 448 bytes: 1536 + 448 + 36 = 2020 <= 2032,
//! and 1536 + 56 for a callee's push.
//!
//! The STM32F042 (kiseki-fw-f042) keeps its vectors' copy (192 bytes,
//! `.kiseki_vectors`) between the start of the SRAM and the stack, and
//! only 1024 bytes are reserved below its SRAM (0x1FFF_FC00..0x1FFF_FFFF;
//! the option bytes' block is below them: RM0091 Rev 10, Table 2, p. 51).
//! A write into the copy does not fault, so it is no help to the rule
//! above: the budgets are 640 and 320 there, 640 + 320 + 36 = 996 <= 1024.
//!
//! **How.** Functions are the symbol table's sized code symbols (`llvm-nm
//! -S`; one nested in another is ignored, so a symbol inside a function
//! does not split its frame); code outside every sized symbol is checked as
//! a unit of its own, per gap. Each unit's instructions are scanned:
//!
//! - pushes: `push`, `stmdb sp!`, `str`/`strd` with `[sp, #-n]!`;
//! - adjustments: `sub sp, #imm` (and `sub.w`, `subw`), and `sub sp, rN`
//!   where rN was set by the instructions right before it: `movw` (+
//!   `movt`), `mov`/`movs` with an immediate, or `ldr` from a literal word
//!   of the image. Any other instruction forgets every known constant
//!   (fail closed: a call, a second destination, a bit-field insert may
//!   write the register), so a register whose value is not known there
//!   makes the frame unparsed;
//! - releases (tracked for the leaf rule): `pop`, `ldm sp!`, `ldr rN,
//!   [sp], #n`, `add sp` with an immediate or a known non-negative
//!   constant;
//! - any other instruction that writes SP (`mov sp, rN`, `msr msp`, `add
//!   sp, rN` with rN unknown, ...) is unparsed, except in the functions
//!   that set SP rather than grow a frame: `Reset` (cortex-m-rt's, `msr
//!   msp`) and `HardFault` (K-618's entry, `panic.rs`: SP to
//!   `_stack_start`). An adjustment by an unknown register fails there too.
//!
//! An unparsed SP write fails the check. A unit's frame is the sum of all
//! its pushes and adjustments (several prologues on different paths are
//! added: conservative). It is "adjustment first" when some adjustment
//! comes while the pushes and adjustments before it are all released (the
//! straight-line count back at zero): then the leaf budget applies to the
//! whole frame. Calls are not followed: this bounds frames, not the depth
//! of a chain (K-97). A disassembly without code, or without the `Reset`
//! and `HardFault` symbols, is refused rather than passed.
//!
//! The layout holds only if the image itself puts SP at `_stack_start`:
//! `Reset` without `msr msp` (cortex-m-rt built without `set-sp`) fails.
//!
//! Exempt by construction: the large-frame function of the
//! `stack-overflow-large-test` feature (`status.rs`), whose ~3 KiB frame is
//! the hardware test of this very limit (hwtest 363 step 6). It exists only
//! in an image built with that feature (a hardware-test image: features
//! enter the build hash, so a printer config refuses it); in every other
//! image the name matches nothing. Matched by the exact symbol name.
//!
//! Changing a budget: only with the arithmetic above (and the reserved
//! range of the part, if another chip gets this layout).

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::Command;

/// The functions that set SP rather than grow a frame.
const SP_SETTERS: [&str; 2] = ["Reset", "HardFault"];
/// The hardware test of the limit itself (module docs).
const EXEMPT: &str = "kiseki_fw_stm32::status::stack_overflow_test_large";
/// Fewer units of code than this is not an image.
const MIN_UNITS: usize = 20;

/// What the LLVM tools print about an image.
pub struct Dump {
    /// `llvm-readobj --sections`
    pub sections: String,
    /// `llvm-nm -C -S --defined-only`
    pub symbols: String,
    /// `llvm-objdump -d -C --no-show-raw-insn`
    pub code: String,
}

/// How the check of an image ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// Every frame parsed and within its budget.
    Pass,
    /// A frame over budget or not parsed.
    Fail,
    /// Not an image of this layout, or no code seen.
    Refused,
}

/// The verdict and the lines that explain it.
pub struct Report {
    /// How it ended.
    pub verdict: Verdict,
    /// The failures, then the largest frames.
    pub lines: Vec<String>,
}

/// The budgets of a layout, in bytes.
struct Budget {
    frame: i64,
    leaf: i64,
}

/// An LLVM tool: on `PATH`, else the Rust toolchain's own copy (`rustup
/// component add llvm-tools`: `<sysroot>/lib/rustlib/<host>/bin`, not on
/// `PATH` by default). The toolchain is the one cargo uses in `fw`.
fn llvm_tool(fw: &Path, name: &str) -> Option<PathBuf> {
    let file = format!("{name}{}", std::env::consts::EXE_SUFFIX);
    let on_path = std::env::var_os("PATH").and_then(|p| {
        std::env::split_paths(&p)
            .map(|d| d.join(&file))
            .find(|f| f.is_file())
    });
    if on_path.is_some() {
        return on_path;
    }
    let out = Command::new("rustc")
        .args(["--print", "sysroot"])
        .current_dir(fw)
        .output()
        .ok()?;
    let sysroot = String::from_utf8(out.stdout).ok()?;
    let hosts = std::fs::read_dir(Path::new(sysroot.trim_end()).join("lib/rustlib")).ok()?;
    hosts
        .flatten()
        .map(|h| h.path().join("bin").join(&file))
        .find(|f| f.is_file())
}

/// Run the LLVM tools on `elf`; `fw` is the firmware workspace.
pub fn dump(fw: &Path, elf: &Path) -> Result<Dump, String> {
    let run = |name: &str, args: &[&str]| -> Result<String, String> {
        let tool = llvm_tool(fw, name).ok_or_else(|| {
            format!(
                "the stack frame check needs {name} of the Rust toolchain: run `rustup component \
                 add llvm-tools` (or put llvm-objdump, llvm-readobj and llvm-nm on PATH)"
            )
        })?;
        let out = Command::new(&tool)
            .args(args)
            .arg(elf)
            .output()
            .map_err(|e| format!("cannot run {}: {e}", tool.display()))?;
        if !out.status.success() {
            return Err(format!(
                "{} failed on {} ({}): {}",
                tool.display(),
                elf.display(),
                out.status,
                String::from_utf8_lossy(&out.stderr).trim()
            ));
        }
        Ok(String::from_utf8_lossy(&out.stdout).into_owned())
    };
    Ok(Dump {
        sections: run("llvm-readobj", &["--sections"])?,
        symbols: run("llvm-nm", &["-C", "-S", "--defined-only"])?,
        code: run("llvm-objdump", &["-d", "-C", "--no-show-raw-insn"])?,
    })
}

fn hex(s: &str) -> Option<i64> {
    i64::from_str_radix(s.strip_prefix("0x").unwrap_or(s), 16).ok()
}

/// An immediate without its `#`: decimal or `0x` hexadecimal, signed.
fn num(s: &str) -> Option<i64> {
    match s.strip_prefix('-') {
        Some(s) => num(s).map(|v| -v),
        None if s.starts_with("0x") => hex(s),
        None => s.parse().ok(),
    }
}

/// The registers in a `{r4-r7, lr}` list.
fn registers(args: &str) -> Option<i64> {
    let list = args.split_once('{')?.1.split_once('}')?.0;
    let index = |r: &str| {
        r.trim()
            .trim_start_matches(|c: char| !c.is_ascii_digit())
            .parse::<i64>()
            .ok()
    };
    let mut n = 0;
    for r in list.split(',').filter(|r| !r.trim().is_empty()) {
        n += match r.split_once('-') {
            Some((a, b)) => index(b)? - index(a)? + 1,
            None => 1,
        };
    }
    Some(n)
}

/// The value of the absolute symbol `name`; none when it is missing or
/// there are several.
fn symbol(symbols: &str, name: &str) -> Option<i64> {
    let mut found = symbols.lines().filter_map(|l| {
        let mut f = l.split_whitespace();
        let value = f.next()?;
        (f.last() == Some(name)).then(|| hex(value))?
    });
    let v = found.next()?;
    found.next().is_none().then_some(v)
}

/// The address and size `llvm-readobj` prints for the section `name`.
fn section(sections: &str, name: &str) -> Option<(i64, Option<i64>)> {
    let head = format!("Name: {name} ");
    let mut lines = sections.lines().skip_while(|l| !l.contains(&head)).skip(1);
    let mut address = None;
    for l in lines.by_ref().take_while(|l| !l.contains("Name:")) {
        let mut f = l.split_whitespace();
        match (f.next(), f.next()) {
            (Some("Address:"), Some(v)) => address = hex(&v.to_ascii_lowercase()),
            (Some("Size:"), Some(v)) => return Some((address?, num(v))),
            _ => {}
        }
    }
    address.map(|a| (a, None))
}

/// The layout, identified exactly (build.rs): the stack's lowest address
/// (`_stack_end`) is the start of the SRAM, and either the stack is the
/// `.kiseki_stack` section, or (the split layout behind Katapult) the
/// stack's top (`_stack_start`) is the Katapult slot, `.kiseki_bootreq`.
/// On the STM32F042 the stack starts right above `.kiseki_vectors`, which
/// starts the SRAM and is 192 bytes long. Another image with a request
/// slot (an H7 behind Katapult, its stack in the DTCM) has none.
fn budget(d: &Dump) -> Option<Budget> {
    const SRAM: i64 = 0x2000_0000;
    const VECTORS: i64 = 192;
    let end = symbol(&d.symbols, "_stack_end")?;
    if end == SRAM + VECTORS
        && section(&d.sections, ".kiseki_vectors") == Some((SRAM, Some(VECTORS)))
    {
        return Some(Budget {
            frame: 640,
            leaf: 320,
        });
    }
    let stack = d.sections.contains("Name: .kiseki_stack ");
    let split = || {
        let slot = section(&d.sections, ".kiseki_bootreq").map(|(a, _)| a);
        slot.is_some() && slot == symbol(&d.symbols, "_stack_start")
    };
    (end == SRAM && (stack || split())).then_some(Budget {
        frame: 1536,
        leaf: 448,
    })
}

/// A sized code symbol: `start..end`, the Thumb bit cleared.
struct Function {
    start: i64,
    end: i64,
    name: String,
}

/// The sized code symbols in address order, without those nested in the
/// one before, and whether `Reset` and `HardFault` are among all of them.
fn functions(symbols: &str) -> (Vec<Function>, [bool; 2]) {
    let mut all: Vec<(i64, i64, &str)> = symbols
        .lines()
        .filter_map(|l| {
            let mut f = l.splitn(4, ' ');
            let (a, size, kind, name) = (f.next()?, f.next()?, f.next()?, f.next()?);
            matches!(kind, "t" | "T").then_some(())?;
            Some((hex(a)?, hex(size)?, name))
        })
        .collect();
    all.sort_unstable();
    let seen = SP_SETTERS.map(|s| all.iter().any(|(_, _, n)| *n == s));
    let mut out: Vec<Function> = Vec::new();
    for (a, size, name) in all {
        let start = a & !1;
        let end = start + size;
        if end <= start || out.last().is_some_and(|p| start < p.end) {
            continue;
        }
        out.push(Function {
            start,
            end,
            name: name.to_string(),
        });
    }
    (out, seen)
}

/// Where an address is: in the function of this index, or in the gap
/// after this many functions.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Place {
    In(usize),
    Gap(usize),
}

fn place(functions: &[Function], pc: i64) -> Place {
    let after = functions.partition_point(|f| f.start <= pc);
    match after.checked_sub(1) {
        Some(i) if functions.get(i).is_some_and(|f| pc < f.end) => Place::In(i),
        _ => Place::Gap(after),
    }
}

/// An `address: rest` line of the disassembly.
fn code_line(l: &str) -> Option<(&str, &str)> {
    let (pc, rest) = l.trim_start_matches(' ').split_once(':')?;
    let digits = !pc.is_empty() && pc.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'));
    digits.then(|| (pc, rest.trim_matches([' ', '\t'])))
}

/// The literal words of the image, by address.
fn literal_words(code: &str) -> HashMap<i64, i64> {
    code.lines()
        .filter_map(|l| {
            let (pc, rest) = code_line(l)?;
            let (_, word) = rest.rsplit_once(".word")?;
            let word = word.split_whitespace().next()?;
            word.starts_with("0x").then_some(())?;
            Some((hex(pc)?, hex(word)?))
        })
        .collect()
}

/// What an instruction does to SP.
enum Effect {
    None,
    Push(i64),
    Adjust(i64),
    Release(i64),
    /// SP moved by an amount that is not known, with a remark: fails in
    /// every function.
    Unparsed(String),
    /// SP written in another way: fails but in [`SP_SETTERS`].
    SetsSp,
}

/// `rN`, exactly.
fn is_register(s: &str) -> bool {
    s.strip_prefix('r')
        .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}

/// The number after `, #` at the end of `args`, of the characters `allowed`.
fn last_immediate<'a>(args: &'a str, allowed: &str) -> Option<&'a str> {
    let (before, imm) = args.rsplit_once('#')?;
    (before.ends_with(", ") && !imm.is_empty() && imm.chars().all(|c| allowed.contains(c)))
        .then_some(imm)
}

/// `[sp...]!`: SP written back by the addressing mode.
fn writes_back(args: &str) -> bool {
    args.match_indices("[sp").any(|(i, _)| {
        args.get(i..)
            .and_then(|s| s.split_once(']'))
            .is_some_and(|(_, after)| after.starts_with('!'))
    })
}

fn effect(op: &str, args: &str, constants: &HashMap<String, i64>) -> Effect {
    // A known instruction whose operand is not a number: not parsed.
    let or_unparsed =
        |v: Option<i64>, f: fn(i64) -> Effect| v.map_or_else(|| Effect::Unparsed(String::new()), f);
    let on_sp_block = args.starts_with("sp!");
    if op.starts_with("push") || (op.starts_with("stmdb") && on_sp_block) {
        return or_unparsed(registers(args).map(|n| 4 * n), Effect::Push);
    }
    if op.starts_with("str")
        && let Some((_, rest)) = args.rsplit_once("[sp, #-")
        && let Some((n, after)) = rest.split_once(']')
        && after.starts_with('!')
        && !n.is_empty()
        && n.bytes().all(|b| b.is_ascii_digit() || b == b'x')
    {
        return or_unparsed(num(n), Effect::Push);
    }
    if op.starts_with("pop") || (op.starts_with("ldm") && on_sp_block) {
        return or_unparsed(registers(args).map(|n| 4 * n), Effect::Release);
    }
    if op.starts_with("ldr")
        && let Some((_, n)) = args.rsplit_once("[sp], #")
    {
        return or_unparsed(num(n), Effect::Release);
    }
    let (sub, add) = (op.starts_with("sub"), op.starts_with("add"));
    if (sub || add)
        && let Some(by) = args.strip_prefix("sp, ")
    {
        let by = by.strip_prefix("sp, ").unwrap_or(by);
        if let Some(n) = by.strip_prefix('#') {
            return or_unparsed(num(n), if sub { Effect::Adjust } else { Effect::Release });
        }
        if is_register(by) {
            let Some(&v) = constants.get(by) else {
                return Effect::Unparsed(format!(
                    " ({by} not set by the instructions right before)"
                ));
            };
            // The register holds 32 bits: a large value is negative.
            let v = if v >= 1 << 31 { v - (1 << 32) } else { v };
            let down = if add { -v } else { v };
            return if down > 0 {
                Effect::Adjust(down)
            } else {
                Effect::Release(-down)
            };
        }
    }
    let reads_only = ["stm", "ldm", "cmp", "cmn", "tst", "teq"]
        .iter()
        .any(|p| op.starts_with(p));
    let writes_sp = ((args == "sp" || args.starts_with("sp,")) && !reads_only)
        || on_sp_block
        || (op.starts_with("msr") && (args.starts_with("msp") || args.starts_with("psp")))
        || writes_back(args)
        || args.contains("[sp], ");
    if writes_sp {
        Effect::SetsSp
    } else {
        Effect::None
    }
}

/// Follow the constants a register-sized adjustment may use: kept only
/// across the instructions known to set them; any other forgets all.
fn track(
    constants: &mut HashMap<String, i64>,
    words: &HashMap<i64, i64>,
    op: &str,
    args: &str,
    comment: &str,
) {
    let set = || -> Option<(String, i64)> {
        let (r, rest) = args.split_once(", ")?;
        is_register(r).then_some(())?;
        let v = match op {
            "movw" => num(last_immediate(args, "-0123456789x")?)?,
            "movt" => {
                let high = num(last_immediate(args, "0123456789x")?)?;
                constants.get(r)? % 65536 + high * 65536
            }
            "mov" | "movs" | "mov.w" | "movs.w" => num(last_immediate(args, "0123456789x")?)?,
            "ldr" | "ldr.w" if rest.starts_with("[pc") => {
                let at = comment.split_whitespace().next()?;
                at.starts_with("0x").then_some(())?;
                *words.get(&hex(at)?)?
            }
            _ => return None,
        };
        Some((r.to_string(), v))
    };
    match set() {
        Some((r, v)) => {
            constants.insert(r, v);
        }
        None => constants.clear(),
    }
}

/// A function, or a stretch of code outside every function.
struct Unit {
    place: Place,
    name: String,
    /// The name that may allow it to set SP: the function's, or the
    /// disassembly's last label.
    setter: String,
    push: i64,
    adjust: i64,
    /// Bytes not released yet, in a straight line.
    open: i64,
    /// Some adjustment came with nothing pushed before it.
    leaf: bool,
    unparsed: String,
}

impl Unit {
    /// Judge the finished unit; its failures go to `lines`, their number is
    /// returned.
    fn finish(self, b: &Budget, tops: &mut Vec<(i64, String)>, lines: &mut Vec<String>) -> usize {
        let Unit { name, .. } = &self;
        let (push, adjust) = (self.push, self.adjust);
        let frame = push + adjust;
        let mut fails = 0;
        if frame > 0 {
            let first = if self.leaf { "adjustment" } else { "push" };
            let mut short: String = name.chars().take(100).collect();
            if short.len() < name.len() {
                short.push_str("...");
            }
            tops.push((
                frame,
                format!("{first} first, pushes {push}, adjustments {adjust}  {short}"),
            ));
        }
        if !self.unparsed.is_empty() {
            lines.push(format!(
                "FAIL {name}: SP written in a way not parsed:{}",
                self.unparsed
            ));
            fails += 1;
        }
        if matches!(self.place, Place::In(_)) && name == EXEMPT {
            if frame > 0 {
                lines.push(format!(
                    "{name}: {frame} bytes, exempt (hardware test of this limit)"
                ));
            }
        } else if frame > b.frame {
            lines.push(format!(
                "FAIL {name}: frame {frame} bytes (pushes {push}, adjustments {adjust}) over the \
                 budget {}",
                b.frame
            ));
            fails += 1;
        } else if self.leaf && frame > b.leaf {
            lines.push(format!(
                "FAIL {name}: frame {frame} bytes with an adjustment not preceded by a push, over \
                 the leaf budget {}",
                b.leaf
            ));
            fails += 1;
        }
        fails
    }
}

/// Check the image `d` describes (module docs).
pub fn check(d: &Dump) -> Report {
    let mut lines = Vec::new();
    let Some(budget) = budget(d) else {
        return Report {
            verdict: Verdict::Refused,
            lines: vec![
                "the image has neither .kiseki_stack nor a stack below the Katapult slot starting \
                 the SRAM, nor a stack above .kiseki_vectors (not an image with the stack below \
                 the statics)"
                    .into(),
            ],
        };
    };
    let (functions, [reset, hard_fault]) = functions(&d.symbols);
    let words = literal_words(&d.code);
    let mut tops: Vec<(i64, String)> = Vec::new();
    let mut constants: HashMap<String, i64> = HashMap::new();
    let mut unit: Option<Unit> = None;
    let mut label = "";
    let (mut units, mut fails) = (0, 0);
    let mut sets_sp = false;
    for l in d.code.lines() {
        let Some((pc, text)) = code_line(l) else {
            if let Some((_, name)) = l.split_once(" <")
                && let Some(name) = name.strip_suffix(">:")
            {
                label = name;
            }
            continue;
        };
        // Data (`.word`, `.short`), printed as bytes: not code.
        if matches!(text.as_bytes(), [a, b, b' ', ..] if a.is_ascii_hexdigit() && b.is_ascii_hexdigit())
        {
            continue;
        }
        let Some(address) = hex(pc) else { continue };
        let here = place(&functions, address);
        if unit.as_ref().is_none_or(|u| u.place != here) {
            if let Some(done) = unit.take() {
                units += 1;
                fails += done.finish(&budget, &mut tops, &mut lines);
            }
            constants.clear();
        }
        let u = unit.get_or_insert_with(|| {
            let named = |i: usize| functions.get(i).map_or("", |f| f.name.as_str());
            let (name, setter) = match here {
                Place::In(i) => (named(i).to_string(), named(i)),
                Place::Gap(n) => {
                    let after = n.checked_sub(1).map_or("the start", named);
                    (
                        format!("<code without a symbol after {after}, at {pc}>"),
                        label,
                    )
                }
            };
            Unit {
                place: here,
                name,
                setter: setter.to_string(),
                push: 0,
                adjust: 0,
                open: 0,
                leaf: false,
                unparsed: String::new(),
            }
        });
        let (text, comment) = text.split_once('@').unwrap_or((text, ""));
        let (op, args) = text
            .split_once([' ', '\t'])
            .map_or((text, ""), |(op, args)| {
                (op, args.trim_matches([' ', '\t']))
            });
        match effect(op, args, &constants) {
            // No tool prints one; it must not make a frame smaller.
            Effect::Push(n) | Effect::Adjust(n) if n < 0 => {
                u.unparsed.push_str(&format!(" {pc}:{op} {args}"));
            }
            Effect::None => {}
            Effect::Push(n) => {
                u.push += n;
                u.open += n;
            }
            Effect::Adjust(n) => {
                u.leaf |= n > 0 && u.open <= 0;
                u.adjust += n;
                u.open += n;
            }
            Effect::Release(n) => u.open -= n,
            Effect::Unparsed(why) => {
                u.unparsed.push_str(&format!(" {pc}:{op} {args}{why}"));
            }
            Effect::SetsSp => {
                if !SP_SETTERS.contains(&u.setter.as_str()) {
                    u.unparsed.push_str(&format!(" {pc}:{op} {args}"));
                }
                sets_sp |= u.setter == "Reset" && op.starts_with("msr") && args.starts_with("msp");
            }
        }
        track(&mut constants, &words, op, args, comment);
    }
    if let Some(done) = unit.take() {
        units += 1;
        fails += done.finish(&budget, &mut tops, &mut lines);
    }
    let verdict = if units < MIN_UNITS || !reset || !hard_fault {
        let found = |yes: bool| if yes { "found" } else { "missing" };
        lines.push(format!(
            "no code seen ({units} units, Reset {}, HardFault {}): refused, not passed",
            found(reset),
            found(hard_fault)
        ));
        Verdict::Refused
    } else {
        if !sets_sp {
            lines.push(
                "FAIL Reset does not set SP: the stack is wherever the bootloader left it \
                 (cortex-m-rt feature `set-sp`)"
                    .into(),
            );
            fails += 1;
        }
        if fails > 0 {
            Verdict::Fail
        } else {
            Verdict::Pass
        }
    };
    lines.push(format!(
        "largest frames (budget {}, after an unpushed adjustment {}):",
        budget.frame, budget.leaf
    ));
    tops.sort_by(|a, b| b.cmp(a));
    lines.extend(
        tops.iter()
            .take(6)
            .map(|(n, what)| format!("  {n:5}  {what}")),
    );
    Report { verdict, lines }
}

#[cfg(test)]
#[path = "tests_frames.rs"]
mod tests;
