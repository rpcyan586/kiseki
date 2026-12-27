// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The guard on hand-written disassemblies: a frame it cannot parse, or
//! input it cannot make sense of, must fail rather than pass. Each case's
//! code gets a fixed tail (`Reset`, `HardFault` and 20 small functions: a
//! disassembly without them is refused) and a symbol table made from its
//! labels (a label to the next one).
#![allow(clippy::unwrap_used, clippy::panic)]
use super::*;
use std::fmt::Write as _;

const STACK: &str = "  Name: .kiseki_stack (42)\n";
const DATA_ONLY: &str = "  Name: .data (42)\n";
/// The F103xE behind Katapult: the stack below the Katapult slot.
const SPLIT: &str = "  Name: .kiseki_bootreq (42)\n    Type: SHT_NOBITS (0x8)\n    Address: 0x20004FF8\n  Section {\n    Name: .data (7)\n    Address: 0x20005000\n";
/// The STM32F042: the vectors' copy starts the SRAM.
const VECTORS: &str = "  Name: .kiseki_vectors (42)\n    Type: SHT_NOBITS (0x8)\n    Address: 0x20000000\n    Offset: 0x0\n    Size: 192\n  Section {\n    Name: .data (7)\n    Address: 0x20005000\n    Size: 4\n";

#[derive(PartialEq)]
enum Tail {
    SetsSp,
    /// `Reset` keeps the bootloader's stack pointer.
    KeepsSp,
    None,
}

struct Case {
    name: &'static str,
    verdict: Verdict,
    /// What the report must say.
    says: &'static str,
    sections: &'static str,
    stack_end: &'static str,
    stack_start: &'static str,
    /// A label that gets no symbol of its own.
    unnamed: &'static str,
    tail: Tail,
    code: &'static str,
}

const CASE: Case = Case {
    name: "",
    verdict: Verdict::Pass,
    says: "",
    sections: STACK,
    stack_end: "20000000",
    stack_start: "20004ff8",
    unnamed: "",
    tail: Tail::SetsSp,
    code: "",
};

fn dump_of(c: &Case) -> Dump {
    let mut code = c.code.to_string();
    if c.tail != Tail::None {
        let sp = if c.tail == Tail::SetsSp {
            "msr\tmsp, r0"
        } else {
            "mov\tr1, r0"
        };
        write!(
            code,
            "08100000 <Reset>:\n 8100000:      \tldr\tr0, [pc, #0x30]         @ 0x8100034 <Reset+0x34>\n 8100002:      \t{sp}\n 8100004:      \tbx\tlr\n\
             08100100 <HardFault>:\n 8100100:      \tmov\tr0, sp\n 8100102:      \tmov\tsp, r1\n 8100104:      \tbx\tr2\n"
        )
        .unwrap();
        for i in 0..20 {
            let a = 0x0810_3000 + 16 * i;
            write!(code, "{a:08x} <pad::f{i}>:\n {a:x}:      \tbx\tlr\n").unwrap();
        }
    }
    let labels: Vec<(i64, &str)> = code
        .lines()
        .filter_map(|l| {
            let (a, name) = l.strip_suffix(">:")?.split_once(" <")?;
            (name != c.unnamed).then(|| (hex(a).unwrap(), name))
        })
        .collect();
    let last = code
        .lines()
        .filter_map(|l| hex(code_line(l)?.0))
        .next_back()
        .unwrap_or(0);
    let mut symbols = String::new();
    for (i, (a, name)) in labels.iter().enumerate() {
        let end = labels.get(i + 1).map_or(last + 4, |n| n.0);
        writeln!(symbols, "{a:08x} {:08x} T {name}", end - a).unwrap();
    }
    writeln!(symbols, "{} A _stack_end", c.stack_end).unwrap();
    writeln!(symbols, "{} A _stack_start", c.stack_start).unwrap();
    Dump {
        sections: c.sections.into(),
        symbols,
        code,
    }
}

#[test]
fn hand_written_images() {
    for c in CASES {
        // The tools write CRLF line ends on Windows.
        for crlf in [false, true] {
            let mut d = dump_of(c);
            if crlf {
                for t in [&mut d.sections, &mut d.symbols, &mut d.code] {
                    *t = t.replace('\n', "\r\n");
                }
            }
            let r = check(&d);
            let text = r.lines.join("\n");
            assert_eq!(r.verdict, c.verdict, "{} (crlf {crlf}):\n{text}", c.name);
            assert!(
                text.contains(c.says),
                "{}: no `{}` in\n{text}",
                c.name,
                c.says
            );
        }
    }
}

#[test]
fn the_exemption_is_by_exact_name() {
    let c = CASES.iter().find(|c| c.name.contains("is exempt")).unwrap();
    let text = check(&dump_of(c)).lines.join("\n");
    assert!(
        text.contains("stack_overflow_test_large: 3084 bytes, exempt"),
        "{text}"
    );
    assert!(
        !text.contains("FAIL kiseki_fw_stm32::status::stack_overflow_test_large:"),
        "{text}"
    );
}

/// `Reset` and `HardFault` may set SP, but not move it by an unknown amount.
#[test]
fn an_unknown_adjustment_fails_in_the_functions_that_set_sp() {
    for (after, adjust) in [
        ("8100002:      \tmsr\tmsp, r0\n", "add\tsp, r4"),
        ("8100102:      \tmov\tsp, r1\n", "sub.w\tsp, sp, r4"),
    ] {
        let mut d = dump_of(&CASE);
        assert_eq!(check(&d).verdict, Verdict::Pass);
        let at = &after[..7];
        let line = format!("{after} {at}:      \tmvn\tr4, #0xbff\n {at}:      \t{adjust}\n");
        assert!(d.code.contains(after));
        d.code = d.code.replace(after, &line);
        let r = check(&d);
        assert_eq!(
            r.verdict,
            Verdict::Fail,
            "{adjust}:\n{}",
            r.lines.join("\n")
        );
    }
}

/// A negative adjustment must not be taken off the frame.
#[test]
fn a_negative_adjustment_fails() {
    let c = Case {
        code: "08000100 <a::neg>:\n 8000100:      \tpush\t{r4, lr}\n 8000102:      \tsub.w\tsp, sp, #0x640\n 8000106:      \tsub.w\tsp, sp, #-0x64\n",
        ..CASE
    };
    let text = check(&dump_of(&c)).lines.join("\n");
    assert!(
        text.contains("FAIL a::neg: SP written in a way not parsed"),
        "{text}"
    );
    assert!(text.contains("a::neg: frame 1608 bytes"), "{text}");
}

/// Operands that are not the numbers expected must not count as nothing.
#[test]
fn an_operand_that_is_not_a_number_is_unparsed() {
    let none = HashMap::new();
    for (op, args) in [
        ("sub", "sp, #zz"),
        ("add", "sp, #"),
        ("ldr", "r0, [sp], #q"),
        ("push", "r4"),
        ("add", "sp, r3"),
    ] {
        assert!(
            matches!(effect(op, args, &none), Effect::Unparsed(_)),
            "{op} {args}"
        );
    }
    for (op, args) in [("mov", "sp, r0"), ("ldr", "r0, [sp, #-0xc]!")] {
        assert!(
            matches!(effect(op, args, &none), Effect::SetsSp),
            "{op} {args}"
        );
    }
}

const CASES: &[Case] = &[
    Case {
        name: "frames within the budget, literal words skipped",
        verdict: Verdict::Pass,
        says: "1536  push first, pushes 36, adjustments 1500  a::small",
        code: "\
08000100 <a::small>:
 8000100:      \tpush\t{r4, r5, r6, r7, lr}
 8000102:      \tadd\tr7, sp, #0xc
 8000104:      \tpush.w\t{r8, r9, r10, r11}
 8000108:      \tsubw\tsp, sp, #0x5dc
 800010c:      \tstm.w\tsp, {r0, r1}
 8000110:      \tldr\tr8, [sp], #4
 8000114:      \taddw\tsp, sp, #0x5dc
 8000118:      \tpop.w\t{r8, r9, r10, r11}
 800011c:      \tpop\t{r4, r5, r6, r7, pc}
 800011e: 00 00 00 20  \t.word\t0x20000000

08000200 <a::leaf>:
 8000200:      \tsub\tsp, #0x1c0
 8000202:      \tstr\tr0, [sp]
 8000204:      \tadd\tsp, #0x1c0
 8000206:      \tbx\tlr

",
        ..CASE
    },
    Case {
        name: "pushes plus adjustment one word over the budget",
        verdict: Verdict::Fail,
        says: "a::big: frame 1540 bytes (pushes 4, adjustments 1536) over the budget 1536",
        code: "\
08000100 <a::big>:
 8000100:      \tstr\tr11, [sp, #-4]!
 8000104:      \tsub.w\tsp, sp, #0x600
",
        ..CASE
    },
    Case {
        name: "adjustment without a push first, over the leaf budget",
        verdict: Verdict::Fail,
        says: "a::leaf: frame 452 bytes with an adjustment not preceded by a push",
        code: "\
08000200 <a::leaf>:
 8000200:      \tsub\tsp, #0x1c4
 8000202:      \tadd\tsp, #0x1c4
 8000204:      \tbx\tlr
",
        ..CASE
    },
    Case {
        name: "adjustment by movw/movt, over the budget",
        verdict: Verdict::Fail,
        says: "a::wide: frame 1800 bytes",
        code: "\
08000100 <a::wide>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tmovw\tr0, #0x700
 8000106:      \tmovt\tr0, #0x0
 800010a:      \tsub.w\tsp, sp, r0
",
        ..CASE
    },
    Case {
        name: "adjustment by a literal word, over the budget",
        verdict: Verdict::Fail,
        says: "a::lit: frame 4104 bytes",
        code: "\
08000100 <a::lit>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tldr\tr1, [pc, #0x8]          @ 0x800010c <a::lit+0xc>
 8000104:      \tsub\tsp, r1
 8000106:      \tadd\tsp, r1
 8000108:      \tpop\t{r7, pc}
 800010a:      \tnop
 800010c: 00 10 00 00  \t.word\t0x00001000
",
        ..CASE
    },
    Case {
        name: "adjustment by a register of unknown value",
        verdict: Verdict::Fail,
        says: "a::dyn: SP written in a way not parsed: 8000104:sub.w sp, sp, r2 (r2 not set by the instructions right before)",
        code: "\
08000100 <a::dyn>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tmov\tr7, sp
 8000104:      \tsub.w\tsp, sp, r2
",
        ..CASE
    },
    Case {
        name: "mov sp outside the SP-setting entries",
        verdict: Verdict::Fail,
        says: "a::switch: SP written in a way not parsed: 8000102:mov sp, r0",
        code: "\
08000100 <a::switch>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tmov\tsp, r0
",
        ..CASE
    },
    Case {
        name: "the large-frame hardware test function is exempt",
        verdict: Verdict::Fail,
        says: "FAIL kiseki_fw_stm32::status::stack_overflow_test_large_not: frame 3084",
        code: "\
0800e220 <kiseki_fw_stm32::status::stack_overflow_test_large>:
 800e220:      \tpush\t{r7, lr}
 800e224:      \tsubw\tsp, sp, #0xc04

0800e300 <kiseki_fw_stm32::status::stack_overflow_test_large_not>:
 800e300:      \tpush\t{r7, lr}
 800e304:      \tsubw\tsp, sp, #0xc04
",
        ..CASE
    },
    Case {
        name: "a call between the constant and the adjustment",
        verdict: Verdict::Fail,
        says: "a::call_clobber: SP written in a way not parsed",
        code: "\
08000100 <a::call_clobber>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tmovs\tr0, #0x8
 8000104:      \tbl\t0x8000200 <a::f>
 8000108:      \tsub.w\tsp, sp, r0
",
        ..CASE
    },
    Case {
        name: "a second destination between the constant and the adjustment",
        verdict: Verdict::Fail,
        says: "a::ldrd: SP written in a way not parsed",
        code: "\
08000100 <a::ldrd>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tmovs\tr1, #0x8
 8000104:      \tldrd\tr0, r1, [r2]
 8000108:      \tsub.w\tsp, sp, r1
",
        ..CASE
    },
    Case {
        name: "a bit-field insert between the constant and the adjustment",
        verdict: Verdict::Fail,
        says: "a::bfi: SP written in a way not parsed",
        code: "\
08000100 <a::bfi>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tmovs\tr1, #0x8
 8000104:      \tbfi\tr1, r2, #12, #4
 8000108:      \tsub.w\tsp, sp, r1
",
        ..CASE
    },
    Case {
        name: "any instruction between the constant and the adjustment",
        verdict: Verdict::Fail,
        says: "a::gap: SP written in a way not parsed",
        code: "\
08000100 <a::gap>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tmovw\tr0, #0x10
 8000106:      \tadd\tr7, sp, #0x0
 8000108:      \tsub\tsp, r0
",
        ..CASE
    },
    Case {
        name: "a symbol inside a function does not split its frame",
        verdict: Verdict::Fail,
        says: "a::big: frame 1888 bytes",
        unnamed: "some_marker",
        code: "\
08000100 <a::big>:
 8000100:      \tpush\t{r4, r5, r6, r7, lr}
 8000102:      \tsubw\tsp, sp, #0x590
08000106 <some_marker>:
 8000106:      \tsub\tsp, #0x1bc
 8000108:      \tstr\tr0, [sp]
",
        ..CASE
    },
    Case {
        name: "code before the first symbol is checked",
        verdict: Verdict::Fail,
        says: "code without a symbol after the start, at 80000f0>: frame 3848 bytes",
        code: "\
 80000f0:      \tpush\t{r7, lr}
 80000f2:      \tsubw\tsp, sp, #0xf00
08000100 <a::ok>:
 8000100:      \tbx\tlr
",
        ..CASE
    },
    Case {
        name: "an adjustment after the epilogue takes the leaf budget",
        verdict: Verdict::Fail,
        says: "a::paths: frame 1536 bytes with an adjustment not preceded by a push",
        code: "\
08000100 <a::paths>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tsub\tsp, #0x8
 8000104:      \tcbz\tr0, 0x8000110
 8000106:      \tadd\tsp, #0x8
 8000108:      \tpop\t{r7, pc}
 8000110:      \tadd\tsp, #0x8
 8000112:      \tpop.w\t{r7, lr}
 8000116:      \tsubw\tsp, sp, #0x5f0
 800011a:      \tstr\tr0, [sp]
",
        ..CASE
    },
    Case {
        name: "an empty disassembly is refused",
        verdict: Verdict::Refused,
        says: "no code seen",
        tail: Tail::None,
        code: "\
",
        ..CASE
    },
    Case {
        name: "a disassembly without Reset and HardFault is refused",
        verdict: Verdict::Refused,
        says: "no code seen",
        tail: Tail::None,
        code: "\
08000100 <a::f>:
 8000100:      \tbx\tlr
",
        ..CASE
    },
    Case {
        name: "an image without .kiseki_stack is refused",
        verdict: Verdict::Refused,
        says: "",
        sections: DATA_ONLY,
        code: "\
",
        ..CASE
    },
    Case {
        name: "the stack below the Katapult slot is checked",
        verdict: Verdict::Fail,
        says: "a::big: frame 3084 bytes",
        sections: SPLIT,
        code: "\
08000100 <a::big>:
 8000100:      \tpush\t{r7, lr}
 8000102:      \tsubw\tsp, sp, #0xc04
",
        ..CASE
    },
    Case {
        name: "a stack not starting the SRAM is refused",
        verdict: Verdict::Refused,
        says: "starting the SRAM",
        stack_end: "20000100",
        code: "\
",
        ..CASE
    },
    Case {
        name: "a Katapult image with its stack elsewhere is refused",
        verdict: Verdict::Refused,
        says: "starting the SRAM",
        sections: SPLIT,
        stack_end: "2400000",
        code: "\
",
        ..CASE
    },
    Case {
        name: "a stack from the SRAM start whose top is not the slot is refused",
        verdict: Verdict::Refused,
        says: "starting the SRAM",
        sections: SPLIT,
        stack_start: "20020000",
        code: "\
",
        ..CASE
    },
    Case {
        name: "a stack above the vectors: at the budget",
        verdict: Verdict::Pass,
        says: "640  push first",
        sections: VECTORS,
        stack_end: "200000c0",
        code: "\
08000100 <a::big>:
 8000100:      \tpush\t{r4, r5, r6, r7, lr}
 8000102:      \tldr\tr6, [pc, #0x8]          @ 0x800010c <a::big+0xc>
 8000104:      \tadd\tsp, r6
 800010c: 94 fd ff ff  \t.word\t0xfffffd94
",
        ..CASE
    },
    Case {
        name: "a stack above the vectors: over the budget",
        verdict: Verdict::Fail,
        says: "over the budget 640",
        sections: VECTORS,
        stack_end: "200000c0",
        code: "\
08000100 <a::big>:
 8000100:      \tpush\t{r4, r5, r6, r7, lr}
 8000102:      \tldr\tr6, [pc, #0x8]          @ 0x800010c <a::big+0xc>
 8000104:      \tadd\tsp, r6
 800010c: 90 fd ff ff  \t.word\t0xfffffd90
",
        ..CASE
    },
    Case {
        name: "an image that does not set SP",
        verdict: Verdict::Fail,
        says: "Reset does not set SP",
        sections: VECTORS,
        stack_end: "200000c0",
        tail: Tail::KeepsSp,
        code: "\
08000100 <a::small>:
 8000100:      \tpush\t{r4, lr}
",
        ..CASE
    },
    Case {
        name: "a stack at that address without the vectors is refused",
        verdict: Verdict::Refused,
        says: "starting the SRAM",
        stack_end: "200000c0",
        code: "\
",
        ..CASE
    },
];
