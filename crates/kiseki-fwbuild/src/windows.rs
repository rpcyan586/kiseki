// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! What a firmware build needs of `ks-fw` on Windows: it is cargo's rustc
//! wrapper there. Cargo starts it once per crate as `ks-fw <rustc> args...`.
//!
//! - It does the work of `fw/rustc-remap.sh`, the wrapper everywhere else:
//!   the tree and the cargo home are remapped, so that the paths in an image
//!   do not depend on the machine that built it. The same two prefixes.
//! - It lets Rust's GNU toolchain build the programs that run on this
//!   computer (build scripts and proc macros) with no other tool installed.
//!   That toolchain brings a linker, but its `dlltool`, which makes the
//!   import libraries of the Windows API, needs an assembler it does not
//!   bring. LLVM's does not, and `llvm-ar` (the `llvm-tools` component) is
//!   LLVM's `dlltool` when it is started by that name. The GNU linker makes
//!   broken programs of LLVM's import libraries (the first call into
//!   Windows crashes), so these programs are linked with the toolchain's
//!   `rust-lld`, which rustc then runs itself: the GCC in between, which
//!   takes no path with a letter outside the system's code page, is left out.

use std::ffi::{OsStr, OsString};
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

/// Set for the wrapper: the root of the tree being built.
const ROOT_VAR: &str = "KISEKI_RUSTC_REMAP_ROOT";
/// Set for the wrapper with a GNU toolchain: its directory of LLVM tools.
const LLVM_VAR: &str = "KISEKI_RUSTC_LLVM_BIN";
/// Set with [`LLVM_VAR`]: LLVM's `dlltool`.
const DLLTOOL_VAR: &str = "KISEKI_RUSTC_DLLTOOL";
/// The longest command line given to the compiler, in UTF-16 units: Windows
/// takes 32767. Longer ones go through a file.
const COMMAND_MAX: usize = 30_000;

/// Make this program the rustc wrapper of the cargo command `cmd`, which
/// builds in the tree `repo`.
pub(crate) fn use_as_rustc_wrapper(cmd: &mut Command, repo: &Path) -> Result<(), String> {
    let exe = std::env::current_exe().map_err(|e| format!("cannot find this program: {e}"))?;
    cmd.env("RUSTC_WRAPPER", exe).env(ROOT_VAR, repo);
    if let Some((bin, dlltool)) = gnu_tools(&repo.join("fw"))? {
        cmd.env(LLVM_VAR, bin).env(DLLTOOL_VAR, dlltool);
    }
    Ok(())
}

/// The LLVM tools' directory of the GNU toolchain cargo uses in `fw`, and
/// a copy of its `llvm-ar` under the name `dlltool`, in the data directory.
/// `None` with another toolchain (Visual Studio's links by itself), or when
/// there is no `rustc` to ask: cargo then says so.
fn gnu_tools(fw: &Path) -> Result<Option<(PathBuf, PathBuf)>, String> {
    let sysroot = Command::new("rustc")
        .args(["--print", "sysroot"])
        .current_dir(fw)
        .output()
        .ok()
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .unwrap_or_default();
    let bin = Path::new(sysroot.trim_end()).join(r"lib\rustlib\x86_64-pc-windows-gnu\bin");
    if sysroot.is_empty() || !bin.is_dir() {
        return Ok(None);
    }
    let ar = bin.join("llvm-ar.exe");
    let have = std::fs::metadata(&ar).map_err(|e| {
        format!(
            "{}: {e}; run `rustup component add llvm-tools` in {}",
            ar.display(),
            fw.display()
        )
    })?;
    let dir = kiseki_config::data_dir().join("host-tools");
    let dlltool = dir.join("dlltool.exe");
    // A copy keeps the time of its source, so another toolchain's differs.
    let current = std::fs::metadata(&dlltool)
        .is_ok_and(|m| m.len() == have.len() && m.modified().ok() == have.modified().ok());
    if !current {
        // Under another name first, so that no half copy is ever run.
        let new = dir.join(format!("dlltool-{}.new", std::process::id()));
        let copied = std::fs::create_dir_all(&dir)
            .and_then(|()| std::fs::copy(&ar, &new))
            .and_then(|_| std::fs::rename(&new, &dlltool));
        if let Err(e) = copied {
            let _ = std::fs::remove_file(&new);
            return Err(format!(
                "cannot copy {} to {}: {e}; stop other ks-fw builds and try again",
                ar.display(),
                dlltool.display()
            ));
        }
    }
    Ok(Some((bin, dlltool)))
}

/// `name` followed by `value`, one argument.
fn joined(name: &str, value: &OsStr) -> OsString {
    let mut a = OsString::from(name);
    a.push(value);
    a
}

/// The arguments with every `@file` replaced by the file's lines: cargo
/// passes a command line that is too long for Windows that way.
fn expanded(args: impl Iterator<Item = OsString>) -> std::io::Result<Vec<OsString>> {
    let mut out = Vec::new();
    for a in args {
        match a.to_str().and_then(|a| a.strip_prefix('@')) {
            Some(file) => out.extend(std::fs::read_to_string(file)?.lines().map(OsString::from)),
            None => out.push(a),
        }
    }
    Ok(out)
}

/// Run the compiler, when cargo started this program as its rustc wrapper;
/// `None` in an ordinary run.
pub fn rustc_wrapper() -> Option<ExitCode> {
    let root = std::env::var_os(ROOT_VAR)?;
    let mut args = std::env::args_os().skip(1);
    let rustc = args.next()?;
    Some(compile(&rustc, args, root).unwrap_or_else(|e| {
        let rustc = Path::new(&rustc).display();
        let _ = writeln!(kiseki_term::stderr(), "cannot run {rustc}: {e}");
        ExitCode::FAILURE
    }))
}

fn compile(
    rustc: &OsStr,
    args: impl Iterator<Item = OsString>,
    root: OsString,
) -> std::io::Result<ExitCode> {
    let mut args = expanded(args)?;
    // Cargo names the target of firmware crates only.
    let host = !args.iter().any(|a| a == "--target");
    let mut remap = |mut from: OsString, to: &str| {
        from.push(to);
        args.push(joined("--remap-path-prefix=", &from));
    };
    remap(root, "=/kiseki");
    let cargo_home = std::env::var_os("CARGO_HOME")
        .or_else(|| std::env::home_dir().map(|h| h.join(".cargo").into_os_string()));
    if let Some(h) = cargo_home {
        remap(h, "=/cargo");
    }
    let mut cmd = Command::new(rustc);
    if host
        && let Some(bin) = std::env::var_os(LLVM_VAR).map(PathBuf::from)
        && let Some(dlltool) = std::env::var_os(DLLTOOL_VAR)
    {
        args.push(joined("-Cdlltool=", &dlltool));
        args.push("-Clinker=rust-lld".into());
        // The copy loads the libraries that lie beside the original.
        let path = std::env::var_os("PATH").unwrap_or_default();
        let dirs = std::env::split_paths(&path).chain([bin]);
        if let Ok(path) = std::env::join_paths(dirs) {
            cmd.env("PATH", path);
        }
    }
    // Each with its space and quotes; a quote or backslash inside may take
    // two (the `--check-cfg` of a crate with many features is mostly quotes).
    let escaped = |a: &OsString| {
        let bytes = a.as_encoded_bytes().iter();
        a.len() + bytes.filter(|b| matches!(b, b'"' | b'\\')).count()
    };
    let length: usize = args.iter().map(|a| escaped(a) + 3).sum();
    let mut file = None;
    if length > COMMAND_MAX {
        let mut text = String::new();
        for a in &args {
            let a = a.to_str().filter(|a| !a.contains('\n')).ok_or_else(|| {
                std::io::Error::other("an argument that cannot be written to a file")
            })?;
            text.push_str(a);
            text.push('\n');
        }
        let path = std::env::temp_dir().join(format!("ks-fw-rustc-{}.args", std::process::id()));
        std::fs::write(&path, text)?;
        cmd.arg(joined("@", path.as_os_str()));
        file = Some(path);
    } else {
        cmd.args(&args);
    }
    let status = cmd.status();
    if let Some(f) = file {
        let _ = std::fs::remove_file(f);
    }
    let status = status?;
    Ok(if status.success() {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(
            status
                .code()
                .and_then(|c| u8::try_from(c).ok())
                .unwrap_or(1),
        )
    })
}
