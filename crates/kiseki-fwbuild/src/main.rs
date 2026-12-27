// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! `ks-fw` (`cargo fw`, alias of `run -q -p kiseki-fwbuild --`): see the crate docs.

// Output goes through kiseki-term or `write!` to a stream, never `print!`:
// the macros panic on a closed pipe or a hangup (docs/development.md,
// "CLI messages").
#![warn(clippy::print_stdout, clippy::print_stderr)]

#[cfg(unix)]
mod cli;
#[cfg(not(unix))]
#[path = "cli_builder.rs"]
mod cli;

use kiseki_fwbuild::args;
use std::process::ExitCode;

/// Print a failure: its first line red, the rest as it is, then what was
/// left alone (once, from the failure, instead of in every message), then
/// `Failed.` ([`kiseki_term`]; the streams are stderr's).
fn report(message: &kiseki_term::Message, nothing: Option<&str>) {
    use kiseki_term::Term as _;
    let mut t = kiseki_term::StdTerm::stderr();
    t.message(message);
    if let Some(line) = nothing {
        t.line(line);
    }
    t.line(&format!("\n{}", kiseki_term::failure("Failed.")));
}

/// What a failed run ends with: the exit code, the message and what was
/// left alone.
type Exit = (u8, Box<kiseki_term::Message>, Option<&'static str>);

fn main() -> ExitCode {
    // Started by cargo as its rustc wrapper, not by a user.
    #[cfg(windows)]
    if let Some(code) = kiseki_fwbuild::windows::rustc_wrapper() {
        return code;
    }
    let argv: Vec<String> = std::env::args().skip(1).collect();
    // No arguments: the help, exit 2. Help and version are clap's; any
    // other error is reported by `args::parse` below (exit 1).
    if argv.is_empty() {
        use clap::CommandFactory as _;
        let _ = args::Cli::command().print_help();
        return ExitCode::from(2);
    }
    if let Err(e) = args::cli(&argv) {
        use clap::error::ErrorKind as K;
        if matches!(e.kind(), K::DisplayHelp | K::DisplayVersion) {
            let _ = e.print();
            return ExitCode::from(u8::try_from(e.exit_code()).unwrap_or(2));
        }
    }
    match cli::go(&argv) {
        Ok(()) => ExitCode::SUCCESS,
        Err((code, e, nothing)) => {
            // A closed terminal (SIGHUP) must not turn the exit code into a
            // panic's 101: the write's error is ignored.
            report(&e, nothing);
            ExitCode::from(code)
        }
    }
}
