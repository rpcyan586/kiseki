// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The commands of `ks-fw` where it does not flash (Windows): the ones that
//! build for a printer (`kiseki_fwbuild::builder`) and `source-id`.

use crate::Exit;
use kiseki_fwbuild::{args, builder, plan};

pub fn go(argv: &[String]) -> Result<(), Exit> {
    command(argv).map_err(|m| (1, Box::new(m.into()), None))
}

fn command(argv: &[String]) -> Result<(), String> {
    if let Ok(c) = args::cli(argv)
        && let args::Command::SourceId(s) = c.command
    {
        return builder::print_source_id(s.files);
    }
    let a = args::parse(argv)?;
    plan::check_env(std::env::vars())?;
    let cwd = std::env::current_dir().map_err(|e| format!("current directory: {e}"))?;
    if builder::run_command(&a, &cwd)? {
        return Ok(());
    }
    Err(
        "on this system ks-fw only builds firmware for a printer that asks for it:\n  \
         ks-fw remote-builder --printer <printer-host>\n  \
         ks-fw build --printer http://<printer-host>\n  \
         ks-fw build <request.zip> --out images.zip\n\
         Run every other command on the printer's computer"
            .into(),
    )
}
