// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Every command of `ks-fw` but the ones of `kiseki_fwbuild::builder`:
//! local builds, flashing, backups and the printer's side of a build on
//! another machine.

use crate::Exit;
use kiseki_fwbuild::builder::{
    absolute, only_images, package_release, print_source_id, run_command, source_id, tree, warn,
    warn_removed,
};
use kiseki_fwbuild::{args, bundle, flash, listen, plan, printer, remote, run, saved};
use std::collections::BTreeMap;
use std::io::Write as _;
use std::path::PathBuf;

/// Exit 1 for a build error; the flash step's own codes (1 failed after
/// touching the board, 2 refused before touching it, 3 left in a bootloader).
pub fn go(argv: &[String]) -> Result<(), Exit> {
    build(argv)?.map_or(Ok(()), |fp| {
        let mut env = kiseki_flash::SystemEnv::new(kiseki_time::Clock::real());
        let r = if fp.request.backup.is_some() {
            kiseki_flash::backup(&fp, &mut env)
        } else if fp.request.restore.is_some() {
            kiseki_flash::restore(&fp, &mut env)
        } else {
            kiseki_flash::flash(&fp, &mut env)
        };
        match r {
            Ok(line) => {
                let _ = writeln!(kiseki_term::stdout(), "{line}");
                Ok(())
            }
            Err(f) => Err((f.kind as u8, f.message, f.nothing)),
        }
    })
}

/// Parse, plan, print or build; the flash plan when `flash` or `debug-run` remains
/// to run.
fn build(argv: &[String]) -> Result<Option<kiseki_flash::FlashPlan>, Exit> {
    build_inner(argv).map_err(|e| match e {
        Stop::Build(m) => (1, Box::new(m.into()), None),
        Stop::Flash(f) => (f.kind as u8, f.message, f.nothing),
    })
}

enum Stop {
    Build(String),
    Flash(kiseki_flash::Failure),
}

impl From<String> for Stop {
    fn from(m: String) -> Self {
        Stop::Build(m)
    }
}

/// The root `backup` and `restore` find a board by id in: they build
/// nothing, so in a deploy tree it is [`nearest_root`]; else [`tree`]'s.
fn board_root(a: &args::Args, cwd: &std::path::Path) -> Result<PathBuf, String> {
    match kiseki_config::search::deploy_tree() {
        Some(_) => Ok(nearest_root(a, cwd)),
        None => tree().map(|(repo, _)| repo),
    }
}

fn build_inner(argv: &[String]) -> Result<Option<kiseki_flash::FlashPlan>, Stop> {
    if let Ok(c) = args::cli(argv)
        && let args::Command::SourceId(s) = c.command
    {
        return print_source_id(s.files).map(|()| None).map_err(Stop::from);
    }
    let mut a = args::parse(argv)?;
    plan::check_env(std::env::vars())?;
    let cwd = std::env::current_dir().map_err(|e| format!("current directory: {e}"))?;
    if let Some(args::Remote::Import { file, origin }) = &a.remote {
        return import_zip(file, origin.as_deref(), &cwd).map(|()| None);
    }
    if run_command(&a, &cwd)? {
        return Ok(None);
    }
    if let Some(note) = a.resolve_config(&|k| std::env::var(k).ok(), &|p| p.is_file())? {
        warn(&note);
    }
    if a.remote == Some(args::Remote::Request) {
        return write_request(&a, &cwd).map(|()| None);
    }
    if let Some(args::Remote::Listen { port }) = a.remote {
        return listen_for_builder(&a, &cwd, port).map(|()| None);
    }
    if let Some(out) = a.backup.clone() {
        return backup_plan(&a, &cwd, &out);
    }
    if let Some(file) = a.restore.clone() {
        return restore_plan(&a, &cwd, &file);
    }
    // `flash`: the automatic backup of a board that does not run Kiseki.
    let auto = flash::auto_backup(&a, &cwd, &data_dir(), remote::utc_now());
    if let Some(f) = a.flash.as_mut() {
        f.auto_backup = auto;
    }
    if let Some(elf) = &a.elf {
        return flash_only(&a, &cwd, Image::Given(elf));
    }
    // `flash` in a deploy tree, which cannot build: its own image of the
    // device. --out and --force-rebuild ask for a build: refused by `tree`.
    if let (Some(d), Some(_), None, false) = (
        kiseki_config::search::deploy_tree(),
        &a.flash,
        &a.out,
        a.force_rebuild,
    ) {
        return flash_only(&a, &cwd, Image::Deployed(&d));
    }
    let (repo, package) = tree()?;
    let out = a.out.as_ref().map(|d| {
        let d = PathBuf::from(d);
        if d.is_absolute() { d } else { cwd.join(d) }
    });
    // The package's release (`firmware-builds/<YYYYMMDD>-<id>/` in the data
    // directory, [`data_dir`]); a package without
    // a readable RELEASE builds as a checkout does, saving nothing.
    let release = match &package {
        Some(_) if !a.clippy && a.options_file.is_none() && (a.flash.is_some() || !a.print) => {
            match saved::release(&repo) {
                Ok(r) => Some(r),
                Err(e) => {
                    warn(&format!("{e}: built images are not saved"));
                    None
                }
            }
        }
        _ => None,
    };
    // The firmware source id of the saved images' keys; a package whose id
    // cannot be computed builds as a checkout does, saving nothing.
    let (release, source) = match release.map(|r| (source_id(&repo), r)) {
        Some((Ok(s), r)) => (Some(r), Some(s)),
        Some((Err(e), _)) => {
            warn(&format!("{e}: built images are not saved"));
            (None, None)
        }
        None => (None, None),
    };
    // `build`, `plan` and `clippy` of a printer config without --device:
    // every device (K-761).
    let probe_at = plan::Where {
        repo: repo.clone(),
        cwd: cwd.clone(),
        target_dir: None,
    };
    if plan::is_every_device(&a, &probe_at)? {
        return every_device(&a, probe_at, out.as_deref(), release.as_ref()).map(|()| None);
    }
    // `flash` of a printer config without --device: every device (K-735);
    // with exactly one to write, that one as with --device.
    // One that is flashed by hand keeps the run of every device, which
    // says so.
    if let Some((names, by_hand)) = flash_devices(&a, &probe_at)? {
        if names.len() > 1 || (by_hand && !names.is_empty()) {
            return flash_every(&a, probe_at, out.as_deref(), release.as_ref(), &names)
                .map(|()| None);
        }
        a.device = names.into_iter().next();
    }
    // A package's saved image of exactly this build: flashed as `--elf`
    // would flash it, no cargo (nothing of the key depends on the target
    // directory, so the plan is made without asking cargo for it).
    let mut save_to = None;
    if let (Some(f), Some(rel), Some(src)) = (&a.flash, &release, &source) {
        let probe = plan::plan(
            &a,
            &plan::Where {
                repo: repo.clone(),
                cwd: cwd.clone(),
                target_dir: None,
            },
        )?;
        let found = match a.force_rebuild {
            true => saved::Found::Nothing,
            false => saved::lookup(&data_dir(), rel, src, &probe),
        };
        // A miss where nothing can build: refused before anything is
        // touched, with how to build on another machine.
        if !matches!(found, saved::Found::Hit(_)) && !run::cargo_available() {
            let line = match a.force_rebuild {
                true => forced_line(&a),
                false => miss_line(&probe, rel, &found),
            };
            return Err(no_toolchain(&a, &[line]));
        }
        match found {
            saved::Found::Hit(path) => {
                let line = using_line(&path);
                if let (Some(dir), false) = (&out, a.print) {
                    for to in saved::copy_out(&path, dir, &probe.copy_name)? {
                        let _ = writeln!(kiseki_term::stdout(), "copy: {}", to.display());
                    }
                }
                let p = plan::into_prebuilt(probe, path);
                return flash_prebuilt(&a, f, p, "saved", &line);
            }
            saved::Found::Stale(path, why) => warn(&format!(
                "{} is not this build's image ({why}): rebuilding",
                saved::shown(&path)
            )),
            saved::Found::Nothing => {}
        }
        save_to = Some(saved::elf_path(&data_dir(), rel, &probe));
    }
    warn_removed();
    let at = plan::Where {
        repo: repo.clone(),
        cwd: cwd.clone(),
        target_dir: Some(run::target_dir(&repo)?),
    };
    let p = plan::plan(&a, &at)?;
    if let Some(f) = &a.options_file {
        let path = cwd.join(f);
        run::write_options_to(&p, &path)?;
        let _ = write!(kiseki_term::stdout(), "{}", p.describe_options_file(&path));
        return Ok(None);
    }
    let fp = match &a.flash {
        Some(f) => Some(flash::plan(&p, f).map_err(Stop::Flash)?),
        None => None,
    };
    if a.print {
        let _ = write!(kiseki_term::stdout(), "{}", p.describe());
        if let Some(to) = &save_to {
            let _ = writeln!(
                kiseki_term::stdout(),
                "saved:    {}: built and saved as {}",
                if a.force_rebuild {
                    "--force-rebuild".to_string()
                } else {
                    "none of this build".to_string()
                },
                saved::shown(to)
            );
        }
        if let Some(fp) = &fp {
            let _ = write!(kiseki_term::stdout(), "{}", fp.describe());
        }
        return Ok(None);
    }
    if fp.is_some() {
        let _ = writeln!(
            kiseki_term::stdout(),
            "{}",
            kiseki_term::banner("Firmware Tool")
        );
        let _ = writeln!(
            kiseki_term::stdout(),
            "image: {}",
            kiseki_term::bold(p.elf.display())
        );
        let _ = writeln!(
            kiseki_term::stdout(),
            "build hash: {}",
            kiseki_term::bold(format!("{:#018x}", p.build_hash))
        );
    }
    run::run(&p, &repo, out.as_deref())?;
    // Every image a package builds is saved (`build`, `flash`, `debug-run`); a
    // failed save leaves the build good: a warning, and the flash goes on.
    if let (Some(rel), Some(src)) = (&release, &source) {
        let info = saved::info_lines(&repo, Some(rel));
        match saved::save(&data_dir(), rel, src, &info, &p) {
            Ok(files) => {
                for f in files {
                    let _ = writeln!(kiseki_term::stdout(), "saved: {}", saved::shown(&f));
                }
            }
            Err(e) => warn(&format!("the image was not saved: {e}")),
        }
    }
    Ok(fp)
}

/// `backup`: the board's flash plan with the backup asked for (no image is
/// built: the plan only selects the board and its Katapult entry), printed
/// with `--dry-run`. A printer config without `--device` must have exactly
/// one device to read.
fn backup_plan(
    a: &args::Args,
    cwd: &std::path::Path,
    out: &str,
) -> Result<Option<kiseki_flash::FlashPlan>, Stop> {
    let repo = board_root(a, cwd)?;
    let at = plan::Where {
        repo,
        cwd: cwd.to_path_buf(),
        target_dir: None,
    };
    let mut a = a.clone();
    // `--out DIR/`: each device into DIR/<device>.bin.
    let dir = out.ends_with('/').then(|| cwd.join(out));
    if let Some((names, by_hand)) = flash_devices(&a, &at)? {
        match (names.as_slice(), &dir) {
            ([one], _) if !by_hand || dir.is_none() => a.device = Some(one.clone()),
            (_, Some(d)) => return backup_every(&a, at, d).map(|()| None),
            _ => {
                return Err(Stop::Build(format!(
                    "`backup --out NAME.bin` reads one board: give --device NAME, or --out DIR/ for every device of {} ({})",
                    a.input,
                    names.join(", ")
                )));
            }
        }
    }
    let p = plan::plan(&a, &at)?;
    let Some(f) = &a.flash else {
        return Err(Stop::Build("backup: no board selection".into()));
    };
    let out = match &dir {
        Some(d) => {
            // `--dry-run` creates nothing.
            if !a.print {
                std::fs::create_dir_all(d).map_err(|e| format!("{}: {e}", d.display()))?;
            }
            d.join(format!(
                "{}.bin",
                p.flash.device.as_deref().unwrap_or(&p.board_id)
            ))
        }
        None => cwd.join(out),
    };
    let mut r = flash::request(f);
    r.backup = Some(backup_spec(&a, out));
    let fp = kiseki_flash::plan(flash::target(&p), r).map_err(Stop::Flash)?;
    if a.print {
        let _ = write!(kiseki_term::stdout(), "{}", fp.describe());
        return Ok(None);
    }
    let _ = writeln!(
        kiseki_term::stdout(),
        "{}",
        kiseki_term::banner("Firmware Tool")
    );
    Ok(Some(fp))
}

/// A backup's spec for `out` (`NAME.bin`), taken now.
fn backup_spec(a: &args::Args, out: PathBuf) -> kiseki_flash::BackupSpec {
    let config = (!a.board_mode && !a.test_mode)
        .then(|| std::path::Path::new(&a.input).file_name())
        .flatten()
        .map(|n| n.to_string_lossy().into_owned());
    kiseki_flash::BackupSpec {
        out,
        taken: remote::utc_now(),
        tool: format!("ks-fw {}", env!("CARGO_PKG_VERSION")),
        config,
        overwrite_approved: Default::default(),
    }
}

/// The flash plans of every device of the config (no cargo), in the
/// config's order, with their names; the flags for one board refused.
fn plans_every(
    a: &args::Args,
    at: &plan::Where,
    what: &str,
) -> Result<Vec<(String, kiseki_flash::FlashPlan)>, Stop> {
    let Some(f) = &a.flash else {
        return Err(Stop::Build(format!("{what}: no board selection")));
    };
    let named = plan::one_board_flags(f);
    if !named.is_empty() {
        return Err(Stop::Build(format!(
            "`{what}` without --device covers every device of {}; {} {} for one board: give --device NAME",
            a.input,
            named.join(", "),
            if named.len() == 1 { "is" } else { "are" }
        )));
    }
    let mut v = Vec::new();
    for (d, p) in printer::plan_every(a, at)? {
        let Some(p) = p else {
            let why = d.skip.as_deref().unwrap_or_default();
            let _ = writeln!(
                kiseki_term::stdout(),
                "{}: skipped: {why}",
                kiseki_term::bold(format!("device {}", d.name))
            );
            continue;
        };
        let mut fp = flash::plan_every(&p, f).map_err(|mut e| {
            e.message = Box::new((*e.message).prefixed(&format!("device `{}`", d.name)));
            Stop::Flash(e)
        })?;
        fp.request.auto_backup = None;
        v.push((d.name, fp));
    }
    Ok(v)
}

/// The run of every device's backup or restore: `--dry-run` prints each
/// plan in the order of the run; otherwise `run` runs them.
fn every_run(
    a: &args::Args,
    fps: &[kiseki_flash::FlashPlan],
    (what, doing): (&str, &str),
    run: impl FnOnce(
        &[kiseki_flash::FlashPlan],
        &mut kiseki_flash::SystemEnv,
    ) -> Result<Vec<String>, kiseki_flash::Failure>,
) -> Result<(), Stop> {
    let order: Vec<String> = kiseki_flash::flash_order(fps)
        .into_iter()
        .map(|i| fps[i].name())
        .collect();
    if a.print {
        for &i in &kiseki_flash::flash_order(fps) {
            let _ = write!(kiseki_term::stdout(), "{}", fps[i].describe());
        }
        let _ = writeln!(
            kiseki_term::stdout(),
            "{doing} order: {} (CAN devices first, the board providing their CAN interface last); every device is \
             checked before the first is touched",
            order.join(", ")
        );
        return Ok(());
    }
    let _ = writeln!(
        kiseki_term::stdout(),
        "{}",
        kiseki_term::banner("Firmware Tool")
    );
    let mut env = kiseki_flash::SystemEnv::new(kiseki_time::Clock::real());
    let done = run(fps, &mut env).map_err(Stop::Flash)?;
    let _ = writeln!(
        kiseki_term::stdout(),
        "\n{what}: {} devices: {}",
        done.len(),
        order.join(", ")
    );
    Ok(())
}

/// `backup --config C --out DIR/` without `--device` (several devices):
/// each device into `DIR/<device>.bin` ([`kiseki_flash::backup_every`]).
fn backup_every(a: &args::Args, at: plan::Where, dir: &std::path::Path) -> Result<(), Stop> {
    let mut fps = Vec::new();
    for (name, mut fp) in plans_every(a, &at, "backup")? {
        fp.request.backup = Some(backup_spec(a, dir.join(format!("{name}.bin"))));
        fps.push(fp);
    }
    if !a.print {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    every_run(a, &fps, ("Backed up", "Backup"), |fps, env| {
        kiseki_flash::backup_every(fps, env)
    })
}

/// `restore --config C [DIR]` without a backup file: each device's pair
/// (`DIR/<device>.bin`, or without DIR its newest automatic backup in the
/// config's backup directory), all read and checked before anything is
/// touched; a device without one is skipped
/// ([`kiseki_flash::restore_every`]).
fn restore_every(
    a: &args::Args,
    at: plan::Where,
    src: Option<&std::path::Path>,
) -> Result<(), Stop> {
    let dir = match src {
        Some(d) => d.to_path_buf(),
        None => {
            let config = (!a.board_mode && !a.test_mode).then(|| std::path::Path::new(&a.input));
            let given = a.flash.as_ref().and_then(|f| f.backup_dir.as_deref());
            flash::backup_dir(given, config, &at.cwd, &data_dir())
        }
    };
    let mut fps = Vec::new();
    let mut skipped = Vec::new();
    for (name, mut fp) in plans_every(a, &at, "restore")? {
        if a.device.as_ref().is_some_and(|d| *d != name) {
            continue;
        }
        // Either half of a pair names it: a half pair is refused by `load`
        // (its partner missing), never skipped.
        let pair = match src {
            Some(_) => [
                dir.join(format!("{name}.bin")),
                dir.join(format!("{name}{}", kiseki_flash::backup::RECORD_SUFFIX)),
            ]
            .into_iter()
            .find(|p| std::fs::symlink_metadata(p).is_ok()),
            None => {
                let (p, passed) = flash::newest_backup(&dir, &name);
                for s in passed {
                    let _ = writeln!(
                        kiseki_term::stdout(),
                        "{}: not restored: {s}",
                        kiseki_term::bold(format!("device {name}"))
                    );
                }
                p
            }
        };
        let Some(pair) = pair else {
            skipped.push(name);
            continue;
        };
        let spec = kiseki_flash::restore::load(&pair).map_err(|mut e| {
            e.message = Box::new((*e.message).prefixed(&format!("device `{name}`")));
            Stop::Flash(e)
        })?;
        // A shared backup directory may hold another printer's backup of
        // a device of the same name.
        let ours = std::path::Path::new(&a.input)
            .file_name()
            .map(|n| n.to_string_lossy().into_owned());
        if let Some(c) = &spec.record.config
            && !a.board_mode
            && ours.as_deref() != Some(c.as_str())
        {
            let _ = writeln!(
                kiseki_term::stdout(),
                "{}: {} was taken with printer config {c}, this is {}",
                kiseki_term::bold(format!("device {name}")),
                spec.bin.display(),
                a.input
            );
        }
        fp.request.restore = Some(spec);
        fps.push(fp);
    }
    if fps.is_empty() {
        return Err(Stop::Build(format!(
            "no backup to restore in {}: {}",
            dir.display(),
            match src {
                Some(_) => "no <device>.bin there for any device",
                None =>
                    "no automatic backup <device>-<time>.bin there for any device (give the directory or file)",
            }
        )));
    }
    every_run(a, &fps, ("Restored", "Restore"), |fps, env| {
        kiseki_flash::restore_every(fps, &skipped, env)
    })
}

/// `restore FILE`: the backup pair read and checked, then the board's flash
/// plan with the restore asked for (no image is built), printed with
/// `--dry-run`. A printer config without `--device` must have exactly one
/// device. A directory, or no FILE: [`restore_every`].
fn restore_plan(
    a: &args::Args,
    cwd: &std::path::Path,
    file: &str,
) -> Result<Option<kiseki_flash::FlashPlan>, Stop> {
    let src = (!file.is_empty()).then(|| cwd.join(file));
    if src.as_ref().is_none_or(|s| s.is_dir()) {
        let repo = board_root(a, cwd)?;
        let at = plan::Where {
            repo,
            cwd: cwd.to_path_buf(),
            target_dir: None,
        };
        if a.board_mode || a.test_mode {
            return Err(Stop::Build(
                "`restore` of a directory or of the automatic backups takes a printer config (--config)".into(),
            ));
        }
        return restore_every(a, at, src.as_deref()).map(|()| None);
    }
    let spec = kiseki_flash::restore::load(&cwd.join(file)).map_err(Stop::Flash)?;
    let repo = board_root(a, cwd)?;
    let at = plan::Where {
        repo,
        cwd: cwd.to_path_buf(),
        target_dir: None,
    };
    let mut a = a.clone();
    if let Some((names, _)) = flash_devices(&a, &at)? {
        match names.as_slice() {
            [one] => a.device = Some(one.clone()),
            _ => {
                return Err(Stop::Build(format!(
                    "`restore {file}` writes one board: give --device NAME ({} has {})",
                    a.input,
                    names.join(", ")
                )));
            }
        }
    }
    let p = plan::plan(&a, &at)?;
    let Some(f) = &a.flash else {
        return Err(Stop::Build("restore: no board selection".into()));
    };
    let mut r = flash::request(f);
    r.auto_backup = None;
    r.restore = Some(spec);
    let fp = kiseki_flash::plan(flash::target(&p), r).map_err(Stop::Flash)?;
    if a.print {
        let _ = write!(kiseki_term::stdout(), "{}", fp.describe());
        return Ok(None);
    }
    let _ = writeln!(
        kiseki_term::stdout(),
        "{}",
        kiseki_term::banner("Firmware Tool")
    );
    Ok(Some(fp))
}

/// `build`, `plan` or `clippy` of a printer config without `--device`
/// (K-761): every device of the config in turn, in the config's order
/// ([`printer::plan_every`]: all planned first, skipped devices named). A
/// failed build (or save) stops the rest. `build` saves each image as `saved::save_in`
/// names it: in `out` when given (only there), else in the package's
/// release directory; with neither (a checkout) it is refused before
/// anything else.
fn every_device(
    a: &args::Args,
    probe: plan::Where,
    out: Option<&std::path::Path>,
    release: Option<&saved::Release>,
) -> Result<(), Stop> {
    let building = !a.print && !a.clippy;
    let dest = match building {
        true => Some(destination(a, &probe, out, release)?),
        false => None,
    };
    let source = match building {
        true => Some(source_id(&probe.repo)?),
        false => None,
    };
    warn_removed();
    let at = plan::Where {
        target_dir: Some(run::target_dir(&probe.repo)?),
        ..probe
    };
    let plans = printer::plan_every(a, &at)?;
    let shown = |f: &std::path::Path| match out {
        Some(_) => f.display().to_string(),
        None => saved::shown(f),
    };
    let n = plans.len();
    let mut done: Vec<&str> = Vec::new();
    let mut info: Option<Vec<String>> = None;
    for (i, (d, p)) in plans.iter().enumerate() {
        let head = format!("device {} ({} of {n})", d.name, i + 1);
        let Some(p) = p else {
            let why = d.skip.as_deref().unwrap_or_default();
            let _ = writeln!(
                kiseki_term::stdout(),
                "{}: skipped: {why}",
                kiseki_term::bold(&head)
            );
            continue;
        };
        let _ = writeln!(
            kiseki_term::stdout(),
            "{}: board {}",
            kiseki_term::bold(&head),
            p.board_id
        );
        if a.print {
            let _ = write!(kiseki_term::stdout(), "{}", p.describe());
            continue;
        }
        let failed = |e: String| -> Stop {
            let mut m = printer::naming(&d.name, e);
            if !done.is_empty() {
                m.push_str(&format!("\ndone before it: {}", done.join(", ")));
            }
            let rest: Vec<&str> = plans[i + 1..]
                .iter()
                .filter(|(_, p)| p.is_some())
                .map(|(d, _)| d.name.as_str())
                .collect();
            if !rest.is_empty() {
                m.push_str(&format!("\nnot built: {}", rest.join(", ")));
            }
            m.into()
        };
        run::run(p, &at.repo, None).map_err(failed)?;
        if let (Some(dir), Some(src)) = (&dest, &source) {
            let info = info.get_or_insert_with(|| saved::info_lines(&at.repo, release));
            for f in saved::save_in(dir, src, info, p).map_err(failed)? {
                let _ = writeln!(kiseki_term::stdout(), "saved: {}", shown(&f));
            }
        }
        done.push(&d.name);
    }
    if !a.print {
        let what = if a.clippy { "checked" } else { "built" };
        let _ = match &dest {
            Some(dir) => writeln!(
                kiseki_term::stdout(),
                "{what} {} of {n} devices ({}) into {}",
                done.len(),
                done.join(", "),
                dir.display()
            ),
            None => writeln!(
                kiseki_term::stdout(),
                "{what} {} of {n} devices ({})",
                done.len(),
                done.join(", ")
            ),
        };
    }
    Ok(())
}

/// Where `build` (K-761) and `flash` (K-735) without `--device` put every
/// device's image ([`saved::save_in`] names): `out` when given (only
/// there), else the package's release directory. A checkout without `out`
/// is refused before anything builds, after the config is loaded and
/// planned (no cargo needed), so a bad path or a config with nothing to
/// build is reported as that.
fn destination(
    a: &args::Args,
    probe: &plan::Where,
    out: Option<&std::path::Path>,
    release: Option<&saved::Release>,
) -> Result<PathBuf, Stop> {
    match (out, release) {
        (Some(d), _) => Ok(d.to_path_buf()),
        (None, Some(r)) => Ok(saved::dir(&data_dir(), r)),
        (None, None) => {
            printer::plan_every(a, probe)?;
            let (cmd, does, one) = match a.flash {
                Some(_) => ("flash", "builds and flashes", "to flash"),
                None => ("build", "builds", "to build"),
            };
            Err(format!(
                "`{cmd}` without --device {does} every device of {} and needs a directory for \
                 the images: give --out DIR (or --device NAME {one} one device as before)",
                a.input
            )
            .into())
        }
    }
}

/// `flash` of a printer config without `--device` (K-735): the devices it
/// writes (the config's, simulated ones and those flashed by hand left
/// out) and whether there is one of the latter, or `None` for any other
/// command.
fn flash_devices(a: &args::Args, at: &plan::Where) -> Result<Option<(Vec<String>, bool)>, Stop> {
    if !plan::is_flash_every(a, at)? {
        return Ok(None);
    }
    let devices = printer::every_device(a, at)?;
    let by_hand = devices.iter().any(|d| d.by_hand);
    let names = devices
        .into_iter()
        .filter(|d| d.skip.is_none())
        .map(|d| d.name)
        .collect();
    Ok(Some((names, by_hand)))
}

/// The end of a run of every device: those still to be flashed by hand.
fn not_flashed(plans: &[(printer::EveryDevice, Option<plan::Plan>)]) {
    for (d, _) in plans.iter().filter(|(d, _)| d.by_hand) {
        let why = d.skip.as_deref().unwrap_or_default();
        warn(&format!("{} was not flashed: {why}", d.name));
    }
}

/// The refusal of `flags` (each for one board) by `flash` without
/// `--device` of a config with several devices.
fn needs_device(a: &args::Args, names: &[String], flags: &[&str]) -> Stop {
    Stop::Build(format!(
        "`flash` without --device flashes every device of {} ({}); {} {} for one board: \
         give --device NAME",
        a.input,
        names.join(", "),
        flags.join(", "),
        if flags.len() == 1 { "is" } else { "are" }
    ))
}

/// `flash` of a printer config without `--device` and more than one device
/// to write (K-735), in three stages. Before anything builds: the flags
/// for one board refused, the destination resolved ([`destination`]),
/// every device planned with its flash plan (the refusals that need no
/// board). Then every image built (or a package's saved one taken) and
/// saved in the destination right after its build (cargo's target file is
/// shared between devices of one chip); a failure stops before any board is
/// touched. Then [`kiseki_flash::flash_every`] from the saved copies:
/// every device pre-checked, then each flashed in turn, CAN devices first,
/// stopping at the first failure. `--dry-run` prints every device's build
/// and flash plan in that order.
fn flash_every(
    a: &args::Args,
    probe: plan::Where,
    out: Option<&std::path::Path>,
    release: Option<&saved::Release>,
    names: &[String],
) -> Result<(), Stop> {
    let Some(f) = &a.flash else {
        return Err(Stop::Build("flash_every without flash".into()));
    };
    let named = plan::one_board_flags(f);
    if !named.is_empty() {
        return Err(needs_device(a, names, &named));
    }
    let dest = destination(a, &probe, out, release)?;
    let source = source_id(&probe.repo)?;
    // A package's saved image of exactly this build is used (not with
    // --out, whose images are always built, nor --force-rebuild).
    let reuse = match (out, release) {
        (None, Some(r)) if !a.force_rebuild => Some(r),
        _ => None,
    };
    // Planned first without cargo (nothing of a key depends on the target
    // directory): when every image is saved, cargo is never asked; a miss
    // without cargo is refused here, before anything is touched.
    let unplaced = printer::plan_every(a, &probe)?;
    // The saved images found, by stem: when every image is saved, these
    // are the ones flashed (a second lookup could miss, and the plans made
    // without cargo's target directory must never reach cargo).
    let mut hits: BTreeMap<String, PathBuf> = BTreeMap::new();
    let mut misses: Vec<String> = Vec::new();
    if let Some(r) = reuse {
        for p in unplaced.iter().filter_map(|(_, p)| p.as_ref()) {
            match saved::lookup(&data_dir(), r, &source, p) {
                saved::Found::Hit(path) => {
                    hits.insert(saved::file_stem(p), path);
                }
                found => misses.push(miss_line(p, r, &found)),
            }
        }
    } else if release.is_some() {
        misses.push(forced_line(a));
    }
    let all_saved = misses.is_empty() && reuse.is_some();
    let (at, plans) = if all_saved {
        (probe, unplaced)
    } else {
        if !run::cargo_available() && release.is_some() {
            return Err(no_toolchain(a, &misses));
        }
        warn_removed();
        let at = plan::Where {
            target_dir: Some(run::target_dir(&probe.repo)?),
            ..probe
        };
        let plans = printer::plan_every(a, &at)?;
        (at, plans)
    };
    say_skipped(&plans);
    let staged: Vec<(&str, &plan::Plan)> = plans
        .iter()
        .filter_map(|(d, p)| p.as_ref().map(|p| (d.name.as_str(), p)))
        .collect();
    // The refusals that need no board, for every device, before anything
    // builds.
    let fps = staged
        .iter()
        .map(|(name, p)| flash::plan_every(p, f).map_err(|e| named_failure(name, e)))
        .collect::<Result<Vec<_>, _>>()?;
    let order = kiseki_flash::flash_order(&fps);
    let n = staged.len();
    let saved_image = |p: &plan::Plan| {
        if all_saved {
            return hits.get(&saved::file_stem(p)).cloned().ok_or(None);
        }
        match reuse.map(|r| saved::lookup(&data_dir(), r, &source, p)) {
            Some(saved::Found::Hit(path)) => Ok(path),
            Some(saved::Found::Stale(path, why)) => Err(Some((path, why))),
            _ => Err(None),
        }
    };
    let head = |k: usize, name: &str, p: &plan::Plan| {
        let _ = writeln!(
            kiseki_term::stdout(),
            "{}: board {}",
            kiseki_term::bold(format!("device {name} ({} of {n})", k + 1)),
            p.board_id
        );
    };
    let order_names: Vec<&str> = order.iter().map(|&i| staged[i].0).collect();
    if a.print {
        for (k, &i) in order.iter().enumerate() {
            let (name, p) = staged[i];
            head(k, name, p);
            let fp = match saved_image(p) {
                Ok(path) => {
                    let _ = writeln!(kiseki_term::stdout(), "{}", using_line(&path));
                    let pp = plan::into_prebuilt(p.clone(), path);
                    let _ = write!(kiseki_term::stdout(), "{}", pp.describe_prebuilt("saved"));
                    flash::plan_every(&pp, f).map_err(|e| named_failure(name, e))?
                }
                Err(_) => {
                    let _ = write!(kiseki_term::stdout(), "{}", p.describe());
                    let _ = writeln!(
                        kiseki_term::stdout(),
                        "saved:    built and saved as {}, flashed from there",
                        dest.join(format!("{}.elf", saved::file_stem(p))).display()
                    );
                    fps[i].clone()
                }
            };
            let _ = write!(kiseki_term::stdout(), "{}", fp.describe());
        }
        let _ = writeln!(
            kiseki_term::stdout(),
            "flash order: {} (CAN devices first, the board providing their CAN interface last); every device is built, then \
             checked, before the first is written",
            order_names.join(", ")
        );
        not_flashed(&plans);
        return Ok(());
    }
    let _ = writeln!(
        kiseki_term::stdout(),
        "{}",
        kiseki_term::banner("Firmware Tool")
    );
    // Stage 1: every image, saved where it is flashed from.
    let mut ready: Vec<(&str, plan::Plan)> = Vec::with_capacity(n);
    let mut info: Option<Vec<String>> = None;
    for (k, (name, p)) in staged.iter().enumerate() {
        head(k, name, p);
        let failed = |e: String| -> Stop {
            let mut m = printer::naming(name, e);
            if k > 0 {
                let before: Vec<&str> = staged[..k].iter().map(|(n, _)| *n).collect();
                m.push_str(&format!("\nbuilt before it: {}", before.join(", ")));
            }
            if k + 1 < n {
                let rest: Vec<&str> = staged[k + 1..].iter().map(|(n, _)| *n).collect();
                m.push_str(&format!("\nnot built: {}", rest.join(", ")));
            }
            m.push_str("\nno device was flashed");
            m.into()
        };
        let elf = match saved_image(p) {
            Ok(path) => {
                let _ = writeln!(kiseki_term::stdout(), "{}", using_line(&path));
                path
            }
            Err(_) if all_saved => {
                // Not reachable (every stem was found above); never a cargo
                // build of a plan made without its target directory.
                return Err(failed("its saved image is gone: run flash again".into()));
            }
            Err(stale) => {
                if let Some((path, why)) = stale {
                    warn(&format!(
                        "{} is not this build's image ({why}): rebuilding",
                        saved::shown(&path)
                    ));
                }
                run::run(p, &at.repo, None).map_err(failed)?;
                let info = info.get_or_insert_with(|| saved::info_lines(&at.repo, release));
                let files = saved::save_in(&dest, &source, info, p).map_err(failed)?;
                for file in &files {
                    let shown = match out {
                        Some(_) => file.display().to_string(),
                        None => saved::shown(file),
                    };
                    let _ = writeln!(kiseki_term::stdout(), "saved: {shown}");
                }
                files
                    .into_iter()
                    .find(|f| f.extension().is_some_and(|e| e == "elf"))
                    .ok_or_else(|| failed("no ELF saved".into()))?
            }
        };
        ready.push((*name, plan::into_prebuilt((*p).clone(), elf)));
    }
    write_every(&ready, f, &plans, true)
}

/// The failure of the device `name` in a run of every device.
fn named_failure(name: &str, mut e: kiseki_flash::Failure) -> Stop {
    e.message = Box::new((*e.message).prefixed(&format!("device `{name}`")));
    Stop::Flash(e)
}

/// A line for each device a run of every device leaves out.
fn say_skipped(plans: &[(printer::EveryDevice, Option<plan::Plan>)]) {
    for (d, p) in plans {
        if p.is_none() {
            let why = d.skip.as_deref().unwrap_or_default();
            let _ = writeln!(
                kiseki_term::stdout(),
                "{}: skipped: {why}",
                kiseki_term::bold(format!("device {}", d.name))
            );
        }
    }
}

/// Stages 2 and 3 of `flash` without `--device`: every device of `ready`
/// (its name and prebuilt plan) checked, then each written. `saved`: this
/// run built or saved the images for these plans, so one with another build
/// hash was replaced since; a deploy's may be of an earlier config.
fn write_every(
    ready: &[(&str, plan::Plan)],
    f: &args::FlashArgs,
    plans: &[(printer::EveryDevice, Option<plan::Plan>)],
    saved: bool,
) -> Result<(), Stop> {
    let fps = ready
        .iter()
        .map(|(name, p)| {
            let mut fp = flash::plan_every(p, f).map_err(|e| named_failure(name, e))?;
            fp.request.staged = saved;
            Ok::<_, Stop>(fp)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let order: Vec<&str> = kiseki_flash::flash_order(&fps)
        .iter()
        .map(|&i| ready[i].0)
        .collect();
    let mut env = kiseki_flash::SystemEnv::new(kiseki_time::Clock::real());
    let done = kiseki_flash::flash_every(&fps, &mut env).map_err(Stop::Flash)?;
    let _ = writeln!(
        kiseki_term::stdout(),
        "\nFlashed {} device{}: {}",
        done.len(),
        if done.len() == 1 { "" } else { "s" },
        order.join(", ")
    );
    not_flashed(plans);
    Ok(())
}

/// Why a device has no saved image to flash: the line of the refusal a
/// printer without cargo gives.
fn miss_line(p: &plan::Plan, rel: &saved::Release, found: &saved::Found) -> String {
    let device = p.flash.device.as_deref().unwrap_or("main");
    match found {
        saved::Found::Stale(path, why) => format!(
            "no saved image of this build (device {device}, build hash {:#018x}): {} was made \
             for another config or options ({why})",
            p.build_hash,
            saved::shown(path)
        ),
        _ => format!(
            "no saved image of this build (device {device}, build hash {:#018x}) in {}/",
            p.build_hash,
            saved::dir(&data_dir(), rel).display()
        ),
    }
}

/// Why `flash` builds although an image may be saved: `--force-rebuild`,
/// or (every device) `--out DIR`.
fn forced_line(a: &args::Args) -> String {
    let flag = if a.force_rebuild {
        "--force-rebuild"
    } else {
        "--out DIR"
    };
    format!(
        "`flash` with {flag} always builds (saved images are not used): leave it out to flash saved images"
    )
}

/// The refusal of `flash` on a miss where no cargo can build: what is
/// missing and how to build it on another machine.
fn no_toolchain(a: &args::Args, misses: &[String]) -> Stop {
    Stop::Build(format!(
        "{}\nand there is no Rust toolchain here (no cargo) to build {}. Build on another machine:\n  \
         ks-fw build-request --config {} --out req.zip\n  \
         then on a machine with Rust and the same release: ks-fw build req.zip --out images.zip\n  \
         and here: ks-fw import images.zip, then flash again",
        misses.join("\n"),
        if misses.len() == 1 { "it" } else { "them" },
        a.input
    ))
}

/// The data directory saved images live in ([`kiseki_config::data_dir`]:
/// `$KISEKI_DATA`, else `$XDG_DATA_HOME/kiseki`, else
/// `~/.local/share/kiseki`).
fn data_dir() -> PathBuf {
    kiseki_config::data_dir()
}

/// A request zip made ([`make_request`]).
struct RequestMade {
    bytes: Vec<u8>,
    devices: usize,
    config: String,
    source: String,
    release: String,
}

/// Every device of the printer config planned (no cargo), one line each,
/// and the request zip of them: `build-request` and `build
/// --use-remote-builder`.
fn make_request(a: &args::Args, cwd: &std::path::Path) -> Result<RequestMade, Stop> {
    let (repo, package) = tree()?;
    let release = package_release(&repo, package.as_ref());
    let source = source_id(&repo)?;
    let at = plan::Where {
        repo: repo.clone(),
        cwd: cwd.to_path_buf(),
        target_dir: None,
    };
    let plans: Vec<(String, Result<plan::Plan, String>)> = match &a.device {
        Some(d) => vec![(d.clone(), Ok(plan::plan(a, &at)?))],
        None => printer::plan_every(a, &at)?
            .into_iter()
            .map(|(d, p)| (d.name, p.ok_or_else(|| d.skip.unwrap_or_default())))
            .collect(),
    };
    let config = std::path::Path::new(&a.input)
        .file_name()
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned();
    let rel = remote::release_name(release.as_ref());
    let req = remote::make_request(&plans, &source, &rel, &config)?;
    let bytes = req.to_zip()?;
    let mut o = kiseki_term::stdout();
    let n = plans.len();
    for (i, (name, p)) in plans.iter().enumerate() {
        let head = kiseki_term::bold(format!("device {name} ({} of {n})", i + 1));
        let _ = match p {
            Ok(p) => writeln!(
                o,
                "{head}: board {}, build hash {:#018x}",
                p.board_id, p.build_hash
            ),
            Err(why) => writeln!(o, "{head}: skipped: {why}"),
        };
    }
    Ok(RequestMade {
        bytes,
        devices: req.devices.len(),
        config,
        source,
        release: rel,
    })
}

/// `build-request`: every device of the printer config planned (no
/// cargo), the request zip written to `--out`.
fn write_request(a: &args::Args, cwd: &std::path::Path) -> Result<(), Stop> {
    let made = make_request(a, cwd)?;
    let out = absolute(cwd, a.out.as_deref().unwrap_or("request.zip"));
    bundle::write_file(&out, &made.bytes)?;
    let shown = out.display();
    let _ = writeln!(
        kiseki_term::stdout(),
        "wrote {shown}: {} device{} of {}, firmware source {} (release {})\n\
         next: copy it to a machine with Rust and a ks-fw of the same release, run there\n  \
         ks-fw build {} --out images.zip\n\
         then copy images.zip back here and run\n  ks-fw import images.zip",
        made.devices,
        if made.devices == 1 { "" } else { "s" },
        made.config,
        &made.source[..12],
        made.release,
        out.file_name().unwrap_or_default().to_string_lossy()
    );
    Ok(())
}

/// `build --use-remote-builder [--listen-port N]` (K-884): the request made as
/// `build-request` makes it, served on 0.0.0.0:`port` ([`listen`]) until
/// a builder's images are imported (as `import` stores them, the
/// builder's address as their origin) or it reports a failed build.
fn listen_for_builder(a: &args::Args, cwd: &std::path::Path, port: u16) -> Result<(), Stop> {
    let (repo, package) = tree()?;
    if package.is_none() {
        return Err(format!(
            "--use-remote-builder stores the images for a release package's `flash`; this \
             ks-fw runs from a checkout ({}), which keeps no saved images: build here with \
             `cargo fw build`",
            repo.display()
        )
        .into());
    }
    let rel = saved::release(&repo)?;
    let made = make_request(a, cwd)?;
    let dir = saved::dir(&data_dir(), &rel);
    let (source, rel_id, into) = (made.source.clone(), rel.id.clone(), dir.clone());
    let import =
        move |bytes: &[u8], origin: &str| import_bytes(&into, &source, &rel_id, bytes, origin);
    let l = listen::Listener::start(
        &format!("0.0.0.0:{port}"),
        made.bytes,
        listen::new_session(),
        kiseki_api::MAX_FIRMWARE_UPLOAD,
        Box::new(import),
    )
    .map_err(|e| {
        let hint = if e.kind() == std::io::ErrorKind::AddrInUse {
            " (another `ks-fw build --use-remote-builder` or a program on that port? --listen-port N \
             takes another)"
        } else {
            ""
        };
        format!("cannot listen on 0.0.0.0:{port}: {e}{hint}")
    })?;
    let port = l.addr().port();
    let names = this_machine();
    let mut o = kiseki_term::stdout();
    let shown: Vec<String> = if names.is_empty() {
        vec![format!("0.0.0.0:{port}")]
    } else {
        names.iter().map(|n| format!("{n}:{port}")).collect()
    };
    let host = names.first().map_or("THIS-HOST", String::as_str);
    let target = if port == listen::DEFAULT_PORT {
        host.to_string()
    } else {
        format!("{host}:{port}")
    };
    let _ = writeln!(
        o,
        "request: {} device{} of {}, firmware source {} (release {})",
        made.devices,
        if made.devices == 1 { "" } else { "s" },
        made.config,
        &made.source[..12],
        made.release
    );
    let _ = writeln!(
        o,
        "Waiting for remote builder on {}...\n\
         on a machine with Rust and a ks-fw of the same release run\n  \
         ks-fw remote-builder --printer {target}\n\
         (no authentication: anyone on this network can fetch the request and send images; \
         Ctrl-C stops waiting)",
        shown.join(", ")
    );
    loop {
        let Some(event) = l.next() else {
            return Err("the listener stopped".to_string().into());
        };
        match event {
            listen::Event::Fetched(p) => {
                let _ = writeln!(o, "remote builder {} fetched the build request", p.ip());
            }
            listen::Event::Uploading(p, n) => {
                let _ = writeln!(
                    o,
                    "remote builder {} is uploading the images ({n} bytes)",
                    p.ip()
                );
            }
            listen::Event::Refused(_, m) => warn(&m),
            listen::Event::Imported(p, imp) => {
                for st in &imp.stored {
                    let _ = writeln!(o, "stored: {st}");
                }
                for r in &imp.refused {
                    let _ = writeln!(o, "refused: {}: {}", r.stem, r.reason);
                }
                let total = imp.stored.len() + imp.refused.len();
                if !imp.refused.is_empty() {
                    return Err(format!(
                        "{} of {total} images from remote builder {} refused{}",
                        imp.refused.len(),
                        p.ip(),
                        if imp.stored.is_empty() {
                            ""
                        } else {
                            " (the others are stored)"
                        }
                    )
                    .into());
                }
                let _ = writeln!(
                    o,
                    "stored {total} images from remote builder {} in {}/: `ks-fw flash --config {}` \
                     uses them (no cargo)",
                    p.ip(),
                    dir.display(),
                    a.input
                );
                return Ok(());
            }
            listen::Event::ZipRefused(p, why) => {
                return Err(format!(
                    "the images zip from remote builder {} was refused: {why}; nothing was stored",
                    p.ip()
                )
                .into());
            }
            listen::Event::ImportPanicked(p, why) => {
                return Err(format!(
                    "the import of the images from remote builder {} failed: {why}; some may be \
                     stored",
                    p.ip()
                )
                .into());
            }
            listen::Event::Failed(p, m) => {
                let mut text = format!("remote builder {} could not build the request:", p.ip());
                for l in m.trim_end().lines() {
                    text.push_str("\n  ");
                    text.push_str(l);
                }
                return Err(text.into());
            }
        }
    }
}

/// This machine's names for the waiting line: the address of the route
/// to the LAN (no packet is sent: a UDP socket is only connected to a
/// documentation address) and the host name.
fn this_machine() -> Vec<String> {
    let mut v = Vec::new();
    if let Ok(u) = std::net::UdpSocket::bind("0.0.0.0:0")
        && u.connect("192.0.2.1:9").is_ok()
        && let Ok(a) = u.local_addr()
        && !a.ip().is_unspecified()
        && !a.ip().is_loopback()
    {
        v.push(a.ip().to_string());
    }
    if let Ok(h) = std::fs::read_to_string("/proc/sys/kernel/hostname") {
        let h = h.trim();
        if !h.is_empty()
            && h != "localhost"
            && h.bytes()
                .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b'_'))
        {
            v.push(h.to_string());
        }
    }
    v
}

/// The import of an images zip's bytes, as `import` stores them, for the
/// listener: the per-image result in the daemon's answer shape, or why the
/// zip was refused whole.
fn import_bytes(
    dir: &std::path::Path,
    source: &str,
    release: &str,
    bytes: &[u8],
    origin: &str,
) -> Result<kiseki_api::FirmwareImport, String> {
    let z = bundle::read_bytes(bytes)?;
    if z.kind == bundle::Kind::Request {
        return Err("it is a build request, not an images zip".into());
    }
    let images = bundle::Images::parse(&z)?;
    let extra = vec![
        format!("imported {}", remote::utc_now()),
        format!("origin {origin}"),
    ];
    let mut stored = Vec::new();
    let mut refused = Vec::new();
    for o in remote::import(dir, source, release, &images, &extra) {
        match o {
            remote::Outcome::Stored(s) => stored.push(s),
            remote::Outcome::Refused(stem, reason) => {
                refused.push(kiseki_api::FirmwareRefused { stem, reason });
            }
        }
    }
    let tool = match refused.len() {
        0 => kiseki_api::ToolRun {
            exit: Some(0),
            stderr: String::new(),
        },
        n => kiseki_api::ToolRun {
            exit: Some(1),
            stderr: format!("{n} of {} images refused\n", n + stored.len()),
        },
    };
    Ok(kiseki_api::FirmwareImport {
        stored,
        refused,
        tool,
    })
}

/// `import <images zip>`: every image checked and stored under
/// `$KISEKI_DATA/firmware-builds/<release>/`; one line per image; a refusal fails the
/// run (the images that checked out are stored).
fn import_zip(file: &str, origin: Option<&str>, cwd: &std::path::Path) -> Result<(), Stop> {
    let path = absolute(cwd, file);
    let z = bundle::read(&path)?;
    if z.kind == bundle::Kind::Request {
        return Err(format!(
            "{file} is a build request: build it on a machine with Rust (`ks-fw build {file} \
             --out images.zip`) and import the images zip that makes"
        )
        .into());
    }
    let images = bundle::Images::parse(&z).map_err(|e| format!("{file}: {e}"))?;
    let (repo, package) = tree()?;
    if package.is_none() {
        return Err(format!(
            "import stores images for a release package's `flash`; this ks-fw \
             runs from a checkout ({}), which keeps no saved images",
            repo.display()
        )
        .into());
    }
    let rel = saved::release(&repo)?;
    let source = source_id(&repo)?;
    let mut extra = vec![format!("imported {}", remote::utc_now())];
    if let Some(o) = origin {
        extra.push(format!("origin {o}"));
    }
    let outcomes = remote::import(
        &saved::dir(&data_dir(), &rel),
        &source,
        &rel.id,
        &images,
        &extra,
    );
    let mut o = kiseki_term::stdout();
    for r in &outcomes {
        let _ = writeln!(o, "{r}");
    }
    let refused = outcomes
        .iter()
        .filter(|r| matches!(r, remote::Outcome::Refused(..)))
        .count();
    if refused > 0 {
        return Err(format!(
            "{refused} of {} images refused{}",
            outcomes.len(),
            if refused < outcomes.len() {
                " (the others are stored)"
            } else {
                ""
            }
        )
        .into());
    }
    let _ = writeln!(
        o,
        "stored {} images in {}/: `ks-fw flash` uses them when they are its config's",
        outcomes.len(),
        saved::dir(&data_dir(), &rel).display()
    );
    Ok(())
}

/// `using saved image firmware-builds/...`, with what its key says of the build.
fn using_line(path: &std::path::Path) -> String {
    match saved::built_with(path) {
        Some(w) => format!("using saved image {} ({w})", saved::shown(path)),
        None => format!("using saved image {}", saved::shown(path)),
    }
}

/// The image [`flash_only`] writes.
#[derive(Clone, Copy)]
enum Image<'a> {
    /// `--elf FILE`.
    Given(&'a str),
    /// The device's image in the `fw/` of this deploy tree, once the user
    /// agrees to it ([`deployed_image`]).
    Deployed(&'a std::path::Path),
}

/// A refusal before anything is touched (exit 2).
fn refused(m: String) -> Stop {
    Stop::Flash(kiseki_flash::Failure {
        kind: kiseki_flash::ExitKind::Refused,
        message: Box::new(m.into()),
        nothing: Some(kiseki_flash::NOTHING_TOUCHED),
    })
}

/// That the deploy tree `deploy` has no image of `device`.
fn no_image(deploy: &std::path::Path, device: &str) -> String {
    match kiseki_config::search::deployed_name(deploy, device) {
        Some(n) => format!("None of them is named for device {device} ({n})"),
        None => format!(
            "device {device}: the deploy names no printer config, so no file is known to be its image"
        ),
    }
}

/// `flash` without `--device` in the deploy tree `deploy`: every device's
/// image found by name as [`deployed_image`] finds one (one missing stops
/// the run), every image's identity checked, the pairs shown and asked about
/// once, then the devices checked and flashed as [`flash_every`] does.
fn flash_every_deployed(
    a: &args::Args,
    at: &plan::Where,
    deploy: &std::path::Path,
    names: &[String],
) -> Result<(), Stop> {
    use std::io::IsTerminal as _;
    let Some(f) = &a.flash else {
        return Err(Stop::Build("flash_every_deployed without flash".into()));
    };
    let named = plan::one_board_flags(f);
    if !named.is_empty() {
        return Err(needs_device(a, names, &named));
    }
    let plans = printer::plan_every(a, at)?;
    say_skipped(&plans);
    let mut ready: Vec<(&str, plan::Plan)> = Vec::new();
    let mut problems = Vec::new();
    for (d, p) in &plans {
        let Some(p) = p else { continue };
        match kiseki_config::search::deployed_image(deploy, &d.name) {
            Some(elf) => ready.push((&d.name, plan::into_prebuilt(p.clone(), elf))),
            None => problems.push(no_image(deploy, &d.name)),
        }
    }
    if !problems.is_empty() {
        return Err(refused(format!(
            "{}\n{}\nFlash one device at a time: --device NAME --elf FILE",
            only_images(deploy),
            problems.join("\n")
        )));
    }
    if !a.print {
        let _ = writeln!(
            kiseki_term::stdout(),
            "{}",
            kiseki_term::banner("Firmware Tool")
        );
    }
    let _ = writeln!(
        kiseki_term::stdout(),
        "The images of the devices to flash, in {}/:",
        deploy.join("fw").display()
    );
    for (name, p) in &ready {
        let file = p.elf.file_name().unwrap_or_default().to_string_lossy();
        let _ = writeln!(kiseki_term::stdout(), "  {name}: {file}");
    }
    // Every image against its device, before the question.
    let mut lines = Vec::new();
    for (name, p) in &ready {
        let line = flash::check_elf(p, f, a.print).map_err(|e| named_failure(name, e))?;
        if !a.print {
            let _ = write!(
                kiseki_term::stdout(),
                "{}: {line}",
                kiseki_term::bold(format!("device {name}"))
            );
        }
        lines.push(kiseki_term::plain(&line));
    }
    if !a.print {
        if !std::io::stdin().is_terminal() {
            return Err(refused(
                "There is no terminal to ask whether to use them: flash one device at a time with --device NAME --elf FILE"
                    .into(),
            ));
        }
        if !kiseki_term::StdTerm::stdout().prompt("Use these?") {
            return Err(refused(
                "No images chosen: use --device NAME --elf FILE to flash others".into(),
            ));
        }
        return write_every(&ready, f, &plans, false);
    }
    let fps = ready
        .iter()
        .map(|(name, p)| flash::plan_every(p, f).map_err(|e| named_failure(name, e)))
        .collect::<Result<Vec<_>, _>>()?;
    let order = kiseki_flash::flash_order(&fps);
    for (k, &i) in order.iter().enumerate() {
        let (name, p) = &ready[i];
        let _ = write!(
            kiseki_term::stdout(),
            "device {name} ({} of {}): board {}\n{}{}{}",
            k + 1,
            ready.len(),
            p.board_id,
            p.describe_prebuilt("deployed"),
            lines[i],
            fps[i].describe()
        );
    }
    let order: Vec<&str> = order.iter().map(|&i| ready[i].0).collect();
    let _ = writeln!(
        kiseki_term::stdout(),
        "flash order: {} (CAN devices first, the board providing their CAN interface last); every device is \
         checked before the first is written",
        order.join(", ")
    );
    not_flashed(&plans);
    Ok(())
}

/// The image of the board of `p` in the deploy tree `deploy`
/// ([`kiseki_config::search::deployed_image`]), its identity checked. On a
/// terminal the user is asked (whatever `--yes` says: it answers for the
/// board, not for the choice of an image); a dry run, which touches nothing,
/// takes it; otherwise it is only named.
fn deployed_image(
    a: &args::Args,
    f: &args::FlashArgs,
    p: &plan::Plan,
    deploy: &std::path::Path,
) -> Result<PathBuf, Stop> {
    use std::io::IsTerminal as _;
    // The images are named for the devices of a printer config.
    let device = p.flash.device.as_deref();
    let Some(device) = device.filter(|_| !a.board_mode && !a.test_mode) else {
        return Err(refused(format!(
            "{}\nThey are named for a printer config's devices, not for a board: use --elf FILE",
            only_images(deploy)
        )));
    };
    let Some(elf) = kiseki_config::search::deployed_image(deploy, device) else {
        return Err(refused(format!(
            "{}\n{}: use --elf FILE",
            only_images(deploy),
            no_image(deploy, device)
        )));
    };
    let name = elf.file_name().unwrap_or_default().to_string_lossy();
    let line = format!("There is a file with a name matching device {device}: {name}.");
    if a.print {
        let _ = writeln!(
            kiseki_term::stdout(),
            "{line} The flash asks before it uses it; without a terminal it needs --elf {}",
            elf.display()
        );
        return Ok(elf);
    }
    if !std::io::stdin().is_terminal() {
        return Err(refused(format!(
            "{}\n{line} There is no terminal to ask whether to use it: give --elf {}",
            only_images(deploy),
            elf.display()
        )));
    }
    // What it is, before the question: an image that would be refused is
    // not offered, and a note (another config's) is read first.
    let identity = flash::check_elf(&plan::into_prebuilt(p.clone(), elf.clone()), f, false)
        .map_err(Stop::Flash)?;
    let _ = write!(kiseki_term::stdout(), "{identity}");
    if kiseki_term::StdTerm::stdout().prompt(&format!("{line} Use it?")) {
        Ok(elf)
    } else {
        Err(refused(
            "No image chosen: use --elf FILE to flash another".into(),
        ))
    }
}

/// The root a run that builds nothing finds a board by id in: the nearest
/// `configs/boards` above the input, then above the caller's directory, then
/// the deploy tree this tool is in.
fn nearest_root(a: &args::Args, cwd: &std::path::Path) -> PathBuf {
    let input = cwd.join(&a.input);
    let input_dir = input.parent().map(PathBuf::from).unwrap_or_default();
    let root = plan::find_root(&[&input_dir, cwd])
        .or_else(kiseki_config::search::deploy_tree)
        .unwrap_or_else(|| cwd.to_path_buf());
    std::fs::canonicalize(&root).unwrap_or(root)
}

/// `flash` (or `debug-run`) of a prebuilt image: no checkout, no cargo. Boards
/// resolve against [`nearest_root`]; the ELF's identity is checked before the
/// flash plan is made.
fn flash_only(
    a: &args::Args,
    cwd: &std::path::Path,
    image: Image<'_>,
) -> Result<Option<kiseki_flash::FlashPlan>, Stop> {
    let abs = |s: &str| {
        let p = PathBuf::from(s);
        if p.is_absolute() { p } else { cwd.join(p) }
    };
    let at = plan::Where {
        repo: nearest_root(a, cwd),
        cwd: cwd.to_path_buf(),
        target_dir: None,
    };
    // A printer config without --device: one image, so the config's one
    // device to write (K-735).
    let mut one = a.clone();
    if let Some((names, by_hand)) = flash_devices(a, &at)? {
        if names.len() > 1 || (by_hand && !names.is_empty()) {
            return match image {
                Image::Given(_) => Err(needs_device(a, &names, &["--elf"])),
                Image::Deployed(d) => flash_every_deployed(a, &at, d, &names).map(|()| None),
            };
        }
        one.device = names.into_iter().next();
    }
    let a = &one;
    let Some(f) = &a.flash else {
        return Err(Stop::Build("--elf needs flash or debug-run".into()));
    };
    let p = plan::plan(a, &at)?;
    let elf = match image {
        Image::Given(f) => abs(f),
        Image::Deployed(d) => deployed_image(a, f, &p, d)?,
    };
    let p = plan::into_prebuilt(p, elf);
    flash_prebuilt(a, f, p, "--elf", "")
}

/// Flash the prebuilt image of `p` (`--elf`, or a saved image: `how`,
/// with `line` said first): its identity is checked against the plan
/// before the flash plan is made; `--dry-run` prints both.
fn flash_prebuilt(
    a: &args::Args,
    f: &args::FlashArgs,
    p: plan::Plan,
    how: &str,
    line: &str,
) -> Result<Option<kiseki_flash::FlashPlan>, Stop> {
    if !line.is_empty() {
        let _ = writeln!(kiseki_term::stdout(), "{line}");
    }
    if !a.print {
        let _ = writeln!(
            kiseki_term::stdout(),
            "{}",
            kiseki_term::banner("Firmware Tool")
        );
        let _ = writeln!(
            kiseki_term::stdout(),
            "image: {}",
            kiseki_term::bold(p.elf.display())
        );
    }
    // `--print` is plain whatever the stream is (scripts parse it).
    let identity =
        flash::check_elf(&p, f, a.print).map(|l| if a.print { kiseki_term::plain(&l) } else { l });
    if a.print {
        let _ = write!(kiseki_term::stdout(), "{}", p.describe_prebuilt(how));
    }
    let line = identity.map_err(Stop::Flash)?;
    let fp = flash::plan(&p, f).map_err(Stop::Flash)?;
    if a.print {
        let _ = write!(kiseki_term::stdout(), "{line}");
        let _ = write!(kiseki_term::stdout(), "{}", fp.describe());
        return Ok(None);
    }
    let _ = write!(kiseki_term::stdout(), "{line}");
    Ok(Some(fp))
}
