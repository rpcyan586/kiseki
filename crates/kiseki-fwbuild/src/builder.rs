// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Building for a printer that asks another machine: `remote-builder`,
//! `build --printer URL` and `build REQUEST.zip` ([`run_command`]), and what
//! they share with the other commands (the tree this `ks-fw` builds from,
//! its source id). All of `ks-fw` that runs on Windows is here and in what
//! it uses: nothing here may need `kiseki-flash`.

use crate::{args, bundle, daemon, listen, plan, printer, remote, run, saved, source};
use std::io::Write as _;
use std::path::{Path, PathBuf};

/// Run the command of `a` when it is one of this module's: whether it was.
pub fn run_command(a: &args::Args, cwd: &Path) -> Result<bool, String> {
    match &a.remote {
        Some(args::Remote::Build(zip)) => build_from_request(zip, a, cwd)?,
        Some(args::Remote::Printer { url, token }) => {
            build_for_printer(url, token.as_deref(), a.out.as_deref(), cwd)?;
        }
        Some(args::Remote::Builder { printer, poll_ms }) => {
            remote_builder(printer, std::time::Duration::from_millis(*poll_ms), cwd)?;
        }
        _ => return Ok(false),
    }
    Ok(true)
}

/// fw/ and configs/: beside the binary in a release package, else the
/// checkout this tool was built from. Returns the tree's root
/// (canonical) and the package root when it runs from one. A deploy tree
/// has no firmware source: refused there, also where the checkout exists.
pub fn tree() -> Result<(PathBuf, Option<PathBuf>), String> {
    if let Some(deploy) = kiseki_config::search::deploy_tree() {
        return Err(format!(
            "{}\nTo flash one of them: ks-fw flash --elf FILE. To build, use the checkout the deploy \
             was made from; saved images need a release package",
            only_images(&deploy)
        ));
    }
    let exe = std::env::current_exe().ok();
    let built_from = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let package = plan::package_root(exe.as_deref());
    let repo = package.clone().unwrap_or_else(|| built_from.clone());
    if !repo.join("fw").is_dir() {
        return Err(format!(
            "no fw/ and configs/ beside this binary ({}/..), and the checkout it was built in ({}) is not here; \
             run the ks-fw of an unpacked release package (symlink it, do not copy it)",
            exe.as_deref()
                .and_then(Path::parent)
                .unwrap_or(Path::new("."))
                .display(),
            built_from.display()
        ));
    }
    let repo = run::canonical(&repo).map_err(|e| format!("{}: {e}", repo.display()))?;
    Ok((repo, package))
}

/// What the `fw/` of the deploy tree `deploy` holds, for a message.
pub fn only_images(deploy: &Path) -> String {
    let dir = deploy.join("fw");
    let names = kiseki_config::search::elf_files(&dir)
        .iter()
        .filter_map(|p| p.file_name())
        .map(|n| n.to_string_lossy().into_owned())
        .collect::<Vec<_>>();
    format!(
        "The {}/ directory only contains prebuilt ELF files, not the firmware source: {}",
        dir.display(),
        if names.is_empty() {
            "none now".to_string()
        } else {
            names.join(", ")
        }
    )
}

/// The firmware source id of the tree at `repo` ([`source::compute`]).
pub fn source_id(repo: &Path) -> Result<String, String> {
    source::compute(repo)
        .map(|s| s.id)
        .map_err(|e| format!("the firmware source id cannot be computed: {e}"))
}

/// `source-id [--files]`: the id of the tree this tool builds from, and
/// with `files` one `<sha256> <path>` line per file.
pub fn print_source_id(files: bool) -> Result<(), String> {
    let (repo, _) = tree()?;
    let s = source::compute(&repo)
        .map_err(|e| format!("the firmware source id cannot be computed: {e}"))?;
    let mut out = kiseki_term::stdout();
    let _ = writeln!(out, "{}", s.id);
    if files {
        for f in &s.files {
            let _ = writeln!(out, "{} {}", f.sha256, f.path);
        }
    }
    Ok(())
}

/// The caller's build-shaping variables cargo does not get, said once.
pub fn warn_removed() {
    let removed = plan::shaping_removed(std::env::vars());
    if !removed.is_empty() {
        warn(&format!(
            "removed from cargo's environment (the build takes its flags from fw/.cargo/config.toml only): {}",
            removed.join(", ")
        ));
    }
}

/// `path` relative to `cwd` unless absolute.
pub fn absolute(cwd: &Path, path: &str) -> PathBuf {
    let p = PathBuf::from(path);
    if p.is_absolute() { p } else { cwd.join(p) }
}

/// The package's release, when this runs from a package with a readable
/// `RELEASE` (a warning otherwise).
pub fn package_release(repo: &Path, package: Option<&PathBuf>) -> Option<saved::Release> {
    package?;
    saved::release(repo).map_err(|e| warn(&e)).ok()
}

/// `remote-builder --printer HOST[:PORT]` (K-884): poll the printer's
/// `build --use-remote-builder` every `poll`, build each new session's
/// request as `build <request zip>` does, upload the images or report the
/// failure; until stopped. A refused connection is the quiet idle state.
fn remote_builder(printer: &str, poll: std::time::Duration, cwd: &Path) -> Result<(), String> {
    let p = daemon::Printer::parse_listener(printer, listen::DEFAULT_PORT)?;
    // A tree that cannot build fails now, not at the first request.
    let (repo, _) = tree()?;
    source_id(&repo)?;
    let clock = kiseki_time::Clock::real();
    let every = poll.as_secs_f64();
    let mut idle_said = false;
    let mut last_error: Option<String> = None;
    // The session served last, and its failure report while the printer
    // has not answered it: sent again at each poll, never rebuilt.
    let mut served: Option<(String, Option<String>)> = None;
    loop {
        match daemon::poll_request(&p) {
            Ok(None) => {
                drop_report(&p, &mut served);
                if !idle_said {
                    let _ = writeln!(
                        kiseki_term::stdout(),
                        "waiting for {p} to ask for a build (`ks-fw build --use-remote-builder` \
                         there; checking every {every} s, Ctrl-C stops)"
                    );
                    idle_said = true;
                }
                last_error = None;
            }
            Err(e) => {
                if last_error.as_deref() != Some(e.as_str()) {
                    warn(&format!("{e} (trying again every {every} s)"));
                    last_error = Some(e);
                }
                idle_said = false;
            }
            Ok(Some(f)) => match f.session {
                None => {
                    return Err(format!(
                        "{p} answered without a build session: it is a printer daemon's port, \
                         not `ks-fw build --use-remote-builder`; for one build of the daemon's \
                         request run `ks-fw build --printer {p}`"
                    ));
                }
                Some(sid) => {
                    if served.as_ref().is_none_or(|s| s.0 != sid) {
                        drop_report(&p, &mut served);
                        let failure = serve_session(&p, &sid, &f.zip, cwd);
                        served = Some((sid, failure));
                        idle_said = false;
                        last_error = None;
                    }
                    if let Some((sid, unsent)) = &mut served
                        && let Some(m) = unsent
                    {
                        match daemon::report_failure(&p, sid, m) {
                            Ok(taken) => {
                                if taken {
                                    let _ = writeln!(
                                        kiseki_term::stdout(),
                                        "reported the failure to {p}"
                                    );
                                } else {
                                    warn(&ended_unreported(&p));
                                }
                                *unsent = None;
                            }
                            Err(e) => {
                                if last_error.as_deref() != Some(e.as_str()) {
                                    warn(&format!(
                                        "the failure could not be reported: {e} (trying again \
                                         every {every} s)"
                                    ));
                                    last_error = Some(e);
                                }
                            }
                        }
                    }
                }
            },
        }
        clock.sleep(poll);
    }
}

fn ended_unreported(p: &daemon::Printer) -> String {
    format!(
        "{p} ended this session before the failure report reached it: check there how the \
         build ended (images may have been stored)"
    )
}

/// The printer is gone (or serves another session) with a failure report
/// still unsent.
fn drop_report(p: &daemon::Printer, served: &mut Option<(String, Option<String>)>) {
    if served.as_mut().and_then(|s| s.1.take()).is_some() {
        warn(&ended_unreported(p));
    }
}

/// One build session of [`remote_builder`]: built, then the images
/// uploaded; what happened is printed here. The message to report to the
/// printer when either failed.
fn serve_session(p: &daemon::Printer, session: &str, zip: &[u8], cwd: &Path) -> Option<String> {
    let mut o = kiseki_term::stdout();
    let label = format!("from {p}");
    let built = bundle::read_bytes(zip)
        .map_err(|e| format!("the request {label}: {e}"))
        .and_then(|z| {
            if z.kind == bundle::Kind::Request {
                build_request(&label, &z, cwd, "nothing was uploaded")
            } else {
                Err(format!(
                    "{p} answered with an images zip, not a build request"
                ))
            }
        });
    let failed = |m: String| {
        let _ = writeln!(kiseki_term::stderr(), "{}", kiseki_term::failure(&m));
        Some(m)
    };
    let built = match built {
        Ok(b) => b,
        Err(m) => return failed(format!("the build failed: {m}")),
    };
    let n = built.images;
    let _ = writeln!(
        o,
        "uploading {n} image{} ({} bytes) to {p}",
        if n == 1 { "" } else { "s" },
        built.zip.len()
    );
    match daemon::upload_images(p, None, &built.zip, Some(session)) {
        Ok(up) => {
            for l in &up.lines {
                let _ = writeln!(o, "{l}");
            }
            if up.refused > 0 {
                warn(&format!(
                    "{p}: {} of {} images refused",
                    up.refused, up.total
                ));
            } else if let Some(f) = up.failure {
                warn(&f);
            } else {
                let _ = writeln!(
                    o,
                    "done: {p} stored {n} image{}; `ks-fw flash` there uses them",
                    if n == 1 { "" } else { "s" }
                );
            }
            None
        }
        Err(e) => failed(format!("the upload failed: {e}")),
    }
}

/// `build <request zip> --out FILE` on a machine with Rust: the request
/// checked and every device planned before cargo runs, every device
/// built, then the images zip written (none when any device fails).
fn build_from_request(zip: &str, a: &args::Args, cwd: &Path) -> Result<(), String> {
    let path = absolute(cwd, zip);
    let z = bundle::read(&path)?;
    if z.kind == bundle::Kind::Images {
        return Err(format!(
            "{zip} is an images zip (built from a request): store it on the printer with \
             `ks-fw import {zip}`"
        ));
    }
    let built = build_request(zip, &z, cwd, "no images zip was written")?;
    let out = absolute(cwd, a.out.as_deref().unwrap_or("images.zip"));
    bundle::write_file(&out, &built.zip)?;
    let n = built.images;
    let _ = writeln!(
        kiseki_term::stdout(),
        "wrote {}: {n} image{}\nnext: copy it to the printer and run there\n  ks-fw import {}\nthen ks-fw flash uses them",
        out.display(),
        if n == 1 { "" } else { "s" },
        out.file_name().unwrap_or_default().to_string_lossy()
    );
    Ok(())
}

/// A request built: the images zip, its image count and the printer
/// config the request names.
struct Built {
    zip: Vec<u8>,
    images: usize,
    config: String,
}

/// The build of a request zip read as `z` (named `label` in messages):
/// one implementation for `build <request zip>` and `build --printer`.
/// The firmware source is compared and every device planned before cargo
/// runs; every device is built; a failure names the device and ends with
/// `nothing` (what was not done).
fn build_request(label: &str, z: &bundle::Zip, cwd: &Path, nothing: &str) -> Result<Built, String> {
    let req = bundle::Request::parse(z).map_err(|e| format!("{label}: {e}"))?;
    let (repo, package) = tree()?;
    let release = package_release(&repo, package.as_ref());
    let rel = remote::release_name(release.as_ref());
    let source = source_id(&repo)?;
    if req.source != source {
        return Err(format!(
            "{}\n{nothing}",
            remote::other_source(
                "the request is for",
                &req.source,
                &format!("{} on the printer", req.release),
                &source,
                &rel,
            )
        ));
    }
    let at = plan::Where {
        repo: repo.clone(),
        cwd: cwd.to_path_buf(),
        target_dir: Some(run::target_dir(&repo)?),
    };
    let plans = remote::plan_request(&req, &source, &rel, &at)?;
    warn_removed();
    let configs = run::cargo_configs_outside(&repo);
    if !configs.is_empty() {
        warn(&format!(
            "cargo also reads {} (outside the firmware source): profile or target settings there \
             change the images without changing their keys",
            configs
                .iter()
                .map(|c| c.display().to_string())
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }
    let mut o = kiseki_term::stdout();
    let _ = writeln!(
        o,
        "request {label}: {} device{} of {} (release {} on the printer)",
        plans.len(),
        if plans.len() == 1 { "" } else { "s" },
        req.config,
        req.release
    );
    for (d, why) in &req.skipped {
        let _ = writeln!(
            o,
            "{}: skipped on the printer: {why}",
            kiseki_term::bold(format!("device {d}"))
        );
    }
    let info = saved::info_lines(&repo, release.as_ref());
    let n = plans.len();
    let mut images = Vec::with_capacity(n);
    for (i, dp) in plans.iter().enumerate() {
        let _ = writeln!(
            o,
            "{}: board {}",
            kiseki_term::bold(format!("device {} ({} of {n})", dp.device, i + 1)),
            dp.plan.board_id
        );
        let failed = |e: String| {
            let mut m = printer::naming(&dp.device, e);
            m.push('\n');
            m.push_str(nothing);
            m
        };
        run::run(&dp.plan, &repo, None).map_err(failed)?;
        // Read right after its build: devices of one chip share cargo's
        // target file.
        images.push(remote::image_of(dp, &info).map_err(failed)?);
    }
    let zip = bundle::Images {
        source,
        release: rel,
        images,
    }
    .to_zip()?;
    Ok(Built {
        zip,
        images: n,
        config: req.config,
    })
}

/// `build --printer URL [--token T] [--out FILE]`: the daemon's
/// request fetched, built as `build <request zip>` builds it, the images
/// zip uploaded once (nothing when any device fails), the daemon's result
/// per image printed.
fn build_for_printer(
    url: &str,
    token: Option<&str>,
    out: Option<&str>,
    cwd: &Path,
) -> Result<(), String> {
    let p = daemon::Printer::parse(url)?;
    // `--token`, else KISEKI_TOKEN; a password is hashed, a token is not.
    let token = kiseki_api::credential_from_env(token);
    let mut o = kiseki_term::stdout();
    let _ = writeln!(o, "fetching the build request from {p}");
    let bytes = daemon::fetch_request(&p, token.as_deref())?;
    let label = format!("from {p}");
    let z = bundle::read_bytes(&bytes).map_err(|e| format!("the request {label}: {e}"))?;
    if z.kind != bundle::Kind::Request {
        return Err(format!(
            "{p} answered with an images zip, not a build request"
        ));
    }
    let built = build_request(&label, &z, cwd, "nothing was uploaded")?;
    if let Some(f) = out {
        let f = absolute(cwd, f);
        bundle::write_file(&f, &built.zip)?;
        let _ = writeln!(o, "wrote {}: a copy of the images zip", f.display());
    }
    let n = built.images;
    let _ = writeln!(
        o,
        "uploading {n} image{} ({} bytes) to {p}",
        if n == 1 { "" } else { "s" },
        built.zip.len()
    );
    let up = daemon::upload_images(&p, token.as_deref(), &built.zip, None)?;
    for l in &up.lines {
        let _ = writeln!(o, "{l}");
    }
    if up.refused > 0 {
        return Err(format!(
            "{p}: {} of {} images refused{}",
            up.refused,
            up.total,
            if up.refused < up.total {
                " (the others are stored)"
            } else {
                ""
            }
        ));
    }
    if let Some(f) = up.failure {
        return Err(f);
    }
    let _ = writeln!(
        o,
        "next, on the printer: ks-fw flash --config <the daemon's config, {}> uses them (no cargo)",
        built.config
    );
    Ok(())
}

/// A warning line on stderr.
pub fn warn(m: &str) {
    let _ = writeln!(kiseki_term::stderr(), "{}", kiseki_term::notice(m));
}
