// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The `quad-gantry-level` node: levelling a gantry that hangs from four Z
//! motors, one per corner (`docs/config.md` "Quad gantry level"), and the
//! geometry of such a gantry ([`Gantry`]).

use crate::eddy_probe::{EddyProbeConfig, homed_approach_floor, range_entry};
use crate::probing::{
    GUARD_CLEARANCE, GUARD_LATENCY_S, GUARD_MARGIN, GuardNeed, GuardSpeeds, ProbingConfig,
};
use crate::ztilt::{LIFT_MARGIN, PROBE_DEPTH_MARGIN};
use crate::{AxisConfig, Drives, Errs, Origin, Role, StepperConfig};
use kiseki_kdl::kdl::KdlNode;
use kiseki_kdl::*;

const NAME: &str = "quad-gantry-level";
const CHILDREN: &str = "gantry-min, gantry-max, front-left, back-left, back-right, front-right, margin, point, tolerance, max-correction, retries, travel-height, max-depth";

/// The corners, in the order of every per-corner array here and in the
/// machine: round the gantry, so that neighbours in the list are
/// neighbours on it.
pub const CORNERS: [&str; 4] = ["front-left", "back-left", "back-right", "front-right"];

/// Largest `retries`.
pub const MAX_RETRIES: u32 = 50;
/// Largest `max-correction`, mm.
pub const MAX_CORRECTION: f64 = 10.0;

/// The most a probe error may grow at a corner. A rectangle of points half
/// as wide and deep as the gantry, wherever it sits, gives at most this.
const MAX_NOISE_GAIN: f64 = 9.0;

/// The largest `max-depth`, and its default where the probe's trigger
/// height covers it ([`covered_depth`]), mm.
const MAX_DEPTH: f64 = 20.0;
const DEFAULT_MAX_DEPTH: f64 = 5.0;
/// The least `max-depth`, mm.
const MIN_MAX_DEPTH: f64 = 1.0;

/// Switch probe: what a descent leaves between nozzle and bed, mm.
pub const DESCENT_CLEARANCE: f64 = 0.1;

/// Eddy probe: how much further a reading may be from the prediction, mm.
/// The two were read at different heights over the bed, and the
/// calibration does not hold equally well at both.
pub const EDDY_READING_ERROR: f64 = 0.1;

/// The rectangle whose corners the four Z motors carry. Each side rail is
/// a straight line between its two corners and the X beam a straight line
/// between the rails, so a height between the corners is bilinear in X and
/// Y. Four heights, one per corner in the order of [`CORNERS`], say it all.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gantry {
    /// Front-left corner, X and Y, mm.
    pub min: (f64, f64),
    /// Back-right corner, X and Y, mm.
    pub max: (f64, f64),
}

impl Gantry {
    /// How much of each corner's height the point `(x, y)` takes. They sum
    /// to 1, and inside the gantry none is negative.
    pub fn weights(&self, (x, y): (f64, f64)) -> [f64; 4] {
        let u = (x - self.min.0) / (self.max.0 - self.min.0);
        let v = (y - self.min.1) / (self.max.1 - self.min.1);
        [(1.0 - u) * (1.0 - v), (1.0 - u) * v, u * v, u * (1.0 - v)]
    }

    /// The height at a point, from the four corner heights.
    pub fn height(&self, corners: &[f64; 4], at: (f64, f64)) -> f64 {
        let w = self.weights(at);
        (0..4).map(|i| w[i] * corners[i]).sum()
    }

    /// The matrix from the heights at four points to the heights at the
    /// corners (`corner[i] = sum over j of m[i][j] * height[j]`). `None`
    /// when the points do not determine them.
    pub fn solver(&self, points: &[(f64, f64); 4]) -> Option<[[f64; 4]; 4]> {
        // Gauss-Jordan with row pivoting on `weights | identity`.
        let mut a = [[0.0f64; 8]; 4];
        for (j, row) in a.iter_mut().enumerate() {
            row[..4].copy_from_slice(&self.weights(points[j]));
            row[4 + j] = 1.0;
        }
        for c in 0..4 {
            let p = (c..4).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
            if a[p][c].is_nan() || a[p][c].abs() <= 1e-9 {
                return None;
            }
            a.swap(c, p);
            let pivot = a[c];
            for (i, row) in a.iter_mut().enumerate() {
                let f = if i == c {
                    1.0 - 1.0 / pivot[c]
                } else {
                    row[c] / pivot[c]
                };
                for (v, p) in row.iter_mut().zip(pivot) {
                    *v -= f * p;
                }
            }
        }
        let mut m = [[0.0; 4]; 4];
        for (r, row) in m.iter_mut().zip(&a) {
            r.copy_from_slice(&row[4..]);
        }
        Some(m)
    }

    /// The most the height anywhere in the box `lo`..`hi` can change when
    /// every corner moves by at most 1, whichever corner moves which way:
    /// 1 inside the gantry, more beyond its edges.
    pub fn reach(&self, lo: (f64, f64), hi: (f64, f64)) -> f64 {
        // The sum of the weights' sizes is convex in X and in Y: largest at
        // a corner of the box.
        [lo, (lo.0, hi.1), hi, (hi.0, lo.1)]
            .iter()
            .map(|&p| self.weights(p).iter().map(|w| w.abs()).sum::<f64>())
            .fold(1.0, f64::max)
    }
}

/// How far below the expected bed a switch probe that triggers `trigger`
/// above the bed may search, mm: with every corner's bed within this of the
/// expected one, both ways, the bed under the nozzle is never so much
/// higher than under the probe that the nozzle comes nearer than
/// [`DESCENT_CLEARANCE`] before the probe triggers. Infinite for a probe
/// at the nozzle.
pub fn covered_depth(gantry: &Gantry, offset: (f64, f64), trigger: f64) -> f64 {
    let share = offset.0.abs() / (gantry.max.0 - gantry.min.0)
        + offset.1.abs() / (gantry.max.1 - gantry.min.1);
    if share <= 0.0 {
        return f64::INFINITY;
    }
    (trigger - DESCENT_CLEARANCE) / (2.0 * share)
}

/// Rounded down to 0.01 mm, for a value to put in a config.
fn cm_down(v: f64) -> f64 {
    (v * 100.0 + 1e-6).floor() / 100.0
}

/// The settings `QUAD_GANTRY_LEVEL` can change for one run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LevelSettings {
    /// Done when the four probed heights agree within this, mm.
    pub tolerance: f64,
    /// Largest correction of a corner per round, mm.
    pub max_correction: f64,
    /// Most corrections of one run.
    pub retries: u32,
    /// Z of the first pass's travel, mm.
    pub travel_height: f64,
}

/// `quad-gantry-level`, checked.
#[derive(Clone, Debug)]
pub struct GantryLevelConfig {
    /// Where the motors carry the gantry.
    pub gantry: Gantry,
    /// Stepper index of each corner's motor, in the order of [`CORNERS`].
    pub motors: [usize; 4],
    /// Where the PROBE measures, one point per corner in the same order.
    pub points: [(f64, f64); 4],
    /// The points come from `bed-bounds` and `margin`, not from the config.
    pub default_points: bool,
    /// What a run may change.
    pub settings: LevelSettings,
    /// First pass: how far below the expected bed a probe may search, mm.
    pub max_depth: f64,
    /// How far below the expected bed the first pass really finds one, mm:
    /// `max_depth`, or less where an eddy probe's search stops above it.
    pub reached_depth: f64,
    /// Where the node is.
    pub origin: Origin,
}

/// `quad-gantry-level` as parsed.
#[derive(Clone, Debug)]
pub(crate) struct RawGantryLevel {
    min: (f64, f64),
    max: (f64, f64),
    motors: [String; 4],
    margin: f64,
    points: Vec<(f64, f64)>,
    settings: LevelSettings,
    /// `None`: not set.
    max_depth: Option<f64>,
    pub(crate) origin: Origin,
    spots: Spots,
}

/// Parse `quad-gantry-level { ... }`.
pub(crate) fn gantry_level(ctx: &mut Ctx<'_>, node: &KdlNode) -> Option<RawGantryLevel> {
    let (mut min, mut max) = (None, None);
    let mut motors: [Option<String>; 4] = Default::default();
    let mut points = Vec::new();
    let mut margin = 15.0;
    let mut max_depth = None;
    let mut s = LevelSettings {
        tolerance: 0.02,
        max_correction: 1.0,
        retries: 10,
        travel_height: 10.0,
    };
    let mut seen = Vec::new();
    let mut ok = true;
    for c in children(node) {
        let n = c.name().value();
        if n != "point" && !once(ctx, &mut seen, c) {
            ok = false;
            continue;
        }
        let r: Option<()> = (|| {
            match n {
                "gantry-min" => min = Some(crate::mesh::pair(ctx, c, "corner's")?),
                "gantry-max" => max = Some(crate::mesh::pair(ctx, c, "corner's")?),
                "point" => points.push(crate::mesh::pair(ctx, c, "probe's")?),
                "margin" => margin = ranged(ctx, c, 0.0, 200.0)?,
                "tolerance" => s.tolerance = ranged_nonzero(ctx, c, 0.0, 1.0)?,
                "max-correction" => s.max_correction = ranged_nonzero(ctx, c, 0.0, MAX_CORRECTION)?,
                "retries" => s.retries = crate::ztilt::int(ctx, c, 1, MAX_RETRIES)?,
                "travel-height" => s.travel_height = ranged_nonzero(ctx, c, 0.0, 100.0)?,
                "max-depth" => max_depth = Some(ranged(ctx, c, MIN_MAX_DEPTH, MAX_DEPTH)?),
                _ => {
                    let Some(i) = CORNERS.iter().position(|k| *k == n) else {
                        unknown_child(ctx, NAME, c, CHILDREN);
                        return None;
                    };
                    shape(ctx, c, 1, &[], false);
                    motors[i] = Some(str_arg(ctx, c, 0, "the Z stepper's name")?);
                }
            }
            Some(())
        })();
        ok &= r.is_some();
    }
    for name in ["gantry-min", "gantry-max"].iter().chain(&CORNERS) {
        if !seen.iter().any(|s| s == name) {
            missing(ctx, node, name);
            ok = false;
        }
    }
    let [Some(a), Some(b), Some(c), Some(d)] = motors else {
        return None;
    };
    let raw = RawGantryLevel {
        min: min?,
        max: max?,
        motors: [a, b, c, d],
        margin,
        points,
        settings: s,
        max_depth,
        origin: ctx.origin(node.span().offset()),
        spots: Spots::new(ctx, node),
    };
    ok.then_some(raw)
}

/// What [`resolve`] checks the node against.
pub(crate) struct Around<'a> {
    pub steppers: &'a [StepperConfig],
    pub axes: &'a [Option<AxisConfig>; 3],
    pub probing: &'a crate::probing::ProbingConfig,
    pub bed_bounds: Option<&'a crate::bed_bounds::BedBoundsConfig>,
    pub eddy: Option<&'a EddyProbeConfig>,
    pub kin_max_velocity: f64,
    /// The config has a `bed-bounds` node, valid or not.
    pub has_bed_bounds: bool,
    /// Where the config's `z-tilt` node is, if it has one.
    pub z_tilt: Option<&'a Origin>,
}

/// The rules of the settings that a run can change, for the config and for
/// `QUAD_GANTRY_LEVEL`'s parameters: each problem with the setting it is
/// about. `trigger` is the Z homing `position`, `top` Z's `position-max`,
/// `covered` the switch probe's [`covered_depth`] (infinite for an eddy
/// probe).
pub fn settings_problems(
    s: &LevelSettings,
    max_depth: f64,
    sample_tolerance: f64,
    trigger: f64,
    top: f64,
    covered: f64,
) -> Vec<(&'static str, String)> {
    let mut out = Vec::new();
    // Written so that NaN fails too.
    for (key, v, most) in [
        ("tolerance", s.tolerance, 1.0),
        ("max-correction", s.max_correction, MAX_CORRECTION),
        ("travel-height", s.travel_height, f64::INFINITY),
    ] {
        if !(v > 0.0 && v <= most && v.is_finite()) {
            out.push((key, format!("{key} {v} is not above 0 and at most {most}")));
        }
    }
    if !(1..=MAX_RETRIES).contains(&s.retries) {
        out.push((
            "retries",
            format!("retries {} is not 1 to {MAX_RETRIES}", s.retries),
        ));
    }
    if !out.is_empty() {
        return out;
    }
    if max_depth > covered + 1e-9 {
        let fits = cm_down(covered);
        out.push((
            "max-depth",
            if fits >= MIN_MAX_DEPTH {
                format!(
                    "max-depth {max_depth} is too much for a probe that triggers {trigger} mm above the bed: on a gantry that far out of level the bed under the nozzle can be so much higher than under the probe that the nozzle gets there first; set `max-depth` to at most {fits}, and level a gantry that is further out by hand"
                )
            } else {
                format!(
                    "a probe that triggers only {trigger} mm above the bed (the Z homing `position`), this far from the nozzle, lets the nozzle touch the bed first on a gantry {MIN_MAX_DEPTH} mm out of level: measure the trigger height and set `position` if you have not yet, or mount the probe so that it triggers higher or sits nearer to the nozzle"
                )
            },
        ));
    }
    if s.tolerance < sample_tolerance {
        out.push((
            "tolerance",
            format!(
                "tolerance {} is below the probing sample-tolerance {sample_tolerance}: the readings of a level gantry can differ by that much, so the run could never finish",
                s.tolerance
            ),
        ));
    }
    let clear = s.travel_height - trigger.max(0.0);
    if clear < max_depth + LIFT_MARGIN - 1e-9 {
        out.push((
            "travel-height",
            format!(
                "travel-height {} is only {clear} mm above the {}, less than max-depth {max_depth} plus {LIFT_MARGIN} mm: a bed as much too high at a corner as max-depth allows it to be too low could reach the nozzle or the probe during the first pass",
                s.travel_height,
                if trigger > 0.0 {
                    format!("probe's trigger position {trigger}")
                } else {
                    "bed".into()
                }
            ),
        ));
    }
    let total = f64::from(s.retries) * s.max_correction;
    if s.travel_height + total > top + 1e-9 {
        out.push((
            "travel-height",
            format!(
                "travel-height {} plus retries {} x max-correction {} is above position-max {top}: a corner could be driven past the top of the Z axis",
                s.travel_height, s.retries, s.max_correction
            ),
        ));
    }
    out
}

/// How far a reading may be from the prediction after a correction of
/// `step`: a quarter of it, for corners given a little wrong, plus the
/// noise of the two readings compared.
pub fn prediction_limit(step: f64, sample_tolerance: f64, eddy: bool) -> f64 {
    0.25 * step + 2.0 * sample_tolerance + if eddy { EDDY_READING_ERROR } else { 0.0 }
}

/// What the rules of an eddy probe are checked against.
#[derive(Clone, Copy, Debug)]
pub struct EddyAround<'a> {
    /// `gantry-min`, `gantry-max`.
    pub gantry: &'a Gantry,
    /// `probing`, with `scan-height`.
    pub probing: &'a ProbingConfig,
    /// Coil centre less nozzle, mm.
    pub offset: (f64, f64),
    /// The speeds of the guarded moves.
    pub speeds: GuardSpeeds,
    /// The highest calibrated height, mm.
    pub top: f64,
    /// `home-trigger-height`, mm.
    pub trigger: f64,
    /// What the trigger samples after the first add to a stop, s
    /// ([`EddyProbeConfig::extra_trigger_s`]).
    pub extra_stop_s: f64,
}

impl EddyAround<'_> {
    /// The coil's height at which the first pass's search ends, mm.
    pub fn entry(&self) -> f64 {
        range_entry(self.probing.height.z(), self.top)
    }

    /// The half-width of the reading window: how far a bed that follows
    /// the prediction may be from it after the largest correction, mm.
    pub fn depth(&self, s: &LevelSettings) -> f64 {
        prediction_limit(s.max_correction, self.probing.sample_tolerance, true)
    }

    /// The lowest Z of the first pass's search, mm: where a bed `max_depth`
    /// below the expected one comes into range, but never below the floor
    /// of a homed eddy approach. A coil that sees no bed ends there.
    pub fn floor(&self, max_depth: f64) -> f64 {
        (self.top - max_depth).max(homed_approach_floor(self.trigger))
    }

    /// The guard height of the first pass, mm, on every move. Nothing is
    /// known of the gantry yet, so the bed may rise from the coil to the
    /// nozzle, and over the stop path, as steeply as it does under the
    /// worst gantry that a run could level, or under one that rises from
    /// `travel-height` below the expected bed to `travel-height` above it.
    pub fn first_guard(&self, s: &LevelSettings) -> f64 {
        let total = 2.0 * self.steepest(s);
        let g = self.gantry;
        let slope = (total / (g.max.0 - g.min.0), total / (g.max.1 - g.min.1));
        let rise = self.offset.0.abs() * slope.0 + self.offset.1.abs() * slope.1;
        let stop = (self.speeds.travel * slope.0.hypot(slope.1)).max(self.speeds.descent)
            * (GUARD_LATENCY_S + self.extra_stop_s);
        let guard = &self.probing.guard;
        let descent = GuardNeed::z_descent(self.offset, self.speeds.descent);
        [
            GuardNeed::xy_travel(self.offset, self.speeds.travel),
            GuardNeed {
                drop: descent.drop + self.speeds.descent * self.extra_stop_s,
                ..descent
            },
        ]
        .iter()
        .map(|n| guard.slope_height(*n))
        .fold(rise + stop + GUARD_CLEARANCE, f64::max)
        .max(guard.distance(self.probing.height.z(), self.depth(s)))
    }

    /// How far out of level, per corner, the first pass's guard allows for.
    fn steepest(&self, s: &LevelSettings) -> f64 {
        (f64::from(s.retries) * s.max_correction).max(s.travel_height)
    }

    /// The rules of the settings a run can change that only an eddy probe
    /// has, as [`settings_problems`]. The reading window and the guard at
    /// `scan-height` ([`Self::depth`]) have the rules of every procedure.
    pub fn problems(
        &self,
        s: &LevelSettings,
        max_depth: f64,
    ) -> Vec<(&'static str, String, String)> {
        let mut out = Vec::new();
        let far = 2.0 * s.max_correction + LIFT_MARGIN + self.depth(s);
        if far > self.top + 1e-9 {
            out.push((
                "max-correction",
                format!(
                    "after a correction of max-correction {} the probe reads from up to {far:.2} mm above the bed (twice the correction, {LIFT_MARGIN} mm of clearance and what the bed may be off), beyond the {} mm it is calibrated for",
                    s.max_correction, self.top
                ),
                // `far` is 2.25 times the correction plus a constant.
                match cm_down((self.top + 2.25 * s.max_correction - far) / 2.25) {
                    m if m > 0.0 => format!(
                        "set `max-correction` to at most {m}, or raise `calibrate {{ height }}` and recalibrate"
                    ),
                    _ => "raise `calibrate { height }` and recalibrate".into(),
                },
            ));
        }
        let guard = self.first_guard(s);
        let budget = f64::from(s.retries) * s.max_correction;
        let (of, key) = if budget >= s.travel_height {
            (
                format!(
                    "a gantry that retries {} x max-correction {} = {budget} mm per corner can level",
                    s.retries, s.max_correction
                ),
                "retries",
            )
        } else {
            (
                format!(
                    "a gantry whose bed is as far off as travel-height {}",
                    s.travel_height
                ),
                "travel-height",
            )
        };
        let why = format!(
            "{of} may be so tilted that the coil, {:.1} mm from the nozzle, has to stop {guard:.2} mm above the bed to keep the nozzle off it",
            self.offset.0.hypot(self.offset.1)
        );
        let entry = self.entry();
        if guard > entry - GUARD_MARGIN + 1e-9 {
            out.push((
                key,
                format!(
                    "{why}, and the first pass reads the bed from {entry:.2} mm, less than {GUARD_MARGIN} mm above that"
                ),
                if key == "retries" {
                    "lower `retries` or `max-correction`, or raise `calibrate { height }` and recalibrate".into()
                } else {
                    "lower `travel-height`, or raise `calibrate { height }` and recalibrate".into()
                },
            ));
        } else if !self.probing.guard.off
            && guard > s.travel_height - max_depth - GUARD_MARGIN + 1e-9
        {
            out.push((
                "travel-height",
                format!(
                    "{why}; at travel-height {} that would stop the first pass over a bed max-depth {max_depth} above the expected one",
                    s.travel_height
                ),
                format!(
                    "raise `travel-height` to at least {}, or lower `max-depth`",
                    ((guard + max_depth + GUARD_MARGIN) * 100.0).ceil() / 100.0
                ),
            ));
        }
        out
    }
}

/// Check a parsed node against the rest of the config.
pub(crate) fn resolve(
    raw: Option<RawGantryLevel>,
    a: &Around<'_>,
    e: &mut Errs,
) -> Option<GantryLevelConfig> {
    let r = raw?;
    let (o, sp) = (&r.origin, &r.spots);
    let before = e.0.len();
    if let Some(t) = a.z_tilt {
        e.at(
            o,
            format!("{NAME}: the config has a `z-tilt` too, and both level the same Z motors"),
            Some(format!(
                "`quad-gantry-level` is for a gantry on four corners, `z-tilt` for a bed or gantry on lead screws. To keep `quad-gantry-level`, delete the `z-tilt` at {t}, or when that file is one you include, write `remove z-tilt` in your own"
            )),
        );
    }
    let motors = resolve_motors(&r, a.steppers, e);
    let gantry = Gantry {
        min: r.min,
        max: r.max,
    };
    let (w, d) = (r.max.0 - r.min.0, r.max.1 - r.min.1);
    let gantry_ok = w > 0.0 && d > 0.0;
    if !gantry_ok {
        e.at(
            sp.at(&["gantry-min", "gantry-max"]),
            format!(
                "{NAME}: gantry-min X{} Y{} must be below gantry-max X{} Y{} on both axes",
                r.min.0, r.min.1, r.max.0, r.max.1
            ),
            None,
        );
    }
    let z = a.axes[2].as_ref();
    let is_eddy = z.is_some_and(|z| z.eddy_probe.is_some());
    // An eddy endstop that names no working node has its own error.
    let eddy = a.eddy.filter(|_| is_eddy);
    // Without a `position` the config loads, so that the trigger height can
    // be measured; only the run is refused.
    let covered = match z.and_then(|z| Some((z, z.homing.as_ref()?))) {
        Some((z, h)) if !is_eddy && gantry_ok && h.position_set => {
            covered_depth(&gantry, z.probe_offset.unwrap_or((0.0, 0.0)), h.position)
        }
        _ => f64::INFINITY,
    };
    // Not set: what the probe's trigger height covers, up to 5 mm.
    let max_depth = r
        .max_depth
        .unwrap_or_else(|| DEFAULT_MAX_DEPTH.min(cm_down(covered)).max(MIN_MAX_DEPTH));
    let mut reached_depth = max_depth;
    if let Some(z) = z {
        let mut problems = Vec::new();
        let mut trigger = 0.0;
        if !is_eddy {
            crate::probing::check_switch(a.probing, z, NAME, o, e);
            trigger = z.homing.as_ref().map_or(0.0, |h| h.position);
        } else if !matches!(&z.homing, Some(h) if h.direction == crate::Direction::Min && h.xy.is_some())
        {
            e.at(
                o,
                format!("{NAME} needs Z homing toward the bed on the probe: `homing {{ direction \"min\"; xy-position X Y; ... }}` on axis Z"),
                None,
            );
        }
        if let Some(p) = eddy.filter(|_| gantry_ok) {
            let around = EddyAround {
                gantry: &gantry,
                probing: a.probing,
                offset: p.offset,
                speeds: GuardSpeeds::of(a.probing, z, a.kin_max_velocity),
                top: p.calibrate.height,
                trigger: p.trigger_height,
                extra_stop_s: p.extra_trigger_s(),
            };
            reached_depth = around.top - around.floor(max_depth);
            let d = around.depth(&r.settings);
            let name = format!(
                "{d:.2} mm (what the bed may be off after a correction of max-correction {})",
                r.settings.max_correction
            );
            let at = sp.at(&["max-correction"]);
            crate::probing::check_eddy_window(a.probing, around.top, (d, &name), NAME, at, e);
            crate::probing::check_guard(
                a.probing,
                p.offset,
                around.speeds,
                around.top,
                (d, &format!("the depth {d:.2}")),
                NAME,
                at,
                e,
            );
            problems = around
                .problems(&r.settings, max_depth)
                .into_iter()
                .map(|(k, m, help)| (k, m, Some(help)))
                .collect();
        }
        problems.extend(
            settings_problems(
                &r.settings,
                max_depth,
                a.probing.sample_tolerance,
                trigger,
                z.max,
                covered,
            )
            .into_iter()
            .map(|(k, m)| (k, m, None)),
        );
        for (key, m, help) in problems {
            let keys: &[&str] = match key {
                "travel-height" => &["travel-height", "max-depth", "retries", "max-correction"],
                "retries" => &["retries", "max-correction"],
                _ => &[key],
            };
            e.at(sp.at(keys), format!("{NAME}: {m}"), help);
        }
    }
    // The points need a gantry, a probe and both axes.
    let (Some(x), Some(y), Some(z), true, true) = (
        a.axes[0].as_ref(),
        a.axes[1].as_ref(),
        z,
        gantry_ok,
        is_eddy == eddy.is_some(),
    ) else {
        return None;
    };
    let off = match eddy {
        Some(p) => (p.offset, "the eddy probe's `offset`"),
        None => (z.probe_offset.unwrap_or((0.0, 0.0)), "probe-offset"),
    };
    let points = resolve_points(&r, &gantry, (x, y), off, a, e);
    if e.0.len() > before {
        return None;
    }
    Some(GantryLevelConfig {
        gantry,
        motors: motors?,
        points: points?,
        default_points: r.points.is_empty(),
        settings: r.settings,
        max_depth,
        reached_depth,
        origin: r.origin,
    })
}

/// The four corners' motors: exactly the Z motors, each once.
fn resolve_motors(
    r: &RawGantryLevel,
    steppers: &[StepperConfig],
    e: &mut Errs,
) -> Option<[usize; 4]> {
    let zs: Vec<&str> = steppers
        .iter()
        .filter(|s| s.drives == Drives::Axis(Role::Z))
        .map(|s| s.name.as_str())
        .collect();
    let names = zs
        .iter()
        .map(|n| format!("`{n}`"))
        .collect::<Vec<_>>()
        .join(", ");
    if zs.len() != 4 {
        e.at(
            &r.origin,
            format!(
                "{NAME} needs exactly four Z motors, one per corner of the gantry, each its own `stepper` in `kinematics` (`z \"z1\" \"z2\" \"z3\" \"z4\"`); this config has {}",
                zs.len()
            ),
            Some("with two or three Z motors use `z-tilt`".into()),
        );
        return None;
    }
    let mut out = [0; 4];
    let mut ok = true;
    for (i, name) in r.motors.iter().enumerate() {
        let corner = CORNERS[i];
        let at = r.spots.at(&[corner]);
        if let Some(j) = r.motors[..i].iter().position(|n| n == name) {
            e.at(
                at,
                format!(
                    "{NAME}: `{name}` is at both {} and {corner}: every corner has its own motor",
                    CORNERS[j]
                ),
                Some(format!("the Z motors are {names}")),
            );
            ok = false;
            continue;
        }
        match steppers.iter().position(|s| s.name == *name) {
            Some(k) if steppers[k].drives == Drives::Axis(Role::Z) => out[i] = k,
            Some(_) => {
                e.at(
                    at,
                    format!("{NAME}: {corner}: stepper `{name}` does not drive Z"),
                    Some(format!("the Z motors are {names}")),
                );
                ok = false;
            }
            None => {
                e.at(
                    at,
                    format!(
                        "{NAME}: {corner}: no stepper named `{name}`{}",
                        e.found(name, "stepper")
                    ),
                    Some(format!(
                        "{}the Z motors are {names}",
                        did_you_mean(name, zs.iter().copied())
                    )),
                );
                ok = false;
            }
        }
    }
    ok.then_some(out)
}

/// Where the probe measures: the config's own points, sorted to their
/// corners, or `margin` inside the corners of `bed-bounds`, as near as the
/// toolhead gets the probe.
fn resolve_points(
    r: &RawGantryLevel,
    gantry: &Gantry,
    (x, y): (&AxisConfig, &AxisConfig),
    (off, off_name): ((f64, f64), &str),
    a: &Around<'_>,
    e: &mut Errs,
) -> Option<[(f64, f64); 4]> {
    let at = r.spots.at(&["point"]);
    // Where the probe can be, per axis.
    let (lo, hi) = (
        (x.min + off.0, y.min + off.1),
        (x.max + off.0, y.max + off.1),
    );
    let own = !r.points.is_empty();
    let z_eddy = a.axes[2].as_ref().is_some_and(|z| z.eddy_probe.is_some());
    let points: [(f64, f64); 4] = if own {
        let Ok(p) = <[(f64, f64); 4]>::try_from(r.points.as_slice()) else {
            e.at(
                at,
                format!(
                    "{NAME}: {} `point`s; exactly four are needed, one near each corner of the gantry, or none (then they come from `bed-bounds` and `margin`)",
                    r.points.len()
                ),
                None,
            );
            return None;
        };
        let mut ok = true;
        for (px, py) in p {
            if !(lo.0..=hi.0).contains(&px) || !(lo.1..=hi.1).contains(&py) {
                e.at(
                    at,
                    format!(
                        "{NAME}: the probe cannot reach point X{px} Y{py}: with {off_name} x={} y={} it reaches X{}..{} Y{}..{}",
                        off.0, off.1, lo.0, hi.0, lo.1, hi.1
                    ),
                    Some("a `point` is where the probe measures, not where the nozzle is".into()),
                );
                ok = false;
            } else if a.bed_bounds.is_none()
                && z_eddy
                && !((x.min..=x.max).contains(&px) && (y.min..=y.max).contains(&py))
            {
                e.at(
                    at,
                    format!(
                        "{NAME}: at point X{px} Y{py} the eddy coil is outside the X/Y limits X{}..{} Y{}..{}, and without `bed-bounds` the bed cannot be taken to reach there",
                        x.min, x.max, y.min, y.max
                    ),
                    Some("add `bed-bounds`, or move the point".into()),
                );
                ok = false;
            } else if let Some(b) = a.bed_bounds
                && !((b.min.0..=b.max.0).contains(&px) && (b.min.1..=b.max.1).contains(&py))
            {
                e.at(
                    at,
                    format!(
                        "{NAME}: point X{px} Y{py} is outside `bed-bounds` X{}..{} Y{}..{}",
                        b.min.0, b.max.0, b.min.1, b.max.1
                    ),
                    None,
                );
                ok = false;
            }
        }
        if !ok {
            return None;
        }
        // One per quarter of the gantry, in the order of the corners.
        let mid = (
            (gantry.min.0 + gantry.max.0) / 2.0,
            (gantry.min.1 + gantry.max.1) / 2.0,
        );
        let mut slots = [None; 4];
        for q in p {
            let i = match (q.0 < mid.0, q.1 < mid.1) {
                (true, true) => 0,
                (true, false) => 1,
                (false, false) => 2,
                (false, true) => 3,
            };
            if slots[i].replace(q).is_some() {
                e.at(
                    at,
                    format!(
                        "{NAME}: two points are nearest the {} corner; each corner of the gantry needs its own",
                        CORNERS[i]
                    ),
                    None,
                );
                return None;
            }
        }
        let [Some(p0), Some(p1), Some(p2), Some(p3)] = slots else {
            return None;
        };
        [p0, p1, p2, p3]
    } else {
        let Some(b) = a.bed_bounds else {
            // One that is there but wrong has its own error.
            if !a.has_bed_bounds {
                e.at(
                    &r.origin,
                    format!("{NAME} needs `bed-bounds`, the printable area, to choose its probe points"),
                    Some("add `bed-bounds { min X Y; max X Y; }`, or give four `point X Y` lines here".into()),
                );
            }
            return None;
        };
        let near = |v: f64, lo: f64, hi: f64| v.max(lo).min(hi);
        let (x0, x1) = (
            near(b.min.0 + r.margin, lo.0, hi.0),
            near(b.max.0 - r.margin, lo.0, hi.0),
        );
        let (y0, y1) = (
            near(b.min.1 + r.margin, lo.1, hi.1),
            near(b.max.1 - r.margin, lo.1, hi.1),
        );
        [(x0, y0), (x0, y1), (x1, y1), (x1, y0)]
    };
    let at = if own {
        at
    } else {
        r.spots.at(&["margin", "gantry-min", "gantry-max"])
    };
    let source = if own {
        ""
    } else {
        " (from `bed-bounds`, `margin` and what the probe can reach)"
    };
    let [fl, bl, br, fr] = points;
    let mut ok = true;
    for (word, axis, span, size) in [
        (
            "width",
            "X",
            (br.0 - bl.0).min(fr.0 - fl.0),
            gantry.max.0 - gantry.min.0,
        ),
        (
            "depth",
            "Y",
            (bl.1 - fl.1).min(br.1 - fr.1),
            gantry.max.1 - gantry.min.1,
        ),
    ] {
        if span < size / 2.0 - 1e-9 {
            e.at(
                at,
                format!(
                    "{NAME}: the probe points{source} are only {span:.1} mm apart in {axis}, less than half the gantry's {word} of {size:.1} mm: an error of the probe would grow too much at the corners"
                ),
                Some("move the points further apart, and check `gantry-min` and `gantry-max`".into()),
            );
            ok = false;
        }
    }
    if ok {
        let gain = gantry.solver(&points).map_or(f64::INFINITY, |m| {
            m.iter()
                .map(|r| r.iter().map(|v| v.abs()).sum::<f64>())
                .fold(0.0, f64::max)
        });
        if gain > MAX_NOISE_GAIN + 1e-6 {
            e.at(
                at,
                format!(
                    "{NAME}: the four probe points{source} are too far from a rectangle to tell the heights of the gantry's corners apart"
                ),
                Some("put each point near its own corner".into()),
            );
            ok = false;
        }
    }
    ok.then_some(points)
}

impl GantryLevelConfig {
    /// The lines of `ks-printer check`.
    pub(crate) fn summary(&self, steppers: &[StepperConfig]) -> String {
        let s = &self.settings;
        let list = |f: &dyn Fn(usize) -> String| {
            (0..4)
                .map(|i| format!("{} {}", CORNERS[i], f(i)))
                .collect::<Vec<_>>()
                .join(", ")
        };
        format!(
            "{NAME}: gantry X{}..{} Y{}..{}, motors {}\n{NAME}: the probe measures at {} ({})\n{NAME}: tolerance {} mm, at most {} corrections of up to {} mm per corner, first pass at Z{} down to {} mm below the expected bed\n",
            self.gantry.min.0,
            self.gantry.max.0,
            self.gantry.min.1,
            self.gantry.max.1,
            list(&|i| steppers[self.motors[i]].name.clone()),
            list(&|i| format!("X{} Y{}", self.points[i].0, self.points[i].1)),
            if self.default_points {
                "from `bed-bounds`, `margin` and what the probe can reach"
            } else {
                "the config's `point`s"
            },
            s.tolerance,
            s.retries,
            s.max_correction,
            s.travel_height,
            cm_down(self.reached_depth),
        )
    }
}

/// How far below its expected height the probe searches before the depth
/// margin every descent adds ([`PROBE_DEPTH_MARGIN`]), so that the whole
/// search is `max-depth`.
pub fn first_pass_depth(max_depth: f64) -> f64 {
    max_depth - PROBE_DEPTH_MARGIN
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;

    const G: Gantry = Gantry {
        min: (-10.0, -20.0),
        max: (360.0, 380.0),
    };

    #[test]
    fn weights_pick_the_corners_in_order() {
        for (i, p) in [
            (-10.0, -20.0),
            (-10.0, 380.0),
            (360.0, 380.0),
            (360.0, -20.0),
        ]
        .into_iter()
        .enumerate()
        {
            let mut want = [0.0; 4];
            want[i] = 1.0;
            assert_eq!(G.weights(p), want);
        }
        assert!((G.height(&[1.0, 2.0, 3.0, 4.0], (175.0, 180.0)) - 2.5).abs() < 1e-12);
    }

    #[test]
    fn solver_recovers_tilt_and_twist() {
        let pts = [(30.0, 40.0), (25.0, 300.0), (320.0, 310.0), (300.0, 35.0)];
        let corners = [0.7, -1.3, 2.1, 0.4];
        let m = G.solver(&pts).unwrap();
        let h = pts.map(|p| G.height(&corners, p));
        for i in 0..4 {
            let c: f64 = (0..4).map(|j| m[i][j] * h[j]).sum();
            assert!((c - corners[i]).abs() < 1e-9, "{i}: {c}");
        }
        // Points on one axis-aligned hyperbola or on a line say nothing.
        assert!(
            G.solver(&[(0.0, 0.0), (1.0, 1.0), (2.0, 2.0), (2.0, 2.0)])
                .is_none()
        );
    }

    #[test]
    fn reach_is_one_inside_and_grows_outside() {
        assert!((G.reach((0.0, 0.0), (350.0, 350.0)) - 1.0).abs() < 1e-12);
        assert!((G.reach((-47.0, 0.0), (350.0, 350.0)) - 1.2).abs() < 1e-12);
    }
}
