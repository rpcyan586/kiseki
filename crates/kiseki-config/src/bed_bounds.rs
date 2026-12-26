// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! The `bed-bounds` node: the printer's printable area (`docs/config.md`,
//! "Bed bounds"). Not a motion limit.

use crate::{AxisConfig, Errs, Origin};
use kiseki_kdl::kdl::KdlNode;
use kiseki_kdl::*;

const CHILDREN: &str = "min, max";

/// The printable area, in nozzle coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct BedBoundsConfig {
    /// Front-left corner, X and Y, mm.
    pub min: (f64, f64),
    /// Back-right corner, X and Y, mm.
    pub max: (f64, f64),
    /// Where the node is defined.
    pub origin: Origin,
    /// Where `min` was written.
    pub min_origin: Origin,
    /// Where `max` was written.
    pub max_origin: Origin,
}

/// `bed-bounds` as parsed, before [`resolve`].
#[derive(Clone, Debug)]
pub(crate) struct RawBedBounds {
    bounds: BedBoundsConfig,
    /// The corner written last: where the order of the two is reported.
    last: Origin,
}

/// Parse `bed-bounds { ... }`.
pub(crate) fn bed_bounds(ctx: &mut Ctx<'_>, node: &KdlNode) -> Option<RawBedBounds> {
    let spots = Spots::new(ctx, node);
    let (mut min, mut max) = (None, None);
    let mut seen = Vec::new();
    let mut ok = true;
    for c in children(node) {
        if !once(ctx, &mut seen, c) {
            ok = false;
            continue;
        }
        let corner = match c.name().value() {
            "min" => &mut min,
            "max" => &mut max,
            _ => {
                unknown_child(ctx, "bed-bounds", c, CHILDREN);
                ok = false;
                continue;
            }
        };
        *corner = crate::mesh::pair(ctx, c, "corner's");
        ok &= corner.is_some();
    }
    for name in ["min", "max"] {
        if !seen.iter().any(|s| s == name) {
            missing(ctx, node, name);
            ok = false;
        }
    }
    let bounds = BedBoundsConfig {
        min: min?,
        max: max?,
        origin: ctx.origin(node.span().offset()),
        min_origin: spots.at(&["min"]).clone(),
        max_origin: spots.at(&["max"]).clone(),
    };
    ok.then(|| RawBedBounds {
        bounds,
        last: spots.at(&["min", "max"]).clone(),
    })
}

/// Check that `min` is below `max` and that both corners lie inside the X
/// and Y axis limits.
pub(crate) fn resolve(
    raw: Option<RawBedBounds>,
    axes: &[Option<AxisConfig>; 3],
    spots: &[Option<Spots>; 3],
    e: &mut Errs,
) -> Option<BedBoundsConfig> {
    let RawBedBounds { bounds: b, last } = raw?;
    let before = e.0.len();
    if !(b.min.0 < b.max.0 && b.min.1 < b.max.1) {
        e.at(
            &last,
            format!(
                "bed-bounds: min X{} Y{} must be below max X{} Y{} on both axes",
                b.min.0, b.min.1, b.max.0, b.max.1
            ),
            None,
        );
    }
    for (name, corner, at) in [("min", b.min, &b.min_origin), ("max", b.max, &b.max_origin)] {
        for (i, v) in [(0, corner.0), (1, corner.1)] {
            if let Some(a) = &axes[i]
                && !(a.min..=a.max).contains(&v)
            {
                // The limit may be the narrower value, in another file.
                let key = if v < a.min {
                    "position-min"
                } else {
                    "position-max"
                };
                let limit = spots[i].as_ref().map_or_else(String::new, |s| {
                    let o = s.at(&[key]);
                    format!(
                        "; {} `{key}` is set at {}:{}:{}",
                        a.axis,
                        o.file.display(),
                        o.line,
                        o.column
                    )
                });
                e.at(
                    at,
                    format!(
                        "bed-bounds: {name} {}{v} is outside the axis limits {}..{}",
                        a.axis,
                        a.min,
                        a.max
                    ),
                    Some(format!(
                        "give the area the nozzle can print on, inside `position-min` and `position-max`, or `remove bed-bounds`{limit}"
                    )),
                );
            }
        }
    }
    (e.0.len() == before).then_some(b)
}
