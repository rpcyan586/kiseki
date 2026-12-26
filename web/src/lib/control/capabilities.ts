// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

// What the printer can do (the `capabilities` object, from the loaded
// config's rules). A procedure counts as unavailable only when the daemon
// says so: an older daemon without the object, a missing field, or a config
// that does not load (`null`) all leave the control offered, as before; the
// daemon stays the authority and refuses what it cannot do.
import type { CapabilitiesObj, ConfigObj } from '../api/types';

export type CapabilityName = keyof CapabilitiesObj;

/** Why the procedure is unavailable (the daemon's reason text), or null
 *  when it is available or not known. */
export function capabilityWhy(caps: Partial<CapabilitiesObj> | null | undefined, name: CapabilityName): string | null {
  const c = caps?.[name];
  if (!c || c.available !== false) return null;
  return c.reason ?? 'The printer config does not allow it.';
}

export interface LevelZ {
  /** The console line "Level Z" sends. */
  line: 'Z_TILT_ADJUST' | 'QUAD_GANTRY_LEVEL';
  /** What it levels, in words. */
  levels: 'bed' | 'gantry';
  /** Why it is unavailable, or null (it can, or the daemon does not say). */
  why: string | null;
}

const TILT = { line: 'Z_TILT_ADJUST', levels: 'bed' } as const;
const GANTRY = { line: 'QUAD_GANTRY_LEVEL', levels: 'gantry' } as const;

/** What the one "Level Z" action runs: a config has `z-tilt` or
 *  `quad-gantry-level`, or neither. An older daemon without
 *  `quad_gantry_level` is judged by `z_tilt` alone. The same rule as
 *  `CapabilitiesObj::level_z` in `kiseki-api`. */
export function levelZ(caps: Partial<CapabilitiesObj> | null | undefined): LevelZ {
  if (caps?.quad_gantry_level?.available) return { ...GANTRY, why: null };
  const tilt = capabilityWhy(caps, 'z_tilt');
  const gantry = capabilityWhy(caps, 'quad_gantry_level');
  if (tilt === null || gantry === null || !tilt.startsWith('no `z-tilt`')) return { ...TILT, why: tilt };
  if (!gantry.startsWith('no `quad-gantry-level`')) return { ...GANTRY, why: gantry };
  return { ...TILT, why: 'no `z-tilt` or `quad-gantry-level` in the printer config' };
}

/** A console line that levels Z, with or without parameters. */
export const LEVEL_LINE = /^\s*(Z_TILT_ADJUST|QUAD_GANTRY_LEVEL)\b/i;

/** The progress events named `op` are a Z levelling's. */
export const isLevelOp = (op: string | null): boolean => op === 'z-tilt' || op === 'quad-gantry-level';

/** Why axis `a` cannot be homed (the config gives it no homing), or null
 *  (it can, or the daemon does not say). */
export function homingWhy(config: Pick<ConfigObj, 'axes'> | null | undefined, a: 'x' | 'y' | 'z'): string | null {
  return config?.axes?.[a]?.homing === null ? `${a.toUpperCase()} has no homing in the config` : null;
}
