// core/types — shared cross-module value types that would otherwise create import cycles.
//
// KinematicsCtx is vehicle-level data (PLAN.md C5), NOT geometry — geometry stays free of
// vehicle params. Both the geometry consumers and core/spec import it from here. It is
// assembled in ONE place in the UI (SpecContext) to retire the prototype's two-place desync.

import type { Mm } from "./units.ts";

export interface KinematicsCtx {
  /** half-track = track / 2, for the corner being modelled */
  hT: Mm;
  wheelbase: Mm;
  /** full track of the corner being modelled (front or rear) */
  track: Mm;
  /** CoG height above ground */
  cogH: Mm;
  /** front brake bias as a fraction 0..1 (anti-dive consumes this) */
  brakeBiasF: number;
}
