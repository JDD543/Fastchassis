// core/spec — THE CENTRE (§21): the shared TargetSpec + MassSchedule, and the pure derivations
// every solver/checker consumes. depends_on: [] of any solver/checker (PLAN C1). Owns target
// GOALS only, never achieved values (C7). Does NOT import geometry or metrics (C1/C2).
//
// Units discipline (review HIGH): masses are kg, positions mm, but every WEIGHT crosses the
// boundary as branded N (= mass·g) and inertias convert mm→m once. Vehicle frame: x measured
// REARWARD from the front-axle line (0..wheelbase), y lateral from centreline, z above ground.

import { GRAVITY, kgM2, newtons, type KgM2, type N } from "./units.ts";

export type TargetClass = "DERIVED" | "PREFERENCE" | "CONSTRAINT";
export interface Band {
  min?: number;
  max?: number;
}
export interface Target {
  value: number;
  cls: TargetClass;
  band?: Band;
  source?: string;
}

export type Bound = "fixed" | "moveable" | "derived";
export interface MassItem {
  name: string;
  massKg: number;
  /** mm rearward from the front-axle line */
  x: number;
  /** mm lateral from centreline (+ right) */
  y: number;
  /** mm above ground */
  z: number;
  bound: Bound;
  /** 0 = fully unsprung (wheel/upright/hub/rotor), 1 = fully sprung; arms/spring ~0.5 */
  sprungFraction: number;
}
export interface StackUpSegment {
  name: string;
  lengthMm: number;
}

export interface TargetSpec {
  totalMass: Target; // kg
  frontPct: Target; // %
  cgHeight: Target; // mm
  wheelbase: Target; // mm
  trackFront: Target; // mm
  trackRear: Target; // mm
  rideFreqFront: Target; // Hz
  rideFreqRear: Target; // Hz
  rollGradient: Target; // deg/g
  tlltdFront: Target; // %
  pitchGradientBrake: Target; // deg/g
  pitchGradientAccel: Target; // deg/g
  antiDive: Target; // %
  antiSquat: Target; // %
  dampingZetaBump: Target;
  dampingZetaRebound: Target;
  brakeBiasFront: Target; // %
  designDecel: Target; // g
  torsionalStiffness: Target; // Nm/deg
  tyreLoadedRadius: Target; // mm
}

export interface Spec {
  targets: TargetSpec;
  massSchedule: MassItem[];
  stackUp: StackUpSegment[];
}

// ---- derivations ----

export interface CGResult {
  x: number;
  y: number;
  z: number; // mm
  totalMassKg: number;
}
export function cg(items: MassItem[]): CGResult {
  let m = 0;
  let mx = 0;
  let my = 0;
  let mz = 0;
  for (const it of items) {
    m += it.massKg;
    mx += it.massKg * it.x;
    my += it.massKg * it.y;
    mz += it.massKg * it.z;
  }
  if (m === 0) return { x: 0, y: 0, z: 0, totalMassKg: 0 };
  return { x: mx / m, y: my / m, z: mz / m, totalMassKg: m };
}

export interface AxleLoads {
  frontN: N;
  rearN: N;
  totalN: N;
  frontPct: number;
}
/** Static axle weights. a = CGx (behind front axle), c = L − a; %front = c/L (§4). */
export function axleLoads(items: MassItem[], wheelbaseMm: number): AxleLoads {
  const c = cg(items);
  const W = c.totalMassKg * GRAVITY;
  const L = wheelbaseMm;
  const a = c.x; // CG distance behind front axle
  const cc = L - a; // CG distance ahead of rear axle
  const frontPct = L > 0 ? (cc / L) * 100 : 0;
  const front = W * (frontPct / 100);
  return { frontN: newtons(front), rearN: newtons(W - front), totalN: newtons(W), frontPct };
}

export interface SprungSplit {
  sprungMassKg: number;
  unsprungMassKg: number;
  /** per-corner sprung mass (kg) — total sprung split by sprung-CG axle fraction, /2 (convention) */
  frontSprungCornerKg: number;
  rearSprungCornerKg: number;
  frontUnsprungAxleKg: number;
  rearUnsprungAxleKg: number;
}
/**
 * Sprung/unsprung split (§9 prerequisite). Each item contributes sprungFraction·m to sprung mass
 * and (1−sprungFraction)·m to unsprung, the unsprung part assigned to the nearer axle. Sprung
 * mass is split front/rear by the SPRUNG-only longitudinal CG. A documented convention, not a law.
 */
export function sprungSplit(items: MassItem[], wheelbaseMm: number): SprungSplit {
  const L = wheelbaseMm;
  let sprung = 0;
  let unsprung = 0;
  let frontUns = 0;
  let rearUns = 0;
  let sprungMx = 0;
  for (const it of items) {
    const s = it.massKg * it.sprungFraction;
    const u = it.massKg * (1 - it.sprungFraction);
    sprung += s;
    unsprung += u;
    sprungMx += s * it.x;
    if (it.x < L / 2) frontUns += u;
    else rearUns += u;
  }
  const sprungCgX = sprung > 0 ? sprungMx / sprung : 0;
  const frontSprungFrac = L > 0 ? (L - sprungCgX) / L : 0.5; // %front of sprung mass
  const frontSprung = sprung * frontSprungFrac;
  const rearSprung = sprung - frontSprung;
  return {
    sprungMassKg: sprung,
    unsprungMassKg: unsprung,
    frontSprungCornerKg: frontSprung / 2,
    rearSprungCornerKg: rearSprung / 2,
    frontUnsprungAxleKg: frontUns,
    rearUnsprungAxleKg: rearUns,
  };
}

export interface Inertias {
  Izz: KgM2; // yaw (about vertical through CG)
  Iyy: KgM2; // pitch (about lateral through CG)
}
/** Point-mass inertias about the CG, in kg·m² (mm→m once). Izz uses x²+y²; Iyy uses x²+z² (§4/§13). */
export function inertias(items: MassItem[]): Inertias {
  const c = cg(items);
  let izz = 0;
  let iyy = 0;
  for (const it of items) {
    const dx = (it.x - c.x) / 1000;
    const dy = (it.y - c.y) / 1000;
    const dz = (it.z - c.z) / 1000;
    izz += it.massKg * (dx * dx + dy * dy);
    iyy += it.massKg * (dx * dx + dz * dz);
  }
  return { Izz: kgM2(izz), Iyy: kgM2(iyy) };
}

export function wheelbaseMinimum(stackUp: StackUpSegment[]): number {
  return stackUp.reduce((s, seg) => s + seg.lengthMm, 0);
}

export interface CgLiftInput {
  hAxleM: number; // static wheel-centre height above ground (suspension locked), m
  deltaWRearN: number; // rear-axle weight increase when front lifted by H, N
  wheelbaseM: number;
  totalWeightN: number;
  liftH_M: number; // front lift height H, m
}
/**
 * CG height by lifting one axle (§4, corrected): h = h_axle + ΔW_rear·L / (W·tan(asin(H/L))).
 * Valid only with suspension locked, tyre-radius change neglected (review note).
 */
export function cgHeightFromLift(p: CgLiftInput): number {
  const ang = Math.asin(p.liftH_M / p.wheelbaseM);
  return p.hAxleM + (p.deltaWRearN * p.wheelbaseM) / (p.totalWeightN * Math.tan(ang));
}

export interface DerivedSpec {
  cg: CGResult;
  axle: AxleLoads;
  sprung: SprungSplit;
  inertia: Inertias;
  wheelbaseMinMm: number;
  wheelbasePackageOk: boolean;
}
export function derive(spec: Spec): DerivedSpec {
  const L = spec.targets.wheelbase.value;
  const wbMin = wheelbaseMinimum(spec.stackUp);
  return {
    cg: cg(spec.massSchedule),
    axle: axleLoads(spec.massSchedule, L),
    sprung: sprungSplit(spec.massSchedule, L),
    inertia: inertias(spec.massSchedule),
    wheelbaseMinMm: wbMin,
    wheelbasePackageOk: L >= wbMin,
  };
}

export type SpecFlagCode =
  | "CG_HEIGHT_OUT_OF_BAND"
  | "WHEELBASE_BELOW_PACKAGE_MIN"
  | "SPRUNG_FRACTION_INVALID"
  | "TRACK_FR_DIFFER";
export interface SpecFlag {
  code: SpecFlagCode;
  message: string;
}
/** Self-contained data-validity checks only (C6) — no downstream-computed values. */
export function validate(spec: Spec): SpecFlag[] {
  const flags: SpecFlag[] = [];
  const t = spec.targets;
  const b = t.cgHeight.band;
  if (b && (b.min != null || b.max != null)) {
    const v = t.cgHeight.value;
    if ((b.min != null && v < b.min) || (b.max != null && v > b.max))
      flags.push({ code: "CG_HEIGHT_OUT_OF_BAND", message: `CG height ${v} mm outside band ${b.min ?? "−∞"}–${b.max ?? "∞"}` });
  }
  const wbMin = wheelbaseMinimum(spec.stackUp);
  if (t.wheelbase.value < wbMin)
    flags.push({ code: "WHEELBASE_BELOW_PACKAGE_MIN", message: `wheelbase ${t.wheelbase.value} mm < package minimum ${wbMin} mm` });
  for (const it of spec.massSchedule) {
    if (it.sprungFraction < 0 || it.sprungFraction > 1)
      flags.push({ code: "SPRUNG_FRACTION_INVALID", message: `${it.name}: sprungFraction ${it.sprungFraction} not in 0..1` });
  }
  if (t.trackFront.value !== t.trackRear.value)
    flags.push({ code: "TRACK_FR_DIFFER", message: "front/rear track differ — mean-track lateral transfer no longer exact (§5)" });
  return flags;
}

// ---- provisional default (§2.1) ----

const tgt = (value: number, cls: TargetClass, band?: Band, source?: string): Target => ({ value, cls, ...(band ? { band } : {}), ...(source ? { source } : {}) });

/** Representative mid-engine mass schedule (~775 kg). Positions are first-cut, not measured. */
const DEFAULT_MASS: MassItem[] = [
  { name: "Engine (EA888)", massKg: 145, x: 1700, y: 0, z: 350, bound: "fixed", sprungFraction: 1 },
  { name: "Transaxle (DQ250)", massKg: 90, x: 1980, y: -60, z: 300, bound: "fixed", sprungFraction: 1 },
  { name: "Driver", massKg: 80, x: 1050, y: -300, z: 300, bound: "moveable", sprungFraction: 1 },
  { name: "Fuel", massKg: 35, x: 1300, y: 0, z: 250, bound: "moveable", sprungFraction: 1 },
  { name: "Frame", massKg: 95, x: 1240, y: 0, z: 320, bound: "fixed", sprungFraction: 1 },
  { name: "Body/panels", massKg: 70, x: 1240, y: 0, z: 420, bound: "fixed", sprungFraction: 1 },
  { name: "Cooling/radiator", massKg: 22, x: 250, y: 0, z: 300, bound: "fixed", sprungFraction: 1 },
  { name: "Electrical/misc", massKg: 38, x: 900, y: 0, z: 350, bound: "moveable", sprungFraction: 1 },
  { name: "Front unsprung (pair)", massKg: 62, x: 0, y: 0, z: 310, bound: "derived", sprungFraction: 0 },
  { name: "Rear unsprung (pair)", massKg: 66, x: 2475, y: 0, z: 310, bound: "derived", sprungFraction: 0 },
  { name: "Seat/harness/misc", massKg: 72, x: 1150, y: -150, z: 320, bound: "fixed", sprungFraction: 1 },
];

export const DEFAULT_SPEC: Spec = {
  targets: {
    totalMass: tgt(775, "PREFERENCE", { min: 700, max: 850 }, "minimise"),
    frontPct: tgt(43, "PREFERENCE", { min: 42, max: 46 }, "mid-engine"),
    cgHeight: tgt(300, "PREFERENCE", { min: 280, max: 340 }),
    wheelbase: tgt(2475, "PREFERENCE", { min: 2450, max: 2500 }),
    trackFront: tgt(1570, "PREFERENCE"),
    trackRear: tgt(1570, "PREFERENCE"),
    rideFreqFront: tgt(2.0, "DERIVED", { min: 1.5, max: 2.5 }, "Penske/3DM/OptimumG"),
    rideFreqRear: tgt(2.3, "DERIVED", { min: 1.65, max: 3.0 }, "flat-ride ~15% above front"),
    rollGradient: tgt(1.0, "DERIVED", { min: 0.7, max: 1.5 }, "OptimumG"),
    tlltdFront: tgt(48, "DERIVED", undefined, "static front% + ~5 pp"),
    pitchGradientBrake: tgt(1.2, "DERIVED", { min: 1.0, max: 1.6 }),
    pitchGradientAccel: tgt(1.9, "DERIVED", { min: 1.5, max: 2.3 }),
    antiDive: tgt(15, "DERIVED", { min: 0, max: 30 }),
    antiSquat: tgt(15, "DERIVED", { min: 0, max: 30 }),
    dampingZetaBump: tgt(0.3, "DERIVED", { min: 0.2, max: 0.4 }),
    dampingZetaRebound: tgt(0.55, "DERIVED", { min: 0.4, max: 0.7 }),
    brakeBiasFront: tgt(65, "DERIVED"),
    designDecel: tgt(1.1, "PREFERENCE"),
    torsionalStiffness: tgt(4000, "DERIVED", { min: 3000, max: 5000 }, "3–5× total roll stiffness"),
    tyreLoadedRadius: tgt(310, "CONSTRAINT"),
  },
  massSchedule: DEFAULT_MASS,
  stackUp: [
    { name: "Front crush structure", lengthMm: 350 },
    { name: "Pedal box", lengthMm: 250 },
    { name: "Driver", lengthMm: 850 },
    { name: "Bulkhead", lengthMm: 120 },
    { name: "Engine (transverse)", lengthMm: 500 },
    { name: "Transaxle", lengthMm: 200 },
    { name: "Rear structure", lengthMm: 180 },
  ],
};
