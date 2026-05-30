// core/metrics — front/side-view derived metrics + the §8 pitch-gradient (the one genuinely
// new bit of physics in the port tier). Ports elevation, sideIC, antiDive, antiSquat,
// ackermannStatic, ackermannDynamic, metricsAll; re-exports rcFromIC (C4).
//
// Review fixes folded in:
//  - ackermannDynamic: SIGNED cot(out)−cot(in); inner/outer chosen by the caller from steer
//    direction, NOT by magnitude — anti-Ackermann now reads NEGATIVE (agrees with static).
//  - antiDive/antiSquat: return null when the IC is (near) vertically above the reference,
//    instead of the prototype's huge spurious value from `||1e-9`.
//  - pitch gradient: corrected closed form (W·h)/K_pitch·(180/π), per-case (brake/accel).

import { lineX, unit, sub, type Vec2, type Vec3 } from "./vec.ts";
import { get, steerAxis, topPt, type CornerType, type Hardpoints } from "./geometry.ts";
import { makeSolver, rcFromIC, staticMetrics } from "./kinematics.ts";
import type { KinematicsCtx } from "./types.ts";

export { rcFromIC } from "./kinematics.ts";

const RAD = 180 / Math.PI;
/** tan(0.1°): below this the contact-patch→IC line is effectively vertical → anti undefined. */
const NEAR_VERTICAL = Math.tan((0.1 * Math.PI) / 180);

/** Side-view instant centre by finite difference of WC and LBJ velocities (null if parallel). */
export function sideIC(hp: Hardpoints, type: CornerType): Vec2 | null {
  const { solve } = makeSolver(hp, type);
  const e = 0.02;
  const a = solve(e, 0).P;
  const b = solve(-e, 0).P;
  const aWC = a.WC as Vec3, bWC = b.WC as Vec3, aLB = a.LBJ as Vec3, bLB = b.LBJ as Vec3;
  const WC = get(hp, "WC");
  const LB = get(hp, "LBJ");
  const vW: Vec2 = [aWC[0] - bWC[0], aWC[2] - bWC[2]];
  const vL: Vec2 = [aLB[0] - bLB[0], aLB[2] - bLB[2]];
  const pW: Vec2 = [-vW[1], vW[0]];
  const pL: Vec2 = [-vL[1], vL[0]];
  const den = pW[0] * -pL[1] - pW[1] * -pL[0];
  if (Math.abs(den) < 1e-6) return null;
  const t = ((LB[0] - WC[0]) * -pL[1] - (LB[2] - WC[2]) * -pL[0]) / den;
  return [WC[0] + t * pW[0], WC[2] + t * pW[1]];
}

/** %anti-dive (front, outboard brakes — reference is the contact patch). */
export function antiDive(hp: Hardpoints, type: CornerType, L: number, h: number, brakeBiasFFrac: number): number | null {
  const IC = sideIC(hp, type);
  if (!IC) return null;
  const WC = get(hp, "WC");
  const denom = WC[0] - IC[0];
  if (Math.abs(denom) < Math.abs(IC[1]) * NEAR_VERTICAL) return null; // IC effectively overhead
  return (IC[1] / denom) * (L / h) * brakeBiasFFrac * 100;
}

/** %anti-squat (rear, driven via halfshafts — reference is the wheel centre). */
export function antiSquat(hp: Hardpoints, type: CornerType, L: number, h: number): number | null {
  const IC = sideIC(hp, type);
  if (!IC) return null;
  const WC = get(hp, "WC");
  const denom = IC[0] - WC[0];
  if (Math.abs(denom) < Math.abs(IC[1] - WC[2]) * NEAR_VERTICAL) return null;
  return ((IC[1] - WC[2]) / denom) * (L / h) * 100;
}

export interface AckStatic {
  Kv: Vec2;
  Rov: Vec2;
  dir: Vec2;
  Y0: number | null;
  pct: number | null;
  Xconv: number | null;
}
/** Geometric Ackermann from the steering-arm line projected to the ground plane (top view). */
export function ackermannStatic(hp: Hardpoints, type: CornerType, L: number, hf: number): AckStatic {
  const LBJ = get(hp, "LBJ");
  const Ro = get(hp, "Ro");
  const top = topPt(hp, type);
  const tz = (Ro[2] - LBJ[2]) / ((top[2] - LBJ[2]) || 1e-9);
  const Kv: Vec2 = [L + LBJ[0] + tz * (top[0] - LBJ[0]), hf + LBJ[1] + tz * (top[1] - LBJ[1])];
  const Rov: Vec2 = [L + Ro[0], hf + Ro[1]];
  const dir: Vec2 = [Rov[0] - Kv[0], Rov[1] - Kv[1]];
  let Y0: number | null = null;
  let pct: number | null = null;
  let Xconv: number | null = null;
  if (Math.abs(dir[0]) > 1e-9) {
    const s = (0 - Kv[0]) / dir[0];
    Y0 = Kv[1] + s * dir[1];
    pct = (1 - Y0 / (Kv[1] || 1e-9)) * 100;
  }
  if (Math.abs(dir[1]) > 1e-9) {
    const t = -Kv[1] / dir[1];
    Xconv = Kv[0] + t * dir[0];
  }
  return { Kv, Rov, dir, Y0, pct, Xconv };
}

/**
 * Dynamic Ackermann from the actual steered angles. `innerDeg`/`outerDeg` are the inner- and
 * outer-wheel steer magnitudes, identified by the caller from steer DIRECTION. Returns the
 * SIGNED cot(δ_outer) − cot(δ_inner) ratio: positive = toward Ackermann, NEGATIVE = anti-
 * Ackermann (outer steers more) — matching ackermannStatic's sign. (Fixes the v0.9 max/min bug
 * that forced a non-negative result.) Null below ~1.5° of steer (too little to read).
 */
export function ackermannDynamic(innerDeg: number, outerDeg: number, L: number, track: number): number | null {
  const di = (Math.abs(innerDeg) * Math.PI) / 180;
  const dout = (Math.abs(outerDeg) * Math.PI) / 180;
  if (Math.max(di, dout) < (1.5 * Math.PI) / 180) return null;
  return ((1 / Math.tan(dout) - 1 / Math.tan(di)) / (track / L)) * 100;
}

export interface MetricsAll {
  camber: number;
  toe: number;
  caster: number;
  kpi: number;
  scrub: number;
  rcH: number | null;
  camberGain: number;
  bumpSteer: number;
  ack: number | null;
  antiDive: number | null;
  antiSquat: number | null;
}
/** The full live metric set the solver targets and the UI reads. */
export function metricsAll(hp: Hardpoints, type: CornerType, c: KinematicsCtx): MetricsAll {
  const st = staticMetrics(hp, type);
  const S = makeSolver(hp, type, c.hT);
  const sp = S.solve(0.04, 0);
  const sm = S.solve(-0.04, 0);
  const dt = sp.travel - sm.travel || 1;
  return {
    camber: st.camber,
    toe: st.toe,
    caster: st.caster,
    kpi: st.kpi,
    scrub: st.scrub,
    rcH: S.solve(0, 0).rcH,
    camberGain: ((sp.camber - sm.camber) / dt) * 10,
    bumpSteer: ((sp.toe - sm.toe) / dt) * 10,
    ack: ackermannStatic(hp, type, c.wheelbase, c.track / 2).pct,
    antiDive: antiDive(hp, type, c.wheelbase, c.cogH, c.brakeBiasF),
    antiSquat: antiSquat(hp, type, c.wheelbase, c.cogH),
  };
}

export interface ElevationResult {
  ht: number;
  rcH: number | null;
  IC: Vec2 | null;
  camber: number;
  arms: [Vec2, Vec2][];
}
/** Front-elevation construction for the DiagramsTab (RC line, arms, IC) in view coords. */
export function elevation(hp: Hardpoints, type: CornerType, hT: number): ElevationResult {
  const toV = (yz: Vec2): Vec2 => [yz[0] + hT, yz[1]];
  const LBJ = get(hp, "LBJ");
  const lbj: Vec2 = [LBJ[1], LBJ[2]];
  let IC: Vec2 | null = null;
  let arms: [Vec2, Vec2][] = [];
  if (type === "dw") {
    const Lf = get(hp, "Lf"), Lr = get(hp, "Lr"), Uf = get(hp, "Uf"), Ur = get(hp, "Ur"), UBJ = get(hp, "UBJ");
    const lowIn: Vec2 = [(Lf[1] + Lr[1]) / 2, (Lf[2] + Lr[2]) / 2];
    const upIn: Vec2 = [(Uf[1] + Ur[1]) / 2, (Uf[2] + Ur[2]) / 2];
    const ubj: Vec2 = [UBJ[1], UBJ[2]];
    IC = lineX(lbj, lowIn, ubj, upIn);
    arms = [[lbj, lowIn], [ubj, upIn]];
  } else {
    const Cf = get(hp, "Cf"), Cr = get(hp, "Cr"), T = get(hp, "T");
    const inner: Vec2 = [(Cf[1] + Cr[1]) / 2, (Cf[2] + Cr[2]) / 2];
    const u = unit(sub(T, LBJ));
    const uYZ: Vec2 = [u[1], u[2]];
    const perp: Vec2 = [-uYZ[1], uYZ[0]];
    const Tyz: Vec2 = [T[1], T[2]];
    IC = lineX(lbj, inner, Tyz, [Tyz[0] + perp[0], Tyz[1] + perp[1]]);
    arms = [[lbj, inner], [lbj, Tyz]];
  }
  const WC = get(hp, "WC");
  const rcH = rcFromIC(IC, WC[1], hT);
  const m = staticMetrics(hp, type);
  return { ht: hT, rcH, IC: IC ? toV(IC) : null, camber: m.camber, arms: arms.map(([a, b]) => [toV(a), toV(b)]) };
}

// ---- §8 pitch gradient (NEW; corrected per design review) ----

export interface PitchInput {
  W_N: number; // total (or sprung) WEIGHT, newtons
  h_m: number; // CG height, metres
  a_m: number; // CG → front axle, metres
  c_m: number; // CG → rear axle, metres
  KrideFront_Npm: number; // front axle ride rate (both wheel rates), N/m
  KrideRear_Npm: number; // rear axle ride rate, N/m
}
export interface PitchResult {
  kPitch: number; // Nm/rad
  mPitchPerG: number; // Nm per g
  gradientDegPerG: number;
}
/** Steady pitch the springs alone give. lever ≡ L cancels ΔW_x=W·h/L → moment = W·h (§8). */
export function pitchGradientSprings(p: PitchInput): PitchResult {
  const kPitch = p.KrideFront_Npm * p.a_m * p.a_m + p.KrideRear_Npm * p.c_m * p.c_m;
  const mPitchPerG = p.W_N * p.h_m;
  return { kPitch, mPitchPerG, gradientDegPerG: (mPitchPerG / kPitch) * RAD };
}
/**
 * Fraction of pitch the anti-geometry must supply to hit `pitchTargetDegPerG`. Evaluate once for
 * the braking case (→ front anti-dive) and once for acceleration (→ rear anti-squat) — they are
 * independent (§8). Negative ⇒ springs alone already overshoot the (soft) target.
 */
export function antiEffRequired(pitchTargetDegPerG: number, p: PitchInput): number {
  const kPitch = p.KrideFront_Npm * p.a_m * p.a_m + p.KrideRear_Npm * p.c_m * p.c_m;
  const targetRad = (pitchTargetDegPerG * Math.PI) / 180;
  return 1 - (targetRad * kPitch) / (p.W_N * p.h_m);
}

// re-export for callers that need the steer axis without importing geometry directly
export { steerAxis };
