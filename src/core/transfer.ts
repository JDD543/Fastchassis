// core/transfer — THE INTEGRATOR (§5/§6/§8). Closes the balance loop: longitudinal transfer,
// lateral total, the Milliken three-term per-axle decomposition (elastic + geometric + unsprung),
// TLLTD, and the §6 consistency check. Hosts axleGeomFromMetrics (z_RC/h_RA assembly, moved here
// per C1) and the brake/accel pitch split. Built LAST — depends on spec/rates/brakes/aero/metrics.
//
// Review fixes: weights are N, Ay in g; mean-track total valid only for equal F/R track (flagged);
// aero enters as vertical axle LOAD context (opts), never the elastic term (no double-count);
// closure is approximate (~1–3%, linear roll-axis interpolation). SI: N, m, g.

import { pitchGradientSprings, antiEffRequired, type PitchInput } from "./metrics.ts";

const DEG = 180 / Math.PI;

/** Longitudinal load transfer ΔW_x = W·Ax·(h/L), using TOTAL weight and CG (§5). */
export function longitudinalTransfer(WN: number, ax: number, hM: number, LM: number): number {
  return (WN * ax * hM) / LM;
}

/** Total lateral transfer W·Ay·(h/t) — exact ONLY for equal F/R track (§5). */
export function lateralTotal(WN: number, ay: number, hM: number, meanTrackM: number): number {
  return (WN * ay * hM) / meanTrackM;
}

export interface AxleTransferInput {
  WsN: number; // total sprung weight
  WsAxleN: number; // sprung weight on this axle
  WusAxleN: number; // unsprung weight on this axle
  ay: number; // g
  tAxleM: number; // this axle's track
  kPhiAxleNmRad: number;
  kPhiTotalNmRad: number;
  hsM: number; // sprung CG height
  hRAM: number; // roll-axis height at this station
  zRCAxleM: number; // this axle's roll-centre height (in-roll, §7)
  husAxleM: number; // unsprung CG height (≈ loaded radius)
}
export interface AxleTransferTerms {
  elasticN: number;
  geometricN: number;
  unsprungN: number;
  totalN: number;
}
/** Milliken three-term lateral transfer for one axle (§5). */
export function axleLateralTransfer(inp: AxleTransferInput): AxleTransferTerms {
  const elastic = ((inp.WsN * inp.ay) / inp.tAxleM) * ((inp.kPhiAxleNmRad / inp.kPhiTotalNmRad) * (inp.hsM - inp.hRAM));
  const geometric = ((inp.WsAxleN * inp.ay) / inp.tAxleM) * inp.zRCAxleM;
  const unsprung = ((inp.WusAxleN * inp.ay) / inp.tAxleM) * inp.husAxleM;
  return { elasticN: elastic, geometricN: geometric, unsprungN: unsprung, totalN: elastic + geometric + unsprung };
}

export interface TLLTDResult {
  tlltdFront: number; // fraction
  frontN: number;
  rearN: number;
  front: AxleTransferTerms;
  rear: AxleTransferTerms;
}
/** TLLTD = front share of total lateral transfer (the primary balance metric, §5/§6). */
export function tlltd(front: AxleTransferInput, rear: AxleTransferInput): TLLTDResult {
  const f = axleLateralTransfer(front);
  const r = axleLateralTransfer(rear);
  const total = f.totalN + r.totalN;
  return { tlltdFront: total !== 0 ? f.totalN / total : 0.5, frontN: f.totalN, rearN: r.totalN, front: f, rear: r };
}

export interface AxleGeom {
  hRAatCGmm: number;
  rollAxisAngleDeg: number;
}
/** Roll-axis assembly from front/rear RC heights (C1, moved out of spec). a = CG behind front. */
export function axleGeomFromMetrics(rcFrontMm: number, rcRearMm: number, Lmm: number, aMm: number): AxleGeom {
  const hRA = rcFrontMm + ((rcRearMm - rcFrontMm) * aMm) / Lmm;
  return { hRAatCGmm: hRA, rollAxisAngleDeg: Math.atan2(rcRearMm - rcFrontMm, Lmm) * DEG };
}

export type TransferFlagCode = "TLLTD_FIGHTS_DISTRIBUTION" | "MEAN_TRACK_INVALID_ASYMMETRIC" | "CLOSURE_RESIDUAL_HIGH" | "ROLL_INSTABILITY";
export interface TransferFlag {
  code: TransferFlagCode;
  message: string;
}
export interface ConsistencyInput {
  tlltdFront: number; // fraction
  pctFrontStatic: number; // fraction
  trackFrontMm: number;
  trackRearMm: number;
  WsN: number;
  hsM: number;
  hRAM: number;
  kPhiTotalNmRad: number;
}
/** §6 consistency check: flag a TLLTD that fights the weight distribution, asymmetric track, instability. */
export function balanceConsistency(inp: ConsistencyInput): TransferFlag[] {
  const flags: TransferFlag[] = [];
  if (inp.tlltdFront < inp.pctFrontStatic - 1e-6)
    flags.push({ code: "TLLTD_FIGHTS_DISTRIBUTION", message: `TLLTD front ${(inp.tlltdFront * 100).toFixed(0)}% < static front ${(inp.pctFrontStatic * 100).toFixed(0)}% — implies oversteer fighting the front-biased layout` });
  if (inp.trackFrontMm !== inp.trackRearMm)
    flags.push({ code: "MEAN_TRACK_INVALID_ASYMMETRIC", message: "F/R track differ — use the per-axle three-term sum, not the mean-track total" });
  const ratio = inp.WsN * (inp.hsM - inp.hRAM) / inp.kPhiTotalNmRad;
  if (ratio > 0.9) flags.push({ code: "ROLL_INSTABILITY", message: `roll-moment/stiffness ratio ${ratio.toFixed(2)} → 1 (near roll instability)` });
  return flags;
}

/** Closure residual of the three-term decomposition vs W·Ay·h/t (≈1–3% from linear h_RA interp). */
export function closureResidual(front: AxleTransferTerms, rear: AxleTransferTerms, WN: number, ay: number, hM: number, meanTrackM: number): number {
  const decomp = front.totalN + rear.totalN;
  const total = lateralTotal(WN, ay, hM, meanTrackM);
  return total !== 0 ? Math.abs(decomp - total) / Math.abs(total) : 0;
}

export interface AntiRequired {
  antiDiveRequired: number; // front, braking case
  antiSquatRequired: number; // rear, acceleration case
}
/** Split the §8 anti requirement into the two independent load cases (brake → dive, accel → squat). */
export function antiRequired(pitchTargetBrakeDeg: number, pitchTargetAccelDeg: number, p: PitchInput): AntiRequired {
  return {
    antiDiveRequired: antiEffRequired(pitchTargetBrakeDeg, p),
    antiSquatRequired: antiEffRequired(pitchTargetAccelDeg, p),
  };
}

export { pitchGradientSprings, antiEffRequired };
