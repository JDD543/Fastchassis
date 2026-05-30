// core/brakes — §10. (1) dynamic bias as a FUNCTION OF DECEL (the locus, slope h/L); its value
// at design decel feeds anti-dive. (2) torque + repeat-stop thermal sizing, checking the donor
// 312/286 mm discs. Review fixes: T_wheel = T_axle/2, caliper uses BOTH faces (×2), per-rotor
// energy split by axle bias, donor-disc pass/fail thresholds, μ-equal idealisation flagged.
//
// SI: kg, m, m/s, N, Nm, J, °C, g (accel in units of gravity).

import { GRAVITY } from "./units.ts";

export interface BrakeInput {
  massKg: number;
  pctFrontStatic: number; // fraction 0..1
  cgHeightM: number;
  wheelbaseM: number;
  tyreRadiusM: number; // loaded rolling radius — sets torque DEMAND
}

/** Ideal front bias at decel `ax` (g): %front_static + Ax·(h/L). A line of slope h/L. */
export function biasFrontAt(inp: BrakeInput, ax: number): number {
  return inp.pctFrontStatic + ax * (inp.cgHeightM / inp.wheelbaseM);
}

export interface BiasPoint {
  ax: number;
  biasFront: number;
}
export function biasLocus(inp: BrakeInput, axMin: number, axMax: number, steps: number): BiasPoint[] {
  const out: BiasPoint[] = [];
  for (let i = 0; i <= steps; i++) {
    const ax = axMin + ((axMax - axMin) * i) / steps;
    out.push({ ax, biasFront: biasFrontAt(inp, ax) });
  }
  return out;
}

export interface AxleTorque {
  axleForceN: number;
  axleTorqueNm: number;
  wheelTorqueNm: number; // = axle/2 (two wheels)
}
export interface AxleTorques {
  front: AxleTorque;
  rear: AxleTorque;
  brakeForceN: number;
}
/** Torque demand at decel `ax`. Uses the dynamic bias unless `biasFrontOverride` is given. */
export function axleTorques(inp: BrakeInput, ax: number, biasFrontOverride?: number): AxleTorques {
  const fBrake = inp.massKg * ax * GRAVITY;
  const biasF = biasFrontOverride ?? biasFrontAt(inp, ax);
  const mk = (bias: number): AxleTorque => {
    const force = bias * fBrake;
    const axleTorque = force * inp.tyreRadiusM;
    return { axleForceN: force, axleTorqueNm: axleTorque, wheelTorqueNm: axleTorque / 2 };
  };
  return { front: mk(biasF), rear: mk(1 - biasF), brakeForceN: fBrake };
}

export interface CaliperSpec {
  muPad: number;
  clampN: number; // F_clamp = P_line·A_piston·n_piston (per side)
  rEffM: number; // mean pad radius (R_o + R_i)/2 — sets CAPACITY
  nFaces?: number; // disc faces in contact (default 2)
}
/** Brake torque a caliper can develop: nFaces·μ_pad·F_clamp·R_eff (both faces by default). */
export function caliperCapacity(c: CaliperSpec): number {
  return (c.nFaces ?? 2) * c.muPad * c.clampN * c.rEffM;
}

export interface ThermalInput {
  massKg: number;
  v1: number; // m/s
  v2: number; // m/s
  biasFront: number; // fraction
  mRotorFrontKg: number;
  mRotorRearKg: number;
  cSteel?: number; // J/kg·K (cast iron ≈ 460–540)
}
export interface ThermalResult {
  eTotalJ: number;
  eRotorFrontJ: number;
  eRotorRearJ: number;
  dTFrontC: number;
  dTRearC: number;
}
/** Single-stop adiabatic temperature rise, energy split by axle bias across TWO rotors/axle. */
export function thermal(inp: ThermalInput): ThermalResult {
  const c = inp.cSteel ?? 460;
  const eTotal = 0.5 * inp.massKg * (inp.v1 * inp.v1 - inp.v2 * inp.v2);
  const eRotorFront = (eTotal * inp.biasFront) / 2;
  const eRotorRear = (eTotal * (1 - inp.biasFront)) / 2;
  return {
    eTotalJ: eTotal,
    eRotorFrontJ: eRotorFront,
    eRotorRearJ: eRotorRear,
    dTFrontC: eRotorFront / (inp.mRotorFrontKg * c),
    dTRearC: eRotorRear / (inp.mRotorRearKg * c),
  };
}

export type BrakeFlagCode =
  | "MU_EQUAL_ASSUMPTION"
  | "CALIPER_UNDERSIZED"
  | "PEAK_TEMP_EXCEEDED"
  | "NO_REJECTION_DATA"
  | "REAR_LOCK_AT_PARTIAL_G";
export interface BrakeFlag {
  code: BrakeFlagCode;
  message: string;
}

export interface DonorCheckInput {
  wheelTorqueDemandNm: number;
  caliperCapacityNm: number;
  safetyFactor: number;
  peakRotorTempC: number; // single-stop ΔT + ambient (or repeat-stop equilibrium)
  tempLimitC?: number; // cast-iron working limit (default 600)
  hasRejectionData: boolean;
}
/** Donor-disc / caliper acceptance check with explicit thresholds (no silent "adequate"). */
export function checkDonorDiscs(inp: DonorCheckInput): BrakeFlag[] {
  const flags: BrakeFlag[] = [];
  const limit = inp.tempLimitC ?? 600;
  if (inp.caliperCapacityNm < inp.wheelTorqueDemandNm * inp.safetyFactor)
    flags.push({ code: "CALIPER_UNDERSIZED", message: `caliper ${inp.caliperCapacityNm.toFixed(0)} Nm < demand ${(inp.wheelTorqueDemandNm * inp.safetyFactor).toFixed(0)} Nm (×SF)` });
  if (inp.peakRotorTempC > limit)
    flags.push({ code: "PEAK_TEMP_EXCEEDED", message: `peak rotor ${inp.peakRotorTempC.toFixed(0)}°C > ${limit}°C` });
  if (!inp.hasRejectionData)
    flags.push({ code: "NO_REJECTION_DATA", message: "no cooling/rejection data — repeat-stop equilibrium (fade) cannot be sized; single-stop spike only" });
  return flags;
}

/**
 * Bias analysis: the locus + the μ-equal idealisation flag, and a rear-lock check at partial g.
 * A fixed split matches the ideal line at only one decel; below it the rear over-biases.
 */
export function analyzeBias(inp: BrakeInput, fixedBiasFront: number, designAx: number): { locus: BiasPoint[]; flags: BrakeFlag[] } {
  const flags: BrakeFlag[] = [{ code: "MU_EQUAL_ASSUMPTION", message: "ideal bias = W_f,dyn/W assumes equal F/R tyre μ; with staggered tyres the optimum shifts to the higher-μ axle" }];
  // at a low partial-g, the ideal front bias is lower; a fixed (higher) split → rear over-braked
  const lowAx = Math.max(0.2, designAx * 0.3);
  if (fixedBiasFront > biasFrontAt(inp, lowAx) + 0.03)
    flags.push({ code: "REAR_LOCK_AT_PARTIAL_G", message: `fixed front bias ${(fixedBiasFront * 100).toFixed(0)}% over-biases rear below ~${lowAx.toFixed(1)} g` });
  return { locus: biasLocus(inp, 0, designAx * 1.2, 12), flags };
}
