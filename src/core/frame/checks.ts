// core/frame/checks — member stress/buckling and the torsional-stiffness (K_T) estimate (§17/§18).
//
// Scope caveat (MEDIUM fix): K_T from the beam model is RELATIVE-comparison + soft-bay finding
// ONLY — it omits shear panels (which dominate the cockpit/footwell) and may differ from the
// panelled structure by a LARGE factor. Absolute §17 certification stays in SolidWorks/shell FEA.
// The K_T TARGET is DERIVED as 3–5× the computed total roll stiffness, not a fixed band.

const DEG = 180 / Math.PI;

/** Euler critical buckling load. Ke=1 (pinned-pinned) is the chosen first-pass conservatism. */
export function eulerBuckling(E_Pa: number, I_m4: number, L_m: number, Ke = 1): number {
  return (Math.PI * Math.PI * E_Pa * I_m4) / (Ke * L_m) ** 2;
}

export interface MemberStressInput {
  axialN: number;
  momentNm: number;
  A_m2: number;
  Zmin_m3: number;
  yield_Pa: number;
}
export interface MemberStressResult {
  sigma_Pa: number;
  safetyFactor: number;
}
/** Combined axial + bending stress and yield safety factor (σ = N/A + M/Z). */
export function memberStress(inp: MemberStressInput): MemberStressResult {
  const sigma = Math.abs(inp.axialN) / inp.A_m2 + Math.abs(inp.momentNm) / inp.Zmin_m3;
  return { sigma_Pa: sigma, safetyFactor: sigma > 0 ? inp.yield_Pa / sigma : Infinity };
}

export interface TorsionCoupleInput {
  forceN: number; // ±F applied at the two front hubs
  trackM: number; // front track (couple arm)
  deltaLeftM: number; // vertical deflection at the loaded hubs
  deltaRightM: number;
}
export interface TorsionResult {
  torqueNm: number;
  twistDeg: number;
  kTorsion_NmPerDeg: number;
}
/** Couple method (§17): T = F·t, θ ≈ (δ_L + δ_R)/t, K_T = T/θ. */
export function torsionalStiffnessCouple(inp: TorsionCoupleInput): TorsionResult {
  const T = inp.forceN * inp.trackM;
  const twistRad = (Math.abs(inp.deltaLeftM) + Math.abs(inp.deltaRightM)) / inp.trackM;
  const twistDeg = twistRad * DEG;
  return { torqueNm: T, twistDeg, kTorsion_NmPerDeg: twistDeg !== 0 ? T / twistDeg : Infinity };
}

export type FrameFlagCode = "K_T_BELOW_ROLL_STIFFNESS" | "K_T_BELOW_TARGET_MULTIPLE" | "MEMBER_YIELD" | "MEMBER_BUCKLING";
export interface FrameFlag {
  code: FrameFlagCode;
  message: string;
}
/** K_T acceptance: ≥ total roll stiffness is the tunability floor; aim 3–5× (target is DERIVED). */
export function checkTorsional(kTorsion_NmPerDeg: number, totalRollStiffness_NmPerDeg: number, targetMultiple = 3): FrameFlag[] {
  const flags: FrameFlag[] = [];
  if (kTorsion_NmPerDeg < totalRollStiffness_NmPerDeg)
    flags.push({ code: "K_T_BELOW_ROLL_STIFFNESS", message: `K_T ${kTorsion_NmPerDeg.toFixed(0)} < total roll stiffness ${totalRollStiffness_NmPerDeg.toFixed(0)} Nm/deg — ARB tuning won't reach the wheels (<80%)` });
  else if (kTorsion_NmPerDeg < totalRollStiffness_NmPerDeg * targetMultiple)
    flags.push({ code: "K_T_BELOW_TARGET_MULTIPLE", message: `K_T below ${targetMultiple}× roll stiffness (DERIVED target)` });
  return flags;
}
