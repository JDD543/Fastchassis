// core/rates — springs, dampers, ARBs (§9 + §9.1). ONE call returns spring AND damper targets
// from the same wheel rate + sprung corner mass. Review fixes folded in:
//  - roll-gradient EXACT denominator (jacking feedback), with an instability ratio flag.
//  - ARB rate is a DERIVED OUTPUT (total − spring), 55–60% is a sanity band not a knob;
//    over-determination is flagged.
//  - ζ/Cc/C_w are WHEEL-referenced; only the damper SHAFT rate divides by damperIR² (and it is
//    the DAMPER IR, which may differ from the spring IR).
//  - W_s is a WEIGHT in N. Consumes core/spec's sprung corner mass + the kinematics IR curve.
//
// SI throughout (N, m, kg, Hz, Nm/rad, Ns/m); field names carry units.

const TWO_PI = 2 * Math.PI;
const DEG = 180 / Math.PI;

export interface CornerRateInput {
  rideFreqHz: number;
  sprungCornerMassKg: number;
  springIR: number;
  damperIR: number;
  zetaBump: number;
  zetaRebound: number;
}
export interface CornerRateOutput {
  wheelRateNpm: number;
  springRateNpm: number;
  ccNsPerM: number;
  damperBumpShaftNsPerM: number;
  damperReboundShaftNsPerM: number;
}
/** Spring AND damper targets from one wheel rate + sprung corner mass (§9, §9.1). */
export function cornerRates(inp: CornerRateInput): CornerRateOutput {
  const m = inp.sprungCornerMassKg;
  const wheelRate = (TWO_PI * inp.rideFreqHz) ** 2 * m; // K_w = (2πf)²·m
  const springRate = wheelRate / (inp.springIR * inp.springIR); // K_spring = K_w / IR²
  const cc = 2 * Math.sqrt(wheelRate * m); // wheel-referenced critical damping
  const shaft = (zeta: number) => (zeta * cc) / (inp.damperIR * inp.damperIR); // C_w/IR² (damper IR)
  return {
    wheelRateNpm: wheelRate,
    springRateNpm: springRate,
    ccNsPerM: cc,
    damperBumpShaftNsPerM: shaft(inp.zetaBump),
    damperReboundShaftNsPerM: shaft(inp.zetaRebound),
  };
}

/** Axle roll stiffness from the two ride springs: (K_wL + K_wR)·t²/4 (= 0.5·K_w·t² if equal). */
export function axleRollStiffnessFromSprings(kwLeftNpm: number, kwRightNpm: number, trackM: number): number {
  return ((kwLeftNpm + kwRightNpm) * trackM * trackM) / 4;
}

export interface RollGradientResult {
  deg: number; // deg/g
  ratio: number; // W_s·(h_s−h_RA) / K_φ,total
  unstable: boolean; // ratio > 0.1 (near roll instability as ratio → 1)
}
/** Roll gradient (§9, exact). Exact denom subtracts the jacking moment; flags large ratio. */
export function rollGradient(sprungWeightN: number, hsM: number, hRAM: number, kPhiTotalNmRad: number, exact = true): RollGradientResult {
  const moment = sprungWeightN * (hsM - hRAM); // N·m per g
  const ratio = kPhiTotalNmRad !== 0 ? moment / kPhiTotalNmRad : Infinity;
  const denom = exact ? kPhiTotalNmRad - moment : kPhiTotalNmRad;
  const deg = denom !== 0 ? (moment / denom) * DEG : Infinity;
  return { deg, ratio, unstable: ratio > 0.1 };
}

/** Invert the roll-gradient target → required total roll stiffness (Nm/rad). */
export function totalRollStiffnessForGradient(sprungWeightN: number, hsM: number, hRAM: number, targetDeg: number, exact = true): number {
  const moment = sprungWeightN * (hsM - hRAM);
  const gRad = targetDeg / DEG;
  // exact: g = M/(K−M) → K = M + M/g ;  simplified: g = M/K → K = M/g
  return exact ? moment + moment / gRad : moment / gRad;
}

/** Pitch stiffness from axle ride rates (§8): K_ride,f·a² + K_ride,r·c² (Nm/rad). */
export function pitchStiffness(kRideFrontNpm: number, kRideRearNpm: number, aM: number, cM: number): number {
  return kRideFrontNpm * aM * aM + kRideRearNpm * cM * cM;
}

/** Flat-ride convention: rear ride frequency ~10–20% above front (a starting convention, not law). */
export function flatRideRearFreq(frontHz: number, offsetPct = 0.15): number {
  return frontHz * (1 + offsetPct);
}

export type RateFlagCode = "ARB_OVER_60PCT" | "NEGATIVE_ARB_REQUIRED" | "ROLL_GRADIENT_UNSTABLE" | "OVERDETERMINED_RELAXED_RIDE_RATE";
export interface RateFlag {
  code: RateFlagCode;
  message: string;
}
export interface ARBSolveInput {
  sprungWeightN: number;
  hsM: number;
  hRAM: number;
  rollGradientTargetDeg: number;
  tlltdFrontFrac: number; // front share of total roll stiffness (elastic-dominant approximation)
  kPhiSpringFrontNmRad: number;
  kPhiSpringRearNmRad: number;
  exact?: boolean;
}
export interface ARBSolveResult {
  kPhiTotalNmRad: number;
  kPhiTotalFrontNmRad: number;
  kPhiTotalRearNmRad: number;
  kARBFrontNmRad: number;
  kARBRearNmRad: number;
  fracFront: number; // bar share of front total
  fracRear: number;
  flags: RateFlag[];
}
/**
 * Back-solve the required total axle roll stiffnesses from roll-gradient + TLLTD, then the ARB
 * rates are FORCED (total − spring). The 55–60% bar fraction is a CHECK, not a target; the system
 * is over-determined, so flags report when a bar must supply >60% or a negative rate is implied.
 * (transfer.ts does the rigorous Milliken TLLTD; here the front share is the elastic approximation.)
 */
export function solveARBs(inp: ARBSolveInput): ARBSolveResult {
  const kTotal = totalRollStiffnessForGradient(inp.sprungWeightN, inp.hsM, inp.hRAM, inp.rollGradientTargetDeg, inp.exact ?? true);
  const kFront = kTotal * inp.tlltdFrontFrac;
  const kRear = kTotal * (1 - inp.tlltdFrontFrac);
  const kARBFront = kFront - inp.kPhiSpringFrontNmRad;
  const kARBRear = kRear - inp.kPhiSpringRearNmRad;
  const fracFront = kFront > 0 ? kARBFront / kFront : 0;
  const fracRear = kRear > 0 ? kARBRear / kRear : 0;
  const flags: RateFlag[] = [];
  if (kARBFront < 0 || kARBRear < 0)
    flags.push({ code: "NEGATIVE_ARB_REQUIRED", message: "springs alone exceed the required axle roll stiffness — reduce ride rate or relax roll gradient" });
  if (fracFront > 0.6 || fracRear > 0.6)
    flags.push({ code: "ARB_OVER_60PCT", message: "a bar must supply >60% of axle roll stiffness — springs too soft / ride-freq target too low" });
  const rg = rollGradient(inp.sprungWeightN, inp.hsM, inp.hRAM, kTotal, inp.exact ?? true);
  if (rg.unstable) flags.push({ code: "ROLL_GRADIENT_UNSTABLE", message: `roll-moment/stiffness ratio ${rg.ratio.toFixed(2)} > 0.1` });
  return { kPhiTotalNmRad: kTotal, kPhiTotalFrontNmRad: kFront, kPhiTotalRearNmRad: kRear, kARBFrontNmRad: kARBFront, kARBRearNmRad: kARBRear, fracFront, fracRear, flags };
}
