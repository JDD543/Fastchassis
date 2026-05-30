// core/aero — §11. Aero LOAD and BALANCE only (no CFD/surfaces). Downforce/drag vs speed,
// aero balance, ride-height sensitivity (Fz↔Δh loop resolved), travel-budget checks.
//
// Review fixes: aero feeds core/transfer as added VERTICAL axle load (not an ARB-equivalent —
// avoids double-counting); ride-height sensitivity is linear about design height with a stall
// caveat flag. SI: m, m/s, N, kg/m³.

export interface AeroInput {
  clA: number; // lift coefficient × area (downforce positive)
  cdA: number;
  pctFrontAero: number; // fraction of downforce on the front axle
  rho?: number; // air density, default 1.2 kg/m³
  dClA_dh?: number; // d(ClA)/d(Δh) about design height (per m); 0 = no sensitivity
  dPctFront_dh?: number; // d(%front_aero)/d(Δh) (per m)
}

const rhoOf = (p: AeroInput): number => p.rho ?? 1.2;

/** Downforce F_z = ½·ρ·v²·Cl·A (N). */
export function downforce(p: AeroInput, v: number): number {
  return 0.5 * rhoOf(p) * v * v * p.clA;
}
/** Drag F_x = ½·ρ·v²·Cd·A (N). */
export function drag(p: AeroInput, v: number): number {
  return 0.5 * rhoOf(p) * v * v * p.cdA;
}

export interface AeroAxleLoad {
  frontN: number;
  rearN: number;
  totalN: number;
}
/** Vertical aero load split by aero balance — distinct from any roll-stiffness term (no double-count). */
export function aeroAxleLoad(p: AeroInput, v: number): AeroAxleLoad {
  const fz = downforce(p, v);
  return { frontN: fz * p.pctFrontAero, rearN: fz * (1 - p.pctFrontAero), totalN: fz };
}

export interface RideHeightResult {
  deltaHM: number; // downward compression at speed (positive = lower)
  clAEffective: number;
  pctFrontEffective: number;
  fzN: number;
  iterations: number;
}
/**
 * Resolve the F_z ↔ Δh loop about the design height by fixed-point iteration. With dClA_dh = 0 it
 * is a single pass (Δh = F_z/k). Linear about design height — see travelCheck's stall caveat.
 */
export function resolveRideHeight(p: AeroInput, v: number, springRateNpm: number): RideHeightResult {
  const dClA = p.dClA_dh ?? 0;
  const dPct = p.dPctFront_dh ?? 0;
  let clA = p.clA;
  let deltaH = 0;
  let fz = 0;
  let it = 0;
  for (; it < 50; it++) {
    fz = 0.5 * rhoOf(p) * v * v * clA;
    const newDeltaH = springRateNpm > 0 ? fz / springRateNpm : 0;
    const newClA = p.clA + dClA * newDeltaH;
    if (Math.abs(newDeltaH - deltaH) < 1e-7 && Math.abs(newClA - clA) < 1e-9) {
      deltaH = newDeltaH;
      clA = newClA;
      it++;
      break;
    }
    deltaH = newDeltaH;
    clA = newClA;
  }
  return { deltaHM: deltaH, clAEffective: clA, pctFrontEffective: p.pctFrontAero + dPct * deltaH, fzN: fz, iterations: it };
}

export type AeroFlagCode = "TRAVEL_BUDGET_EXCEEDED" | "FLOOR_STALL_OUTSIDE_LINEAR_BAND" | "NO_RIDE_HEIGHT_SENSITIVITY";
export interface AeroFlag {
  code: AeroFlagCode;
  message: string;
}
export interface TravelCheckInput {
  vTop: number;
  springRateNpm: number;
  availableTravelM: number;
  linearBandM?: number; // beyond this Δh the linear ClA model is unreliable (floor stall)
  expectSensitivity?: boolean;
}
export function travelCheck(p: AeroInput, inp: TravelCheckInput): AeroFlag[] {
  const flags: AeroFlag[] = [];
  const rh = resolveRideHeight(p, inp.vTop, inp.springRateNpm);
  if (rh.deltaHM > inp.availableTravelM)
    flags.push({ code: "TRAVEL_BUDGET_EXCEEDED", message: `aero compression ${(rh.deltaHM * 1000).toFixed(0)} mm at vTop > available ${(inp.availableTravelM * 1000).toFixed(0)} mm` });
  if (inp.linearBandM != null && rh.deltaHM > inp.linearBandM)
    flags.push({ code: "FLOOR_STALL_OUTSIDE_LINEAR_BAND", message: "ride-height drop exceeds the linear band — ClA model unreliable (floor may stall)" });
  if (inp.expectSensitivity && (p.dClA_dh ?? 0) === 0)
    flags.push({ code: "NO_RIDE_HEIGHT_SENSITIVITY", message: "ride-height sensitivity requested but dClA_dh = 0" });
  return flags;
}

export interface BalanceVsSpeedRow {
  v: number;
  downforceN: number;
  dragN: number;
  frontN: number;
  rearN: number;
}
/** Balance vs speed — aero is speed-dependent, so this is a curve, not a single number. */
export function balanceVsSpeed(p: AeroInput, vMin: number, vMax: number, steps: number): BalanceVsSpeedRow[] {
  const rows: BalanceVsSpeedRow[] = [];
  for (let i = 0; i <= steps; i++) {
    const v = vMin + ((vMax - vMin) * i) / steps;
    const ax = aeroAxleLoad(p, v);
    rows.push({ v, downforceN: ax.totalN, dragN: drag(p, v), frontN: ax.frontN, rearN: ax.rearN });
  }
  return rows;
}
