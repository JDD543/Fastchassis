import { describe, it, expect } from "vitest";
import {
  longitudinalTransfer,
  lateralTotal,
  axleLateralTransfer,
  tlltd,
  axleGeomFromMetrics,
  balanceConsistency,
  closureResidual,
  antiRequired,
  type AxleTransferInput,
} from "./transfer.ts";
import type { PitchInput } from "./metrics.ts";

describe("transfer — longitudinal & lateral totals (CORRECT tier)", () => {
  it("ΔW_x = W·Ax·h/L", () => {
    expect(longitudinalTransfer(7500, 1, 0.3, 2.475)).toBeCloseTo((7500 * 0.3) / 2.475, 6);
  });
  it("lateral total = W·Ay·h/t", () => {
    expect(lateralTotal(7500, 1, 0.3, 1.57)).toBeCloseTo((7500 * 0.3) / 1.57, 6);
  });
});

// shared controlled car for closure + TLLTD
const t = 1.57;
const Ws = 6500;
const WsF = 2800;
const WsR = 3700;
const WusF = 480;
const WusR = 520;
const hs = 0.32;
const hus = 0.31;
const hRA = 0.07;
const zRCf = 0.05;
const zRCr = 0.09;
const kT = 100000;

const mkAxle = (WsAxle: number, WusAxle: number, kAxle: number, zRC: number): AxleTransferInput => ({
  WsN: Ws,
  WsAxleN: WsAxle,
  WusAxleN: WusAxle,
  ay: 1,
  tAxleM: t,
  kPhiAxleNmRad: kAxle,
  kPhiTotalNmRad: kT,
  hsM: hs,
  hRAM: hRA,
  zRCAxleM: zRC,
  husAxleM: hus,
});

describe("transfer — Milliken three-term closure (~1–3%)", () => {
  it("sum of both axles' three terms ≈ W·Ay·h/t", () => {
    const front = axleLateralTransfer(mkAxle(WsF, WusF, 50000, zRCf));
    const rear = axleLateralTransfer(mkAxle(WsR, WusR, 50000, zRCr));
    const W = Ws + WusF + WusR;
    const h = (Ws * hs + (WusF + WusR) * hus) / W; // total CG from sprung+unsprung
    const resid = closureResidual(front, rear, W, 1, h, t);
    expect(resid).toBeLessThan(0.03);
  });
});

describe("transfer — TLLTD elastic knob", () => {
  it("stiffening the front bar raises front transfer and TLLTD", () => {
    const soft = tlltd(mkAxle(WsF, WusF, 40000, zRCf), mkAxle(WsR, WusR, 60000, zRCr));
    const stiff = tlltd(mkAxle(WsF, WusF, 60000, zRCf), mkAxle(WsR, WusR, 40000, zRCr));
    expect(stiff.frontN).toBeGreaterThan(soft.frontN);
    expect(stiff.tlltdFront).toBeGreaterThan(soft.tlltdFront);
  });

  it("geometric term collapses when zRC = 0", () => {
    const a = axleLateralTransfer(mkAxle(WsF, WusF, 50000, 0));
    expect(a.geometricN).toBeCloseTo(0, 9);
  });
});

describe("transfer — roll-axis assembly & consistency", () => {
  it("axleGeomFromMetrics interpolates h_RA at the CG station", () => {
    const g = axleGeomFromMetrics(50, 90, 2475, 1411); // mm
    expect(g.hRAatCGmm).toBeCloseTo(50 + (90 - 50) * (1411 / 2475), 6);
  });

  it("flags TLLTD that fights the weight distribution and asymmetric track", () => {
    const flags = balanceConsistency({ tlltdFront: 0.4, pctFrontStatic: 0.43, trackFrontMm: 1570, trackRearMm: 1580, WsN: 6500, hsM: 0.32, hRAM: 0.07, kPhiTotalNmRad: 100000 });
    const codes = flags.map((f) => f.code);
    expect(codes).toContain("TLLTD_FIGHTS_DISTRIBUTION");
    expect(codes).toContain("MEAN_TRACK_INVALID_ASYMMETRIC");
  });

  it("flags roll instability as the moment/stiffness ratio → 1", () => {
    const flags = balanceConsistency({ tlltdFront: 0.5, pctFrontStatic: 0.43, trackFrontMm: 1570, trackRearMm: 1570, WsN: 6500, hsM: 0.32, hRAM: 0.07, kPhiTotalNmRad: 1700 });
    expect(flags.some((f) => f.code === "ROLL_INSTABILITY")).toBe(true);
  });
});

describe("transfer — anti split (brake vs accel)", () => {
  it("returns separate anti-dive and anti-squat requirements", () => {
    const p: PitchInput = { W_N: 7500, h_m: 0.3, a_m: 1.4421, c_m: 1.0879, KrideFront_Npm: 44000, KrideRear_Npm: 52000 };
    const a = antiRequired(1.2, 1.9, p);
    expect(a.antiDiveRequired).not.toBe(a.antiSquatRequired);
  });
});
