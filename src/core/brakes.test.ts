import { describe, it, expect } from "vitest";
import { biasFrontAt, axleTorques, caliperCapacity, thermal, checkDonorDiscs, analyzeBias, type BrakeInput } from "./brakes.ts";

const inp: BrakeInput = { massKg: 750, pctFrontStatic: 0.43, cgHeightM: 0.3, wheelbaseM: 2.475, tyreRadiusM: 0.31 };

describe("brakes — dynamic bias (CORRECT tier)", () => {
  it("bias(0) = static %front; slope = h/L", () => {
    expect(biasFrontAt(inp, 0)).toBeCloseTo(0.43, 9);
    const slope = biasFrontAt(inp, 1) - biasFrontAt(inp, 0);
    expect(slope).toBeCloseTo(0.3 / 2.475, 9);
  });
});

describe("brakes — torque demand (T_wheel = T_axle/2)", () => {
  it("matches the hand worked example", () => {
    const t = axleTorques(inp, 1, 0.65); // explicit bias 0.65
    expect(t.brakeForceN).toBeCloseTo(7355, 0); // 750·1·9.80665
    expect(t.front.axleForceN).toBeCloseTo(4781, 0); // 0.65·7355
    expect(t.front.axleTorqueNm).toBeCloseTo(1482, 0); // ·0.31
    expect(t.front.wheelTorqueNm).toBeCloseTo(741, 0); // /2
  });
});

describe("brakes — caliper capacity (factor-of-2 disc faces)", () => {
  it("two faces develop twice a single face", () => {
    const one = caliperCapacity({ muPad: 0.4, clampN: 20000, rEffM: 0.12, nFaces: 1 });
    const two = caliperCapacity({ muPad: 0.4, clampN: 20000, rEffM: 0.12, nFaces: 2 });
    expect(two).toBeCloseTo(2 * one, 9);
    expect(two).toBeCloseTo(2 * 0.4 * 20000 * 0.12, 9); // 1920 Nm
  });
});

describe("brakes — thermal (per-rotor energy split)", () => {
  it("matches the hand worked example (50→0 m/s, 750 kg)", () => {
    const r = thermal({ massKg: 750, v1: 50, v2: 0, biasFront: 0.65, mRotorFrontKg: 5, mRotorRearKg: 5 });
    expect(r.eTotalJ).toBeCloseTo(937500, 0);
    expect(r.eRotorFrontJ).toBeCloseTo(304687.5, 3); // 937500·0.65/2
    expect(r.dTFrontC).toBeCloseTo(132.5, 1); // /(5·460)
  });
});

describe("brakes — donor disc / caliper checks", () => {
  it("flags caliper undersize, over-temp, and missing rejection data", () => {
    const flags = checkDonorDiscs({ wheelTorqueDemandNm: 741, caliperCapacityNm: 800, safetyFactor: 1.5, peakRotorTempC: 650, hasRejectionData: false });
    const codes = flags.map((f) => f.code);
    expect(codes).toContain("CALIPER_UNDERSIZED"); // 800 < 741·1.5
    expect(codes).toContain("PEAK_TEMP_EXCEEDED"); // 650 > 600
    expect(codes).toContain("NO_REJECTION_DATA");
  });

  it("passes a comfortably-sized, cool, instrumented setup", () => {
    const flags = checkDonorDiscs({ wheelTorqueDemandNm: 741, caliperCapacityNm: 2000, safetyFactor: 1.5, peakRotorTempC: 400, hasRejectionData: true });
    expect(flags.length).toBe(0);
  });
});

describe("brakes — bias analysis", () => {
  it("always flags the μ-equal idealisation", () => {
    const { flags } = analyzeBias(inp, 0.65, 1.1);
    expect(flags.some((f) => f.code === "MU_EQUAL_ASSUMPTION")).toBe(true);
  });
});
