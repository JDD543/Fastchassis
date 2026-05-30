import { describe, it, expect } from "vitest";
import {
  cornerRates,
  axleRollStiffnessFromSprings,
  rollGradient,
  totalRollStiffnessForGradient,
  pitchStiffness,
  flatRideRearFreq,
  solveARBs,
} from "./rates.ts";

describe("rates — corner spring + damper (CORRECT tier)", () => {
  it("wheel rate, Cc and shaft damper rates from one calculation", () => {
    // Kw = (2πf)²·m ; pick f so Kw≈30000 at m=180
    const f = Math.sqrt(30000 / 180) / (2 * Math.PI);
    const r = cornerRates({ rideFreqHz: f, sprungCornerMassKg: 180, springIR: 1, damperIR: 0.7, zetaBump: 0.3, zetaRebound: 0.55 });
    expect(r.wheelRateNpm).toBeCloseTo(30000, 3);
    expect(r.ccNsPerM).toBeCloseTo(2 * Math.sqrt(30000 * 180), 6); // 4647.6
    // shaft bump rate = ζ·Cc / damperIR²
    expect(r.damperBumpShaftNsPerM).toBeCloseTo((0.3 * r.ccNsPerM) / 0.49, 6);
  });

  it("ride frequency round-trips to ~2.055 Hz at Kw=30000, m=180", () => {
    const fHz = Math.sqrt(30000 / 180) / (2 * Math.PI);
    expect(fHz).toBeCloseTo(2.0547, 3);
  });

  it("springRate = wheelRate / springIR²", () => {
    const r = cornerRates({ rideFreqHz: 2, sprungCornerMassKg: 180, springIR: 0.6, damperIR: 0.6, zetaBump: 0.3, zetaRebound: 0.5 });
    expect(r.springRateNpm).toBeCloseTo(r.wheelRateNpm / 0.36, 6);
  });
});

describe("rates — axle roll stiffness", () => {
  it("(K_wL+K_wR)·t²/4 = 0.5·K_w·t² for equal springs", () => {
    const k = axleRollStiffnessFromSprings(30000, 30000, 1.57);
    expect(k).toBeCloseTo(0.5 * 30000 * 1.57 * 1.57, 6); // 36973.5
    expect(k).toBeCloseTo(36973.5, 1);
  });
});

describe("rates — roll gradient (exact denominator + instability flag)", () => {
  it("exact form subtracts the jacking moment and round-trips the inverse", () => {
    const Ws = 7000;
    const hs = 0.3;
    const hRA = 0.05;
    const kTotal = totalRollStiffnessForGradient(Ws, hs, hRA, 1.0, true);
    const rg = rollGradient(Ws, hs, hRA, kTotal, true);
    expect(rg.deg).toBeCloseTo(1.0, 6); // inverse∘forward = identity
  });

  it("flags instability when roll moment approaches total stiffness", () => {
    const Ws = 7000;
    const hs = 0.3;
    const hRA = 0.05;
    const moment = Ws * (hs - hRA); // 1750
    const rg = rollGradient(Ws, hs, hRA, moment * 5, true); // ratio = 0.2 > 0.1
    expect(rg.unstable).toBe(true);
    expect(rg.ratio).toBeCloseTo(0.2, 6);
  });
});

describe("rates — pitch stiffness & flat ride", () => {
  it("K_pitch = K_ride,f·a² + K_ride,r·c²", () => {
    expect(pitchStiffness(44000, 52000, 1.4421, 1.0879)).toBeCloseTo(153048, 0);
  });
  it("flat-ride rear freq is ~15% above front by default", () => {
    expect(flatRideRearFreq(2.0)).toBeCloseTo(2.3, 6);
  });
});

describe("rates — solveARBs (ARB is derived; over-determination flagged)", () => {
  it("forces ARB = total − spring and reports the bar fraction", () => {
    const r = solveARBs({
      sprungWeightN: 7000,
      hsM: 0.3,
      hRAM: 0.05,
      rollGradientTargetDeg: 1.0,
      tlltdFrontFrac: 0.48,
      kPhiSpringFrontNmRad: 20000,
      kPhiSpringRearNmRad: 20000,
    });
    expect(r.kPhiTotalFrontNmRad).toBeCloseTo(r.kPhiTotalNmRad * 0.48, 6);
    expect(r.kARBFrontNmRad).toBeCloseTo(r.kPhiTotalFrontNmRad - 20000, 6);
    expect(r.fracFront).toBeCloseTo(r.kARBFrontNmRad / r.kPhiTotalFrontNmRad, 9);
  });

  it("flags NEGATIVE_ARB_REQUIRED when springs already exceed the required stiffness", () => {
    const r = solveARBs({
      sprungWeightN: 7000,
      hsM: 0.3,
      hRAM: 0.05,
      rollGradientTargetDeg: 2.5, // soft target → low required stiffness
      tlltdFrontFrac: 0.5,
      kPhiSpringFrontNmRad: 200000,
      kPhiSpringRearNmRad: 200000,
    });
    expect(r.flags.some((f) => f.code === "NEGATIVE_ARB_REQUIRED")).toBe(true);
  });
});
