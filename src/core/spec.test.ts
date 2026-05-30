import { describe, it, expect } from "vitest";
import {
  cg,
  axleLoads,
  sprungSplit,
  inertias,
  wheelbaseMinimum,
  cgHeightFromLift,
  derive,
  validate,
  DEFAULT_SPEC,
  type MassItem,
} from "./spec.ts";
import { raw } from "./units.ts";

const item = (massKg: number, x: number, y: number, z: number, sprungFraction = 1): MassItem => ({
  name: "m",
  massKg,
  x,
  y,
  z,
  bound: "fixed",
  sprungFraction,
});

describe("spec — CG and axle loads (CORRECT tier)", () => {
  it("cg of two equal masses is the midpoint", () => {
    const c = cg([item(100, 0, 0, 200), item(100, 2000, 0, 400)]);
    expect(c.x).toBe(1000);
    expect(c.z).toBe(300);
    expect(c.totalMassKg).toBe(200);
  });

  it("%front = c/L; a symmetric car at mid-wheelbase is 50%", () => {
    const a = axleLoads([item(100, 0, 0, 300), item(100, 2000, 0, 300)], 2000);
    expect(a.frontPct).toBeCloseTo(50, 9);
    expect(raw(a.frontN)).toBeCloseTo(raw(a.rearN), 6);
  });

  it("CG toward the front gives >50% front", () => {
    // single mass 500mm behind front axle, L=2000 → c=1500, %front=75
    const a = axleLoads([item(100, 500, 0, 300)], 2000);
    expect(a.frontPct).toBeCloseTo(75, 9);
  });
});

describe("spec — inertias (CORRECT tier)", () => {
  it("two ±r point masses on x: Izz uses x²+y², Iyy uses x²+z²", () => {
    // masses at x=±1000mm (=±1m) about their own CG, y=z=0
    const its = [item(50, 0, 0, 0), item(50, 2000, 0, 0)]; // CG at x=1000
    const I = inertias(its);
    // each mass 1 m from CG on x → Izz = Iyy = Σ m·r² = 50·1 + 50·1 = 100
    expect(raw(I.Izz)).toBeCloseTo(100, 9);
    expect(raw(I.Iyy)).toBeCloseTo(100, 9);
  });

  it("lateral spread loads Izz (x²+y²) but not Iyy beyond x", () => {
    const its = [item(50, 1000, -1000, 0), item(50, 1000, 1000, 0)]; // CG x=1000,y=0
    const I = inertias(its);
    expect(raw(I.Izz)).toBeCloseTo(100, 9); // y=±1m
    expect(raw(I.Iyy)).toBeCloseTo(0, 9); // no x or z spread about CG
  });
});

describe("spec — CG-by-lift (§4 corrected formula)", () => {
  it("matches an independent hand computation", () => {
    // h = 0.3 + 200·2.5 / (10000·tan(asin(0.4/2.5)))
    const h = cgHeightFromLift({ hAxleM: 0.3, deltaWRearN: 200, wheelbaseM: 2.5, totalWeightN: 10000, liftH_M: 0.4 });
    const expected = 0.3 + (200 * 2.5) / (10000 * Math.tan(Math.asin(0.4 / 2.5)));
    expect(h).toBeCloseTo(expected, 12);
    expect(h).toBeCloseTo(0.60846, 4);
  });
});

describe("spec — sprung/unsprung split", () => {
  it("closure: sprung + unsprung = total mass", () => {
    const its = [item(400, 1000, 0, 300, 1), item(60, 0, 0, 310, 0), item(64, 2000, 0, 310, 0)];
    const s = sprungSplit(its, 2000);
    expect(s.sprungMassKg + s.unsprungMassKg).toBeCloseTo(524, 9);
    expect(s.sprungMassKg).toBeCloseTo(400, 9);
    expect(s.unsprungMassKg).toBeCloseTo(124, 9);
    expect(s.frontUnsprungAxleKg).toBeCloseTo(60, 9);
    expect(s.rearUnsprungAxleKg).toBeCloseTo(64, 9);
  });

  it("half-sprung items contribute to both", () => {
    const s = sprungSplit([item(100, 1000, 0, 300, 0.5)], 2000);
    expect(s.sprungMassKg).toBeCloseTo(50, 9);
    expect(s.unsprungMassKg).toBeCloseTo(50, 9);
  });
});

describe("spec — wheelbase minimum & validate", () => {
  it("wheelbaseMinimum sums the stack-up", () => {
    expect(wheelbaseMinimum(DEFAULT_SPEC.stackUp)).toBe(2450);
  });

  it("DEFAULT_SPEC wheelbase (2475) clears its package minimum (2450)", () => {
    const d = derive(DEFAULT_SPEC);
    expect(d.wheelbasePackageOk).toBe(true);
    expect(d.wheelbaseMinMm).toBe(2450);
  });

  it("validate flags an out-of-band CG height", () => {
    const bad = { ...DEFAULT_SPEC, targets: { ...DEFAULT_SPEC.targets, cgHeight: { value: 400, cls: "PREFERENCE" as const, band: { min: 280, max: 340 } } } };
    const flags = validate(bad);
    expect(flags.some((f) => f.code === "CG_HEIGHT_OUT_OF_BAND")).toBe(true);
  });

  it("DEFAULT_SPEC has equal F/R track → no TRACK_FR_DIFFER, and a sensible derived CG", () => {
    expect(validate(DEFAULT_SPEC).some((f) => f.code === "TRACK_FR_DIFFER")).toBe(false);
    const d = derive(DEFAULT_SPEC);
    expect(d.cg.totalMassKg).toBeGreaterThan(700);
    expect(d.cg.totalMassKg).toBeLessThan(850);
    expect(d.axle.frontPct).toBeGreaterThan(35);
    expect(d.axle.frontPct).toBeLessThan(55);
  });
});
