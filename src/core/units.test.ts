import { describe, it, expect } from "vitest";
import {
  mm,
  deg,
  kg,
  nmPerRad,
  weight,
  degToRad,
  radToDeg,
  mmToM,
  mToMm,
  nmPerRadToDeg,
  raw,
  GRAVITY,
  type M,
  type Rad,
  type N,
} from "./units.ts";

describe("units — compile-time brand safety", () => {
  it("rejects cross-unit assignment (mm ⊄ m, deg ⊄ rad, kg ⊄ N)", () => {
    // @ts-expect-error Mm is not assignable to M
    const _a: M = mm(5);
    // @ts-expect-error Deg is not assignable to Rad
    const _b: Rad = deg(90);
    // @ts-expect-error Kg is not assignable to N
    const _c: N = kg(10);
    // @ts-expect-error a plain number is not a branded Mm
    const _d: M = 5;
    void _a;
    void _b;
    void _c;
    void _d;
    expect(true).toBe(true);
  });
});

describe("units — runtime converters", () => {
  it("weight() is the kg→N bridge (mass·g)", () => {
    expect(raw(weight(kg(100)))).toBeCloseTo(980.665, 9);
    expect(GRAVITY).toBe(9.80665);
  });

  it("degToRad / radToDeg round-trip", () => {
    expect(raw(degToRad(deg(180)))).toBeCloseTo(Math.PI, 12);
    expect(raw(radToDeg(degToRad(deg(37))))).toBeCloseTo(37, 12);
  });

  it("mmToM / mToMm", () => {
    expect(raw(mmToM(mm(1570)))).toBe(1.57);
    expect(raw(mToMm(mmToM(mm(2475))))).toBeCloseTo(2475, 9);
  });

  it("nmPerRadToDeg scales by π/180", () => {
    expect(raw(nmPerRadToDeg(nmPerRad(1)))).toBeCloseTo(Math.PI / 180, 12);
  });
});
