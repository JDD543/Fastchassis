import { describe, it, expect } from "vitest";
import { STRUT, DW, type CornerType, type Corner, type Hardpoints } from "./geometry.ts";
import {
  sideIC,
  metricsAll,
  ackermannStatic,
  ackermannDynamic,
  pitchGradientSprings,
  antiEffRequired,
  type PitchInput,
} from "./metrics.ts";
import { mm } from "./units.ts";
import type { KinematicsCtx } from "./types.ts";
import goldensJson from "./__fixtures__/goldens.json";

interface ConfigG {
  metricsAll: Record<string, number | null>;
  sideIC: [number, number] | null;
  ackStatic: { pct: number | null; Y0: number | null; Xconv: number | null };
}
const G = goldensJson as unknown as { configs: Record<string, ConfigG> };

const hpFor = (type: CornerType, corner: Corner): Hardpoints => (type === "dw" ? DW : STRUT)[corner];
// canonical ctx — brakeBiasF as a FRACTION (0.65), matching the generator's brakeBiasF/100.
const ctxFor = (track: number): KinematicsCtx => ({
  hT: mm(track / 2),
  wheelbase: mm(2530),
  track: mm(track),
  cogH: mm(300),
  brakeBiasF: 0.65,
});

describe("metrics — CORRECT tier", () => {
  it("pitch gradient: independent hand example (§8 corrected closed form)", () => {
    const p: PitchInput = { W_N: 7500, h_m: 0.3, a_m: 1.4421, c_m: 1.0879, KrideFront_Npm: 44000, KrideRear_Npm: 52000 };
    const r = pitchGradientSprings(p);
    expect(r.kPitch).toBeCloseTo(153048, 0);
    expect(r.mPitchPerG).toBeCloseTo(2250, 6);
    expect(r.gradientDegPerG).toBeCloseTo(0.8423, 3); // deg/g, NOT rad — guards the ×180/π
    expect(antiEffRequired(1.2, p)).toBeCloseTo(-0.4246, 3); // negative ⇒ springs overshoot soft target
  });

  it("ackermannDynamic returns null below ~1.5° of steer", () => {
    expect(ackermannDynamic(0.5, 0.4, 2530, 1570)).toBeNull();
  });
});

describe("metrics — FIX-PENDING (corrected sign; do NOT lock the old buggy value)", () => {
  it("anti-Ackermann (outer steers MORE) reads NEGATIVE; pro-Ackermann positive", () => {
    const pro = ackermannDynamic(6, 4, 2530, 1570); // inner steers more
    const anti = ackermannDynamic(4, 6, 2530, 1570); // outer steers more
    expect(pro).toBeGreaterThan(0);
    expect(anti).toBeLessThan(0);
    // symmetric magnitude about the swap
    expect(pro).toBeCloseTo(-anti!, 9);
  });

  it("static Ackermann on the donor-locked DW front is negative (anti)", () => {
    const a = ackermannStatic(DW.front, "dw", 2530, 785);
    expect(a.pct!).toBeLessThan(0);
    expect(a.pct!).toBeCloseTo(-57.106, 2);
  });
});

describe("metrics — FIDELITY tier (reproduces v0.9 goldens)", () => {
  const TYPES: CornerType[] = ["strut", "dw"];
  const CORNERS: Corner[] = ["front", "rear"];

  for (const type of TYPES)
    for (const corner of CORNERS) {
      const key = `${type}.${corner}`;
      it(`${key}: metricsAll matches golden`, () => {
        const m = metricsAll(hpFor(type, corner), type, ctxFor(1570)) as unknown as Record<string, number | null>;
        const g = G.configs[key]!.metricsAll;
        for (const f of Object.keys(g)) {
          if (g[f] == null) {
            expect(m[f]).toBeNull();
          } else {
            expect(m[f]!).toBeCloseTo(g[f]!, 6);
          }
        }
      });

      it(`${key}: sideIC and ackermannStatic.pct match golden`, () => {
        const ic = sideIC(hpFor(type, corner), type);
        const g = G.configs[key]!;
        if (g.sideIC == null) {
          expect(ic).toBeNull();
        } else {
          expect(ic![0]).toBeCloseTo(g.sideIC[0], 4);
          expect(ic![1]).toBeCloseTo(g.sideIC[1], 4);
        }
        const pct = ackermannStatic(hpFor(type, corner), type, 2530, 785).pct;
        expect(pct!).toBeCloseTo(g.ackStatic.pct!, 6);
      });
    }
});
