import { describe, it, expect } from "vitest";
import { STRUT, DW, type CornerType, type Corner, type Hardpoints } from "./geometry.ts";
import { makeSolver, staticMetrics, sweep } from "./kinematics.ts";
import goldensJson from "./__fixtures__/goldens.json";

interface StaticG {
  kpi: number; caster: number; scrub: number; trail: number; camber: number; toe: number;
}
interface ConfigG {
  static: StaticG;
  sweep: { bsGrad: number | null; rowCount: number; rows: { travel: number; camber: number; toe: number; rcH: number | null; halftrack: number }[] };
}
const G = goldensJson as unknown as { configs: Record<string, ConfigG> };

const hpFor = (type: CornerType, corner: Corner): Hardpoints => (type === "dw" ? DW : STRUT)[corner];
const HT = 785; // canonical ctx: track 1570 / 2

describe("kinematics — CORRECT tier (independent hand oracles)", () => {
  it("DW front static geometry derives by hand", () => {
    const m = staticMetrics(DW.front, "dw");
    // steer axis UBJ−LBJ = [0,-60,340]
    expect(m.kpi).toBeCloseTo((Math.atan2(60, 340) * 180) / Math.PI, 9); // 10.0080°
    expect(m.kpi).toBeCloseTo(10.008, 3);
    expect(m.caster).toBeCloseTo(0, 9); // axis has no x-component
    expect(m.trail).toBeCloseTo(0, 9);
    expect(m.scrub).toBeCloseTo(23.5294, 3);
  });

  it("strut front static geometry derives by hand", () => {
    const m = staticMetrics(STRUT.front, "strut");
    expect(m.kpi).toBeCloseTo(11.8024, 3);
    expect(m.caster).toBeCloseTo(1.2825, 3);
    expect(m.scrub).toBeCloseTo(8.6567, 3);
    expect(m.trail).toBeCloseTo(8.3582, 3);
  });

  it("roll-centre height at static (rcH at travel 0)", () => {
    expect(makeSolver(STRUT.front, "strut", HT).solve(0, 0).rcH).toBeCloseTo(82.8455, 3);
    expect(makeSolver(DW.front, "dw", HT).solve(0, 0).rcH).toBeCloseTo(15.1807, 3);
  });
});

describe("kinematics — FIDELITY tier (reproduces v0.9 prototype goldens)", () => {
  const TYPES: CornerType[] = ["strut", "dw"];
  const CORNERS: Corner[] = ["front", "rear"];

  for (const type of TYPES)
    for (const corner of CORNERS) {
      const key = `${type}.${corner}`;
      it(`${key}: staticMetrics matches golden`, () => {
        const m = staticMetrics(hpFor(type, corner), type) as unknown as Record<string, number>;
        const g = G.configs[key]!.static as unknown as Record<string, number>;
        for (const f of ["kpi", "caster", "scrub", "trail", "camber", "toe"]) {
          expect(m[f]!).toBeCloseTo(g[f]!, 9);
        }
      });

      it(`${key}: sweep reproduces golden rows at shared travels`, () => {
        const rows = sweep(hpFor(type, corner), type, HT).rows;
        const gRows = G.configs[key]!.sweep.rows;
        const byTravel = new Map(rows.map((r) => [r.travel, r]));
        let overlap = 0;
        for (const g of gRows) {
          const r = byTravel.get(g.travel);
          if (!r) continue;
          overlap++;
          expect(r.camber).toBeCloseTo(g.camber, 2);
          expect(r.toe).toBeCloseTo(g.toe, 2);
          expect(r.halftrack).toBeCloseTo(g.halftrack, 1);
          if (g.rcH != null && r.rcH != null) expect(r.rcH).toBeCloseTo(g.rcH, 0);
        }
        // integer-indexed sweep must still cover the bulk of the golden travel range
        expect(overlap).toBeGreaterThanOrEqual(Math.min(gRows.length, 30));
      });
    }
});
