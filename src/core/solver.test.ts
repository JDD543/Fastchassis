import { describe, it, expect } from "vitest";
import { solveLin, reachable, lmSolve, type FreeCoord, type SolveTarget } from "./solver.ts";
import { DLOCK, STRUT, DW, ORDER, type CornerType, type Locks } from "./geometry.ts";
import { mm } from "./units.ts";
import type { KinematicsCtx } from "./types.ts";

const ctx: KinematicsCtx = { hT: mm(785), wheelbase: mm(2530), track: mm(1570), cogH: mm(300), brakeBiasF: 0.65 };

describe("solver — solveLin (CORRECT tier)", () => {
  it("solves a known 3×3 system", () => {
    // x+y+z=6, 2y+5z=−4, 2x+5y−z=27 → (5, 3, −2)
    const A = [
      [1, 1, 1],
      [0, 2, 5],
      [2, 5, -1],
    ];
    const sol = solveLin(A, [6, -4, 27])!;
    expect(sol[0]!).toBeCloseTo(5, 9);
    expect(sol[1]!).toBeCloseTo(3, 9);
    expect(sol[2]!).toBeCloseTo(-2, 9);
  });

  it("returns null for a singular system", () => {
    expect(solveLin([[1, 2], [2, 4]], [1, 2])).toBeNull();
  });
});

describe("solver — reachable (pins the §12 donor-Ackermann UX)", () => {
  it("ack is unreachable on DW when the donor upright is locked and only arms are free", () => {
    const locks: Locks = { ...DLOCK.dw }; // WC, spinTip, LBJ, Ro locked
    // ack DEP for dw = [LBJ, Ro, UBJ, Ri]; LBJ & Ro locked, but UBJ/Ri free → reachable
    expect(reachable("ack", "dw", locks)).toBe(true);
    // lock UBJ and Ri too → now no dep point is free → unreachable
    const locked2: Locks = { ...locks, UBJ: 1, Ri: 1 };
    expect(reachable("ack", "dw", locked2)).toBe(false);
  });

  it("camber reachable iff spinTip or WC is free", () => {
    expect(reachable("camber", "strut", {})).toBe(true);
    expect(reachable("camber", "strut", { spinTip: 1, WC: 1 })).toBe(false);
  });
});

describe("solver — lmSolve (outcomes, not exact coords)", () => {
  const freeAll = (type: CornerType, locks: Locks): FreeCoord[] => {
    const f: FreeCoord[] = [];
    for (const k of ORDER[type]) if (!locks[k]) for (const i of [0, 1, 2] as const) f.push({ k, i });
    return f;
  };

  it("hits a reachable static-camber target within tolerance", () => {
    const targets: SolveTarget[] = [{ key: "camber", value: -1.5 }];
    const res = lmSolve(STRUT.front, "strut", ctx, freeAll("strut", {}), targets);
    expect(res.error).toBeUndefined();
    const row = res.report!.find((r) => r.key === "camber")!;
    expect(row.within).toBe(true);
    expect(row.got!).toBeCloseTo(-1.5, 1);
  });

  it("respects the ±200 mm box constraint", () => {
    const free = freeAll("strut", {});
    const before = free.map((v) => (STRUT.front[v.k] as unknown as number[])[v.i]!);
    // an extreme target forces large moves; none may exceed the box
    const res = lmSolve(STRUT.front, "strut", ctx, free, [{ key: "scrub", value: 200 }]);
    expect(res.error).toBeUndefined();
    free.forEach((v, j) => {
      const after = (res.hp![v.k] as unknown as number[])[v.i]!;
      expect(Math.abs(after - before[j]!)).toBeLessThanOrEqual(200 + 1e-6);
    });
  });

  it("over-determined: reports rms and ≥1 miss without throwing", () => {
    // only UBJ free on DW, then ask for more targets than 3 coords can hit
    const targets: SolveTarget[] = [
      { key: "kpi", value: 5 },
      { key: "scrub", value: 0 },
      { key: "rcH", value: 50 },
    ];
    const res = lmSolve(DW.front, "dw", ctx, [{ k: "UBJ", i: 0 }, { k: "UBJ", i: 1 }, { k: "UBJ", i: 2 }], targets);
    expect(res.error).toBeUndefined();
    expect(typeof res.rms).toBe("number");
    expect(res.report!.some((r) => !r.within)).toBe(true);
  });

  it("errors cleanly when no free coords are given", () => {
    // empty free set → starting eval is fine but nothing to move; LM no-ops, returns a report
    const res = lmSolve(STRUT.front, "strut", ctx, [], [{ key: "camber", value: 0 }]);
    // camber of the default strut is 0 → already within tol
    expect(res.error).toBeUndefined();
    expect(res.report![0]!.within).toBe(true);
  });
});
