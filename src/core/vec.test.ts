import { describe, it, expect } from "vitest";
import { sub, add, sc, dot, cross, norm, unit, rot, alignRot, lineX, newton, type Vec3 } from "./vec.ts";

const close = (a: number, b: number, p = 12) => expect(a).toBeCloseTo(b, p);

describe("vec — CORRECT tier (hand/textbook oracles)", () => {
  it("basic ops", () => {
    expect(sub([1, 2, 3], [0, 1, 1])).toEqual([1, 1, 2]);
    expect(add([1, 2, 3], [1, 1, 1])).toEqual([2, 3, 4]);
    expect(sc([1, 2, 3], 2)).toEqual([2, 4, 6]);
    expect(dot([1, 0, 0], [0, 1, 0])).toBe(0);
    expect(dot([1, 2, 3], [1, 2, 3])).toBe(14);
  });

  it("cross of basis vectors and norm", () => {
    expect(cross([1, 0, 0], [0, 1, 0])).toEqual([0, 0, 1]);
    expect(norm([3, 4, 0])).toBe(5);
    const u = unit([0, 3, 0]);
    expect(u).toEqual([0, 1, 0]);
  });

  it("rot about +z by π/2 maps +x → +y and preserves norm", () => {
    const p: Vec3 = [1, 0, 0];
    const r = rot(p, [0, 0, 0], [0, 0, 1], Math.PI / 2);
    close(r[0], 0);
    close(r[1], 1);
    close(r[2], 0);
    close(norm(r), 1);
  });

  it("alignRot of parallel vectors returns p unchanged (sn < eps branch)", () => {
    const p: Vec3 = [3, 1, 4];
    expect(alignRot(p, [0, 0, 0], [0, 0, 1], [0, 0, 1])).toEqual(p);
  });

  it("alignRot takes a point's frame from u0 onto u", () => {
    // rotating frame +x→+y should carry the point [1,0,0] to ~[0,1,0]
    const r = alignRot([1, 0, 0], [0, 0, 0], [1, 0, 0], [0, 1, 0]);
    close(r[0], 0);
    close(r[1], 1);
    close(r[2], 0);
  });

  it("lineX crossing matches hand value; parallel → null", () => {
    // x-axis vs vertical line at x=2 → (2,0)
    const p = lineX([0, 0], [1, 0], [2, -1], [2, 1]);
    expect(p).not.toBeNull();
    close(p![0], 2);
    close(p![1], 0);
    expect(lineX([0, 0], [1, 0], [0, 1], [1, 1])).toBeNull();
  });
});

describe("vec — newton convergence flag (regression guard for the silent-failure bug)", () => {
  it("solves x² − 2 = 0 → √2, converged", () => {
    const r = newton((x) => x * x - 2, 1);
    close(r.x, Math.SQRT2, 6);
    expect(r.converged).toBe(true);
    expect(r.residual).toBeLessThan(1e-8);
  });

  it("reports NOT converged when no root exists (f = x² + 1)", () => {
    const r = newton((x) => x * x + 1, 1);
    expect(r.converged).toBe(false);
    expect(r.residual).toBeGreaterThan(0);
  });
});
