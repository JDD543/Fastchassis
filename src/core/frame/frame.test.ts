import { describe, it, expect } from "vitest";
import { roundSection, rectSection, polarMoment, MATERIALS } from "./section.ts";
import { localStiffness, type Vec3 } from "./element.ts";
import { assembleGlobalK, assembleAndSolve, type FrameModel } from "./assemble.ts";
import { eulerBuckling, memberStress, torsionalStiffnessCouple, checkTorsional } from "./checks.ts";

const v3 = (x: number, y: number, z: number): Vec3 => [x, y, z];
const T45 = MATERIALS.T45;

describe("frame/section — HIGH fix: St-Venant J (CORRECT tier)", () => {
  it("round tube: J = 2I exactly; matches hand values", () => {
    const s = roundSection(0.03, 0.002);
    expect(s.A_m2 * 1e6).toBeCloseTo(175.93, 1); // mm²
    expect(s.Iz_m4 * 1e12).toBeCloseTo(17329, 0); // mm⁴
    expect(s.J_m4 / s.Iz_m4).toBeCloseTo(2, 12);
    expect(s.warningWarping).toBe(false);
  });

  it("square tube: Bredt J ≠ polar moment, and warping flagged", () => {
    const s = rectSection(0.04, 0.04, 0.002);
    expect(s.J_m4 * 1e12).toBeCloseTo(109744, -1); // mm⁴ (Bredt: 4·Am²·t/perim)
    expect(s.J_m4).not.toBeCloseTo(polarMoment(s), 12); // NOT I_p
    expect(s.J_m4).toBeLessThan(polarMoment(s));
    expect(s.warningWarping).toBe(true);
  });

  it("material sanity: G ≈ E/2.6", () => {
    expect(T45.G_Pa).toBeCloseTo(T45.E_Pa / 2.56, -10);
  });
});

describe("frame/element — local stiffness symmetry", () => {
  it("local 12×12 is symmetric", () => {
    const K = localStiffness(roundSection(0.03, 0.002), T45, 1);
    for (let i = 0; i < 12; i++) for (let j = 0; j < 12; j++) expect(K[i]![j]!).toBeCloseTo(K[j]![i]!, 9);
  });
  it("global assembled K is symmetric", () => {
    const model: FrameModel = { nodes: [v3(0, 0, 0), v3(1, 0, 0)], elements: [{ ni: 0, nj: 1, section: roundSection(0.03, 0.002), material: T45 }] };
    const K = assembleGlobalK(model);
    for (let i = 0; i < K.length; i++) for (let j = 0; j < K.length; j++) expect(K[i]![j]!).toBeCloseTo(K[j]![i]!, 6);
  });
});

describe("frame/assemble — analytic oracles (CORRECT tier)", () => {
  const s = roundSection(0.03, 0.002);
  const L = 1;
  const model: FrameModel = { nodes: [v3(0, 0, 0), v3(L, 0, 0)], elements: [{ ni: 0, nj: 1, section: s, material: T45 }] };
  const fixedRoot = [0, 1, 2, 3, 4, 5]; // node 0 fully fixed

  it("cantilever tip deflection = F·L³/(3·E·Iz)", () => {
    const F = 1000;
    const r = assembleAndSolve(model, fixedRoot, [{ dof: 6 * 1 + 1, value: F }]); // v at node 1
    const expected = (F * L ** 3) / (3 * T45.E_Pa * s.Iz_m4);
    expect(r.singular).toBe(false);
    expect(r.u[7]!).toBeCloseTo(expected, 6); // exact for a point-loaded Euler element
  });

  it("pure torsion twist = M·L/(G·J)", () => {
    const M = 100;
    const r = assembleAndSolve(model, fixedRoot, [{ dof: 6 * 1 + 3, value: M }]); // θx at node 1
    const expected = (M * L) / (T45.G_Pa * s.J_m4);
    expect(r.u[9]!).toBeCloseTo(expected, 9);
  });

  it("under-constrained structure is reported singular (not NaN)", () => {
    const r = assembleAndSolve(model, [], [{ dof: 7, value: 1000 }]); // no BCs
    expect(r.singular).toBe(true);
    expect(r.u.every((x) => x === 0)).toBe(true);
  });
});

describe("frame/assemble — Bredt-vs-polar regression (assembly level)", () => {
  it("square tube twist matches TL/(G·J_Bredt) and DIFFERS from TL/(G·I_polar)", () => {
    const s = rectSection(0.04, 0.04, 0.002);
    const L = 1;
    const M = 100;
    const model: FrameModel = { nodes: [v3(0, 0, 0), v3(L, 0, 0)], elements: [{ ni: 0, nj: 1, section: s, material: T45 }] };
    const r = assembleAndSolve(model, [0, 1, 2, 3, 4, 5], [{ dof: 9, value: M }]);
    const twistBredt = (M * L) / (T45.G_Pa * s.J_m4);
    const twistPolar = (M * L) / (T45.G_Pa * polarMoment(s));
    expect(r.u[9]!).toBeCloseTo(twistBredt, 9); // uses Bredt
    expect(Math.abs(r.u[9]! - twistPolar)).toBeGreaterThan(twistPolar * 0.1); // clearly NOT polar
  });
});

describe("frame/checks", () => {
  it("Euler buckling P_cr = π²EI/(Ke·L)²", () => {
    const s = roundSection(0.03, 0.002);
    expect(eulerBuckling(T45.E_Pa, s.Iz_m4, 0.5)).toBeCloseTo((Math.PI ** 2 * T45.E_Pa * s.Iz_m4) / 0.25, 3);
  });

  it("member stress σ = N/A + M/Z and yield SF", () => {
    const s = roundSection(0.03, 0.002);
    const r = memberStress({ axialN: 5000, momentNm: 50, A_m2: s.A_m2, Zmin_m3: s.Zmin_m3, yield_Pa: T45.yield_Pa });
    expect(r.sigma_Pa).toBeCloseTo(5000 / s.A_m2 + 50 / s.Zmin_m3, 3);
    expect(r.safetyFactor).toBeGreaterThan(1);
  });

  it("K_T couple method and tunability flag", () => {
    // T=F·t; θ=(δL+δR)/t; K_T = T/θ(deg). With F=1000, t=1.4, δ=±0.001 → θ small, K_T large
    const r = torsionalStiffnessCouple({ forceN: 1000, trackM: 1.4, deltaLeftM: 0.001, deltaRightM: 0.001 });
    expect(r.torqueNm).toBeCloseTo(1400, 6);
    expect(r.kTorsion_NmPerDeg).toBeGreaterThan(0);
    // below total roll stiffness → flagged
    expect(checkTorsional(1000, 1500).some((f) => f.code === "K_T_BELOW_ROLL_STIFFNESS")).toBe(true);
    // comfortably above 3× → no flag
    expect(checkTorsional(6000, 1500).length).toBe(0);
  });
});
