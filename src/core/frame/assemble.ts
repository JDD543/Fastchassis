// core/frame/assemble — global K assembly, boundary conditions, solve K·u = F.
//
// MEDIUM RISK fix: the model is built in ONE SI system (m, N, Pa) — callers convert mm→m once at
// entry. Returns a `singular` flag (not NaN) when the structure is under-constrained (soft bay).

import type { Material, SectionProps } from "./section.ts";
import { globalStiffness, type Mat, type Vec3 } from "./element.ts";

export interface ElementDef {
  ni: number; // node index i
  nj: number; // node index j
  section: SectionProps;
  material: Material;
  rollDeg?: number;
}
export interface FrameModel {
  nodes: Vec3[]; // metres
  elements: ElementDef[];
}
export interface Load {
  dof: number; // global DOF = 6*node + (0..5)
  value: number;
}
export interface SolveResult {
  u: number[]; // full displacement vector (fixed DOFs = 0)
  singular: boolean;
}

const DOF_PER_NODE = 6;

/** Assemble the global stiffness matrix (6·nNodes square). */
export function assembleGlobalK(model: FrameModel): Mat {
  const n = model.nodes.length * DOF_PER_NODE;
  const K: Mat = Array.from({ length: n }, () => new Array<number>(n).fill(0));
  for (const e of model.elements) {
    const ke = globalStiffness(e.section, e.material, model.nodes[e.ni]!, model.nodes[e.nj]!, e.rollDeg ?? 0);
    const map: number[] = [];
    for (let d = 0; d < DOF_PER_NODE; d++) map.push(e.ni * DOF_PER_NODE + d);
    for (let d = 0; d < DOF_PER_NODE; d++) map.push(e.nj * DOF_PER_NODE + d);
    for (let i = 0; i < 12; i++) for (let j = 0; j < 12; j++) K[map[i]!]![map[j]!]! += ke[i]![j]!;
  }
  return K;
}

/** Dense Gaussian elimination with partial pivoting; null if singular. */
function gaussianSolve(A: Mat, b: number[]): number[] | null {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]!]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r]![c]!) > Math.abs(M[p]![c]!)) p = r;
    if (Math.abs(M[p]![c]!) < 1e-12) return null;
    [M[c], M[p]] = [M[p]!, M[c]!];
    const pivot = M[c]!;
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const row = M[r]!;
      const f = row[c]! / pivot[c]!;
      if (f === 0) continue;
      for (let k = c; k <= n; k++) row[k]! -= f * pivot[k]!;
    }
  }
  return M.map((row, i) => row[n]! / row[i]!);
}

/** Solve with the given fixed DOFs and applied loads. Returns the full u vector + singular flag. */
export function solve(K: Mat, fixedDofs: number[], loads: Load[]): SolveResult {
  const n = K.length;
  const fixed = new Set(fixedDofs);
  const free: number[] = [];
  for (let i = 0; i < n; i++) if (!fixed.has(i)) free.push(i);

  const Kff: Mat = free.map((r) => free.map((c) => K[r]![c]!));
  const F = free.map((dof) => {
    const ld = loads.find((l) => l.dof === dof);
    return ld ? ld.value : 0;
  });
  const uf = gaussianSolve(Kff, F);
  const u = new Array<number>(n).fill(0);
  if (!uf) return { u, singular: true };
  free.forEach((dof, i) => {
    u[dof] = uf[i]!;
  });
  return { u, singular: false };
}

/** Convenience: assemble + solve in one call. */
export function assembleAndSolve(model: FrameModel, fixedDofs: number[], loads: Load[]): SolveResult {
  return solve(assembleGlobalK(model), fixedDofs, loads);
}
