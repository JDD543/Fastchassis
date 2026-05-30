// core/frame/element — 12-DOF Euler-Bernoulli beam element: local stiffness, local→global
// transform, global stiffness. Implements the FULL per-plane bending block {12EI/L³, 6EI/L²,
// 4EI/L, 2EI/L} (MEDIUM fix) plus EA/L axial and GJ/L torsion. Shear neglected (slender tubes).
// Ref: standard 3D frame element (Przemieniecki / McGuire). SI (m, N, Pa).
//
// DOF order per node: [u, v, w, θx, θy, θz]; element = [node_i(0..5), node_j(6..11)].

import type { Material } from "./section.ts";
import type { SectionProps } from "./section.ts";

export type Vec3 = readonly [number, number, number];
export type Mat = number[][];

const zeros = (n: number): Mat => Array.from({ length: n }, () => new Array<number>(n).fill(0));

/** 12×12 local stiffness matrix. */
export function localStiffness(s: SectionProps, mat: Material, L: number): Mat {
  const K = zeros(12);
  const EA = (mat.E_Pa * s.A_m2) / L;
  const GJ = (mat.G_Pa * s.J_m4) / L;
  const set = (i: number, j: number, v: number) => {
    K[i]![j] = v;
    K[j]![i] = v;
  };
  // axial (u: 0,6)
  set(0, 0, EA);
  set(6, 6, EA);
  set(0, 6, -EA);
  // torsion (θx: 3,9)
  set(3, 3, GJ);
  set(9, 9, GJ);
  set(3, 9, -GJ);
  // bending about z (v: 1,7 ; θz: 5,11) — uses Iz
  const ez = mat.E_Pa * s.Iz_m4;
  const z12 = (12 * ez) / L ** 3;
  const z6 = (6 * ez) / L ** 2;
  const z4 = (4 * ez) / L;
  const z2 = (2 * ez) / L;
  set(1, 1, z12);
  set(7, 7, z12);
  set(1, 7, -z12);
  set(1, 5, z6);
  set(1, 11, z6);
  set(5, 7, -z6);
  set(7, 11, -z6);
  set(5, 5, z4);
  set(11, 11, z4);
  set(5, 11, z2);
  // bending about y (w: 2,8 ; θy: 4,10) — uses Iy (note the sign pattern for w↔θy coupling)
  const ey = mat.E_Pa * s.Iy_m4;
  const y12 = (12 * ey) / L ** 3;
  const y6 = (6 * ey) / L ** 2;
  const y4 = (4 * ey) / L;
  const y2 = (2 * ey) / L;
  set(2, 2, y12);
  set(8, 8, y12);
  set(2, 8, -y12);
  set(2, 4, -y6);
  set(2, 10, -y6);
  set(4, 8, y6);
  set(8, 10, y6);
  set(4, 4, y4);
  set(10, 10, y4);
  set(4, 10, y2);
  return K;
}

const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const norm = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);
const unit = (a: Vec3): Vec3 => {
  const n = norm(a) || 1;
  return [a[0] / n, a[1] / n, a[2] / n];
};

/** 3×3 direction-cosine matrix (rows = local axes in global coords), with optional roll about x'. */
export function rotation(p0: Vec3, p1: Vec3, rollDeg = 0): Mat {
  const X = unit(sub(p1, p0));
  const ref: Vec3 = Math.abs(X[2]) > 0.999 ? [0, 1, 0] : [0, 0, 1]; // avoid degeneracy for vertical members
  let Y = unit(cross(ref, X));
  let Z = cross(X, Y);
  if (rollDeg !== 0) {
    const r = (rollDeg * Math.PI) / 180;
    const c = Math.cos(r);
    const s = Math.sin(r);
    const Yr: Vec3 = [Y[0] * c + Z[0] * s, Y[1] * c + Z[1] * s, Y[2] * c + Z[2] * s];
    const Zr: Vec3 = [-Y[0] * s + Z[0] * c, -Y[1] * s + Z[1] * c, -Y[2] * s + Z[2] * c];
    Y = Yr;
    Z = Zr;
  }
  return [
    [X[0], X[1], X[2]],
    [Y[0], Y[1], Y[2]],
    [Z[0], Z[1], Z[2]],
  ];
}

/** 12×12 transform T from a 3×3 rotation, block-diagonal ×4. */
export function transform(R: Mat): Mat {
  const T = zeros(12);
  for (let blk = 0; blk < 4; blk++)
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) T[blk * 3 + i]![blk * 3 + j] = R[i]![j]!;
  return T;
}

export function matmul(A: Mat, B: Mat): Mat {
  const n = A.length;
  const m = B[0]!.length;
  const k = B.length;
  const C = Array.from({ length: n }, () => new Array<number>(m).fill(0));
  for (let i = 0; i < n; i++) for (let p = 0; p < k; p++) {
    const aip = A[i]![p]!;
    if (aip === 0) continue;
    for (let j = 0; j < m; j++) C[i]![j]! += aip * B[p]![j]!;
  }
  return C;
}
export function transpose(A: Mat): Mat {
  const n = A.length;
  const m = A[0]!.length;
  const T = Array.from({ length: m }, () => new Array<number>(n).fill(0));
  for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) T[j]![i] = A[i]![j]!;
  return T;
}

/** Global-frame element stiffness Kg = Tᵀ·k·T. */
export function globalStiffness(s: SectionProps, mat: Material, p0: Vec3, p1: Vec3, rollDeg = 0): Mat {
  const L = norm(sub(p1, p0));
  const k = localStiffness(s, mat, L);
  const T = transform(rotation(p0, p1, rollDeg));
  return matmul(matmul(transpose(T), k), T);
}
