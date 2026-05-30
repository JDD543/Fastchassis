// core/vec — pure 3D vector + numerical primitives (typed port of the v0.9 prototype).
//
// Operates on plain number tuples (NOT branded units — this is hot-loop math; re-brand at
// module boundaries). Values are kept byte-identical to the prototype so the kinematics
// goldens reproduce; magic-number epsilons are named but their VALUES are unchanged.

export type Vec3 = readonly [number, number, number];
export type Vec2 = readonly [number, number];

export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sc = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const norm = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);
export const unit = (a: Vec3): Vec3 => {
  const n = norm(a) || 1;
  return sc(a, 1 / n);
};

/** Rodrigues rotation of point `p` about axis `k` (unit) through angle `th` (rad), centre `O`. */
export function rot(p: Vec3, O: Vec3, k: Vec3, th: number): Vec3 {
  const r = sub(p, O);
  const c = Math.cos(th);
  const s = Math.sin(th);
  return add(O, add(add(sc(r, c), sc(cross(k, r), s)), sc(k, dot(k, r) * (1 - c))));
}

/** Rotate `p` about `O` by the rotation that takes unit vector `u0` onto unit vector `u`. */
export function alignRot(p: Vec3, O: Vec3, u0: Vec3, u: Vec3): Vec3 {
  let ax = cross(u0, u);
  const sn = norm(ax);
  const cs = dot(u0, u);
  if (sn < ALIGN_EPS) return p; // already parallel
  ax = sc(ax, 1 / sn);
  return rot(p, O, ax, Math.atan2(sn, cs));
}
const ALIGN_EPS = 1e-9;

export interface NewtonResult {
  x: number;
  converged: boolean;
  residual: number;
}
export interface NewtonOpts {
  iters?: number;
  tol?: number;
  clamp?: number;
  eps?: number;
}
/**
 * Clamped 1-D Newton solve of `f(x) = 0` from `x0`. Iteration is identical to the prototype
 * (so kinematics goldens reproduce); additionally reports whether it actually converged —
 * the prototype silently returned the last iterate, masking non-convergence (a real bug class).
 */
export function newton(f: (x: number) => number, x0: number, opts: NewtonOpts = {}): NewtonResult {
  const iters = opts.iters ?? 60;
  const tol = opts.tol ?? 1e-8;
  const clamp = opts.clamp ?? 0.3;
  const eps = opts.eps ?? 1e-4;
  let x = x0;
  for (let i = 0; i < iters; i++) {
    const F = f(x);
    const dF = (f(x + eps) - F) / eps;
    if (Math.abs(dF) < 1e-12) break;
    let st = F / dF;
    st = Math.max(-clamp, Math.min(clamp, st));
    x -= st;
    if (Math.abs(F) < tol) break;
  }
  const residual = Math.abs(f(x));
  return { x, converged: residual < tol, residual };
}

/** Intersection of line (p1,p2) with line (p3,p4) in 2D; null if (near) parallel. */
export function lineX(p1: Vec2, p2: Vec2, p3: Vec2, p4: Vec2): Vec2 | null {
  const d1: Vec2 = [p2[0] - p1[0], p2[1] - p1[1]];
  const d2: Vec2 = [p4[0] - p3[0], p4[1] - p3[1]];
  const den = d1[0] * d2[1] - d1[1] * d2[0];
  if (Math.abs(den) < ALIGN_EPS) return null;
  const t = ((p3[0] - p1[0]) * d2[1] - (p3[1] - p1[1]) * d2[0]) / den;
  return [p1[0] + t * d1[0], p1[1] + t * d1[1]];
}

/** Deep clone of a plain JSON-able structure (hardpoint sets, etc.). */
export function clone<T>(o: T): T {
  return JSON.parse(JSON.stringify(o)) as T;
}
