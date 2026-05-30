// core/solver — Levenberg–Marquardt target matcher (typed port of v0.9).
//
// Moves the FREE hardpoint coordinates to hit enabled metric targets, never touching locked
// points. Tests assert OUTCOMES (metrics within tolerance, reachability, box constraint, error
// paths) — never exact solved coordinates (iteration-path/JIT dependent), per PLAN §5.8.

import { clone } from "./vec.ts";
import { get, ORDER, type CornerType, type Hardpoints, type Locks, type PointKey } from "./geometry.ts";
import { metricsAll } from "./metrics.ts";
import type { KinematicsCtx } from "./types.ts";

export type MetricKey =
  | "camber" | "toe" | "caster" | "kpi" | "scrub" | "rcH"
  | "camberGain" | "bumpSteer" | "ack" | "antiDive" | "antiSquat";

export interface TargetDef {
  key: MetricKey;
  label: string;
  unit: string;
}
export const TARGETS: TargetDef[] = [
  { key: "camber", label: "Static camber", unit: "°" },
  { key: "toe", label: "Static toe", unit: "°" },
  { key: "caster", label: "Caster", unit: "°" },
  { key: "kpi", label: "KPI", unit: "°" },
  { key: "scrub", label: "Scrub radius", unit: "mm" },
  { key: "rcH", label: "Roll-centre height", unit: "mm" },
  { key: "camberGain", label: "Camber gain", unit: "°/cm" },
  { key: "bumpSteer", label: "Bump steer", unit: "°/cm" },
  { key: "ack", label: "Ackermann", unit: "%" },
  { key: "antiDive", label: "Anti-dive", unit: "%" },
  { key: "antiSquat", label: "Anti-squat", unit: "%" },
];

export const TOL: Record<MetricKey, number> = {
  camber: 0.1, toe: 0.05, caster: 0.2, kpi: 0.2, scrub: 2, rcH: 5,
  camberGain: 0.1, bumpSteer: 0.02, ack: 5, antiDive: 5, antiSquat: 5,
};

/** Which hardpoints each metric depends on (gates solver reachability). */
export const DEP: Record<MetricKey, (t: CornerType) => PointKey[]> = {
  camber: () => ["spinTip", "WC"],
  toe: () => ["spinTip", "WC"],
  caster: (t) => (t === "dw" ? ["LBJ", "UBJ", "WC"] : ["LBJ", "T", "WC"]),
  kpi: (t) => (t === "dw" ? ["LBJ", "UBJ"] : ["LBJ", "T"]),
  scrub: (t) => (t === "dw" ? ["LBJ", "UBJ", "WC"] : ["LBJ", "T", "WC"]),
  rcH: (t) => (t === "dw" ? ["LBJ", "UBJ", "Lf", "Lr", "Uf", "Ur", "WC"] : ["LBJ", "Cf", "Cr", "T", "WC"]),
  camberGain: (t) => (t === "dw" ? ["LBJ", "UBJ", "Lf", "Lr", "Uf", "Ur"] : ["LBJ", "Cf", "Cr", "T"]),
  bumpSteer: (t) =>
    t === "dw" ? ["Ri", "Ro", "LBJ", "UBJ", "Lf", "Lr", "Uf", "Ur"] : ["Ri", "Ro", "LBJ", "Cf", "Cr", "T"],
  ack: (t) => (t === "dw" ? ["LBJ", "Ro", "UBJ", "Ri"] : ["LBJ", "Ro", "T", "Ri"]),
  antiDive: (t) => (t === "dw" ? ["LBJ", "UBJ", "Lf", "Lr", "Uf", "Ur", "WC"] : ["LBJ", "Cf", "Cr", "T", "WC"]),
  antiSquat: (t) => (t === "dw" ? ["LBJ", "UBJ", "Lf", "Lr", "Uf", "Ur", "WC"] : ["LBJ", "Cf", "Cr", "T", "WC"]),
};

export const reachable = (key: MetricKey, type: CornerType, locks: Locks): boolean =>
  DEP[key](type).some((k) => ORDER[type].includes(k) && !locks[k]);

/** Gaussian elimination with partial pivoting. Returns null if singular. */
export function solveLin(A: number[][], b: number[]): number[] | null {
  const n = b.length;
  const M = A.map((r, i) => [...r, b[i]!]);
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
      for (let k = c; k <= n; k++) row[k]! -= f * pivot[k]!;
    }
  }
  // Fully reduced: row i has its pivot at column i, rhs at column n.
  return M.map((row, i) => row[n]! / row[i]!);
}

export interface FreeCoord {
  k: PointKey;
  i: 0 | 1 | 2;
}
export interface SolveTarget {
  key: MetricKey;
  value: number;
}
export interface SolveReportRow {
  key: MetricKey;
  target: number;
  got: number | null;
  within: boolean;
}
export interface SolveResult {
  hp?: Hardpoints;
  report?: SolveReportRow[];
  rms?: number;
  error?: string;
}

export function lmSolve(
  hp0: Hardpoints,
  type: CornerType,
  ctx: KinematicsCtx,
  free: FreeCoord[],
  targets: SolveTarget[],
): SolveResult {
  const x0 = free.map((v) => get(hp0, v.k)[v.i]);
  let x = x0.slice();
  const box = 200;
  const apply = (xx: number[]): Hardpoints => {
    const hp = clone(hp0) as unknown as Record<string, number[]>;
    free.forEach((v, j) => {
      hp[v.k]![v.i] = xx[j]!;
    });
    return hp as unknown as Hardpoints;
  };
  const evalx = (xx: number[]): number[] | null => {
    let m: Record<string, number | null>;
    try {
      m = metricsAll(apply(xx), type, ctx) as unknown as Record<string, number | null>;
    } catch {
      return null;
    }
    const r: number[] = [];
    for (const t of targets) {
      const v = m[t.key];
      if (v == null || isNaN(v)) return null;
      r.push((v - t.value) / TOL[t.key]);
    }
    return r;
  };
  const cost = (r: number[]): number => r.reduce((s, v) => s + v * v, 0);

  let r = evalx(x);
  if (!r) return { error: "Starting geometry is invalid for these targets." };
  let C = cost(r);
  let lambda = 1e-2;

  for (let it = 0; it < 80; it++) {
    const n = x.length;
    const m = targets.length;
    const J: number[][] = Array.from({ length: m }, () => new Array<number>(n).fill(0));
    for (let j = 0; j < n; j++) {
      const xp = x.slice();
      xp[j]! += 1;
      const xm = x.slice();
      xm[j]! -= 1;
      const rp = evalx(xp);
      const rm = evalx(xm);
      if (rp && rm) for (let i = 0; i < m; i++) J[i]![j] = (rp[i]! - rm[i]!) / 2;
      else if (rp) for (let i = 0; i < m; i++) J[i]![j] = rp[i]! - r[i]!;
      else if (rm) for (let i = 0; i < m; i++) J[i]![j] = r[i]! - rm[i]!;
    }
    const JtJ: number[][] = Array.from({ length: n }, () => new Array<number>(n).fill(0));
    const Jtr: number[] = new Array<number>(n).fill(0);
    for (let a = 0; a < n; a++) {
      for (let b = 0; b < n; b++) {
        let s = 0;
        for (let i = 0; i < m; i++) s += J[i]![a]! * J[i]![b]!;
        JtJ[a]![b] = s;
      }
      let s = 0;
      for (let i = 0; i < m; i++) s += J[i]![a]! * r[i]!;
      Jtr[a] = s;
    }
    let improved = false;
    for (let tr = 0; tr < 12; tr++) {
      const Aug = JtJ.map((row, a) => row.map((v, b) => v + (a === b ? lambda + 1e-9 : 0)));
      const dx = solveLin(Aug, Jtr.map((v) => -v));
      if (!dx) {
        lambda *= 4;
        continue;
      }
      const xn = x.map((v, j) => Math.max(x0[j]! - box, Math.min(x0[j]! + box, v + dx[j]!)));
      const rn = evalx(xn);
      if (rn) {
        const Cn = cost(rn);
        if (Cn < C - 1e-9) {
          x = xn;
          r = rn;
          C = Cn;
          lambda = Math.max(lambda / 3, 1e-9);
          improved = true;
          break;
        }
      }
      lambda *= 4;
    }
    if (!improved) break;
    if (Math.sqrt(C / targets.length) < 1e-3) break;
  }

  const mF = metricsAll(apply(x), type, ctx) as unknown as Record<string, number | null>;
  return {
    hp: apply(x),
    report: targets.map((t) => ({
      key: t.key,
      target: t.value,
      got: mF[t.key] ?? null,
      within: mF[t.key] != null && Math.abs(mF[t.key]! - t.value) < TOL[t.key],
    })),
    rms: Math.sqrt(C / targets.length),
  };
}
