// core/kinematics — validated forward corner solvers (typed port of v0.9).
//
// Behaviour preserved to the prototype goldens. Adds (1) a convergence-checked newton (vec.ts),
// (2) the spring-IR curve in sweep (C8) — additive, does not touch the metric outputs the
// goldens lock. Owns rcFromIC (C4); core/metrics re-exports it.

import { add, alignRot, dot, lineX, newton, norm, rot, sc, sub, unit, type Vec2, type Vec3 } from "./vec.ts";
import { get, IR_LINK, UPK, type CornerType, type Hardpoints, type PointKey } from "./geometry.ts";

export interface CornerState {
  P: Partial<Record<PointKey, Vec3>>;
  travel: number;
  camber: number;
  toe: number;
  halftrack: number;
  rcH: number | null;
  steer: number;
  /** spring length at this position (mm) — basis for the IR curve */
  springLen: number;
}
export interface Solver {
  solve(th: number, dR: number): CornerState;
}

/** Roll-centre height: contact-patch→IC line crossing the vehicle centreline. */
export function rcFromIC(IC: Vec2 | null, WCy: number, hT: number): number | null {
  if (!IC) return null;
  const cp: Vec2 = [WCy, 0];
  const dd: Vec2 = [cp[0] - IC[0], cp[1] - IC[1]];
  if (Math.abs(dd[0]) < 1e-9) return null;
  return IC[1] + ((-hT - IC[0]) / dd[0]) * dd[1];
}

const RAD = 180 / Math.PI;

export function buildStrut(hp: Hardpoints, hT: number): Solver {
  const LBJ0 = get(hp, "LBJ");
  const Cf = get(hp, "Cf");
  const Cr = get(hp, "Cr");
  const ax = unit(sub(Cr, Cf));
  const c = add(Cf, sc(ax, dot(sub(LBJ0, Cf), ax)));
  const T = get(hp, "T");
  const u0 = unit(sub(T, LBJ0));
  const Lt = norm(sub(get(hp, "Ro"), get(hp, "Ri")));
  const WC0 = get(hp, "WC");
  const seat = get(hp, IR_LINK.strut.seat);
  const damperTop = get(hp, IR_LINK.strut.top);

  function solve(th: number, dR: number): CornerState {
    const LBJ = rot(LBJ0, c, ax, th);
    const u = unit(sub(T, LBJ));
    const tr = sub(LBJ, LBJ0);
    const b: Partial<Record<PointKey, Vec3>> = {};
    for (const k of UPK.strut) b[k] = add(alignRot(get(hp, k), LBJ0, u0, u), tr);
    const Ri = add(get(hp, "Ri"), [0, dR, 0]);
    const RoB = b.Ro as Vec3;
    const phi = newton((p) => norm(sub(rot(RoB, LBJ, u, p), Ri)) - Lt, 0).x;
    const P: Partial<Record<PointKey, Vec3>> = { LBJ };
    for (const k of UPK.strut) P[k] = rot(b[k] as Vec3, LBJ, u, phi);
    const WCp = P.WC as Vec3;
    const sp = unit(sub(P.spinTip as Vec3, WCp));
    const inner: Vec2 = [(Cf[1] + Cr[1]) / 2, (Cf[2] + Cr[2]) / 2];
    const uYZ: Vec2 = [u[1], u[2]];
    const perp: Vec2 = [-uYZ[1], uYZ[0]];
    const Tyz: Vec2 = [T[1], T[2]];
    const IC = lineX([LBJ[1], LBJ[2]], inner, Tyz, [Tyz[0] + perp[0], Tyz[1] + perp[1]]);
    const seatMoved = rot(seat, c, ax, th);
    return {
      P,
      travel: WCp[2] - WC0[2],
      camber: -Math.atan2(sp[2], sp[1]) * RAD,
      toe: Math.atan2(sp[0], sp[1]) * RAD,
      halftrack: WCp[1] - WC0[1],
      rcH: rcFromIC(IC, WCp[1], hT),
      steer: phi * RAD,
      springLen: norm(sub(damperTop, seatMoved)),
    };
  }
  return { solve };
}

export function buildDW(hp: Hardpoints, hT: number): Solver {
  const Lf = get(hp, "Lf");
  const Lr = get(hp, "Lr");
  const Uf = get(hp, "Uf");
  const Ur = get(hp, "Ur");
  const LBJ0 = get(hp, "LBJ");
  const UBJ0 = get(hp, "UBJ");
  const aL = unit(sub(Lr, Lf));
  const cL = add(Lf, sc(aL, dot(sub(LBJ0, Lf), aL)));
  const aU = unit(sub(Ur, Uf));
  const cU = add(Uf, sc(aU, dot(sub(UBJ0, Uf), aU)));
  const dUL = norm(sub(UBJ0, LBJ0));
  const n0 = unit(sub(UBJ0, LBJ0));
  const Lt = norm(sub(get(hp, "Ro"), get(hp, "Ri")));
  const WC0 = get(hp, "WC");
  const seat = get(hp, IR_LINK.dw.seat);
  const damperTop = get(hp, IR_LINK.dw.top);

  function solve(thL: number, dR: number): CornerState {
    const LBJ = rot(LBJ0, cL, aL, thL);
    const thU = newton((t) => norm(sub(rot(UBJ0, cU, aU, t), LBJ)) - dUL, thL).x;
    const UBJ = rot(UBJ0, cU, aU, thU);
    const np = unit(sub(UBJ, LBJ));
    const base = (X: Vec3): Vec3 => add(alignRot(X, LBJ0, n0, np), sub(LBJ, LBJ0));
    const Ri = add(get(hp, "Ri"), [0, dR, 0]);
    const RoB = base(get(hp, "Ro"));
    const phi = newton((p) => norm(sub(rot(RoB, LBJ, np, p), Ri)) - Lt, 0).x;
    const P: Partial<Record<PointKey, Vec3>> = {};
    for (const k of UPK.dw) P[k] = rot(base(get(hp, k)), LBJ, np, phi);
    const WCp = P.WC as Vec3;
    const sp = unit(sub(P.spinTip as Vec3, WCp));
    const lowIn: Vec2 = [(Lf[1] + Lr[1]) / 2, (Lf[2] + Lr[2]) / 2];
    const upIn: Vec2 = [(Uf[1] + Ur[1]) / 2, (Uf[2] + Ur[2]) / 2];
    const UBJp = P.UBJ as Vec3;
    const IC = lineX([LBJ[1], LBJ[2]], lowIn, [UBJp[1], UBJp[2]], upIn);
    const seatMoved = rot(seat, cL, aL, thL);
    return {
      P,
      travel: WCp[2] - WC0[2],
      camber: -Math.atan2(sp[2], sp[1]) * RAD,
      toe: Math.atan2(sp[0], sp[1]) * RAD,
      halftrack: WCp[1] - WC0[1],
      rcH: rcFromIC(IC, WCp[1], hT),
      steer: phi * RAD,
      springLen: norm(sub(damperTop, seatMoved)),
    };
  }
  return { solve };
}

export const makeSolver = (hp: Hardpoints, type: CornerType, hT = 785): Solver =>
  type === "dw" ? buildDW(hp, hT) : buildStrut(hp, hT);

export interface StaticMetrics {
  kpi: number;
  caster: number;
  scrub: number;
  trail: number;
  camber: number;
  toe: number;
}
export function staticMetrics(hp: Hardpoints, type: CornerType): StaticMetrics {
  const axis = type === "dw" ? sub(get(hp, "UBJ"), get(hp, "LBJ")) : sub(get(hp, "T"), get(hp, "LBJ"));
  const LBJ = get(hp, "LBJ");
  const WC = get(hp, "WC");
  const kpi = Math.atan2(-axis[1], axis[2]) * RAD;
  const caster = Math.atan2(-axis[0], axis[2]) * RAD;
  const t = (0 - LBJ[2]) / axis[2];
  const gy = LBJ[1] + t * axis[1];
  const gx = LBJ[0] + t * axis[0];
  const sp = unit(sub(get(hp, "spinTip"), WC));
  return {
    kpi,
    caster,
    scrub: WC[1] - gy,
    trail: gx - WC[0],
    camber: -Math.atan2(sp[2], sp[1]) * RAD,
    toe: Math.atan2(sp[0], sp[1]) * RAD,
  };
}

export interface SweepRow {
  travel: number;
  camber: number;
  toe: number;
  rcH: number | null;
  halftrack: number;
  /** installation ratio = spring displacement / wheel travel at this point (C8) */
  ir: number;
}
export interface SweepResult {
  rows: SweepRow[];
  /** near-static bump-steer gradient, deg per (mm of travel) */
  bsGrad: number | null;
}

/** Bump sweep. Iterates by integer index (determinism, PLAN §7), keeps |travel| < 65 mm. */
export function sweep(hp: Hardpoints, type: CornerType, hT: number): SweepResult {
  const { solve } = makeSolver(hp, type, hT);
  const raw: { travel: number; camber: number; toe: number; rcH: number | null; halftrack: number; springLen: number }[] = [];
  for (let i = 0; i <= 44; i++) {
    const th = (i - 22) * 0.01; // −0.22 … +0.22, integer-indexed (no float accumulation)
    const r = solve(th, 0);
    if (r.travel > -65 && r.travel < 65)
      raw.push({ travel: r.travel, camber: r.camber, toe: r.toe, rcH: r.rcH, halftrack: r.halftrack, springLen: r.springLen });
  }
  raw.sort((a, b) => a.travel - b.travel);

  // IR per row = |d(springLen)/d(travel)|, central difference on neighbours.
  const rows: SweepRow[] = raw.map((r, i) => {
    const lo = raw[Math.max(0, i - 1)]!;
    const hi = raw[Math.min(raw.length - 1, i + 1)]!;
    const dt = hi.travel - lo.travel;
    const ir = dt !== 0 ? Math.abs((hi.springLen - lo.springLen) / dt) : 0;
    return {
      travel: +r.travel.toFixed(1),
      camber: +r.camber.toFixed(3),
      toe: +r.toe.toFixed(3),
      rcH: r.rcH == null ? null : +r.rcH.toFixed(1),
      halftrack: +r.halftrack.toFixed(2),
      ir: +ir.toFixed(4),
    };
  });

  const near = rows.filter((r) => Math.abs(r.travel) < 20);
  let bs: number | null = null;
  if (near.length > 2) {
    const a = near[0]!;
    const b = near[near.length - 1]!;
    bs = (b.toe - a.toe) / (b.travel - a.travel);
  }
  return { rows, bsGrad: bs };
}
