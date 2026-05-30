// core/geometry — static hardpoints, link topology, defaults, donor-locks (typed port).
//
// Owns its own defaults incl. the 310 mm wheel-centre / loaded radius (PLAN.md C2). Does NOT
// import core/spec; vehicle-level params live in core/types (KinematicsCtx). VEH0 is gone
// (migrates to core/spec).
//
// C8 deviation (documented): the plan adds spring/damper points "to ORDER", but ORDER drives
// the SolidWorks export whose format is golden-locked against the prototype (which has no such
// points). So ORDER stays the prototype hardpoint set, and the spring/damper attachment is a
// separate IR_LINK (+ default coords). Export stays faithful; core/rates still gets its IR curve.

import type { Vec3 } from "./vec.ts";
import { sub } from "./vec.ts";

export type CornerType = "strut" | "dw";
export type Corner = "front" | "rear";

/** Suspension hardpoints (prototype set) plus the spring/damper IR attachment (C8). */
export type PointKey =
  | "WC"
  | "spinTip"
  | "LBJ"
  | "UBJ"
  | "T"
  | "Cf"
  | "Cr"
  | "Lf"
  | "Lr"
  | "Uf"
  | "Ur"
  | "Ro"
  | "Ri"
  | "SpringSeat"
  | "DamperTop";

/** A hardpoint set is partial: only the keys in ORDER[type] (+ IR_LINK) are present. */
export type Hardpoints = Partial<Record<PointKey, Vec3>>;
export type Locks = Partial<Record<PointKey, 1>>;

export type PointGroup = "upr" | "cha" | "adj";
export interface PointMeta {
  label: string;
  grp: PointGroup;
}

export const PT: Record<PointKey, PointMeta> = {
  WC: { label: "Wheel centre", grp: "upr" },
  spinTip: { label: "Spindle axis tip", grp: "upr" },
  LBJ: { label: "Lower ball joint (donor)", grp: "upr" },
  UBJ: { label: "Upper ball joint — adapter", grp: "adj" },
  T: { label: "Strut top mount", grp: "cha" },
  Cf: { label: "Lower arm inner — front", grp: "cha" },
  Cr: { label: "Lower arm inner — rear", grp: "cha" },
  Lf: { label: "Lower arm inner — front", grp: "cha" },
  Lr: { label: "Lower arm inner — rear", grp: "cha" },
  Uf: { label: "Upper arm inner — front", grp: "adj" },
  Ur: { label: "Upper arm inner — rear", grp: "adj" },
  Ro: { label: "Steer arm outer (donor)", grp: "upr" },
  Ri: { label: "Tie-rod inner (rack)", grp: "cha" },
  SpringSeat: { label: "Spring/damper seat (on lower arm)", grp: "cha" },
  DamperTop: { label: "Spring/damper top (chassis)", grp: "cha" },
};

/** Editor + export point order, per corner type (prototype set — excludes IR points). */
export const ORDER: Record<CornerType, PointKey[]> = {
  strut: ["WC", "spinTip", "LBJ", "Cf", "Cr", "T", "Ro", "Ri"],
  dw: ["WC", "spinTip", "LBJ", "UBJ", "Lf", "Lr", "Uf", "Ur", "Ro", "Ri"],
};

/** Upright pack — points rigidly attached to the upright, carried through the steer rotation. */
export const UPK: Record<CornerType, PointKey[]> = {
  strut: ["WC", "spinTip", "LBJ", "Ro"],
  dw: ["WC", "spinTip", "LBJ", "UBJ", "Ro"],
};

/** Link segments drawn in the 2D views. */
export const LINKS: Record<CornerType, [PointKey, PointKey][]> = {
  strut: [
    ["Cf", "LBJ"],
    ["Cr", "LBJ"],
    ["LBJ", "T"],
    ["Ri", "Ro"],
    ["WC", "spinTip"],
  ],
  dw: [
    ["Lf", "LBJ"],
    ["Lr", "LBJ"],
    ["Uf", "UBJ"],
    ["Ur", "UBJ"],
    ["UBJ", "LBJ"],
    ["Ri", "Ro"],
    ["WC", "spinTip"],
  ],
};

/**
 * Spring/damper attachment for the IR curve (C8). `seat` rides the lower control arm (rotates
 * with the lower-arm sweep); `top` is chassis-fixed. Both corner types model the spring line as
 * seat→top. Coords are PROVISIONAL starting points — tune like any hardpoint.
 */
export const IR_LINK: Record<CornerType, { seat: PointKey; top: PointKey }> = {
  strut: { seat: "SpringSeat", top: "DamperTop" },
  dw: { seat: "SpringSeat", top: "DamperTop" },
};

export const STRUT: Record<Corner, Hardpoints> = {
  front: {
    WC: [0, 0, 310], spinTip: [0, 1, 310], LBJ: [5, -40, 150], Cf: [120, -430, 165],
    Cr: [-180, -430, 175], T: [-10, -180, 820], Ro: [150, -70, 180], Ri: [150, -430, 180],
    SpringSeat: [0, -200, 260], DamperTop: [-10, -180, 820],
  },
  rear: {
    WC: [0, 0, 310], spinTip: [0, 1, 310], LBJ: [5, -40, 150], Cf: [120, -430, 165],
    Cr: [-180, -430, 175], T: [-10, -180, 820], Ro: [-150, -70, 180], Ri: [-150, -430, 180],
    SpringSeat: [0, -200, 260], DamperTop: [-10, -180, 820],
  },
};

export const DW: Record<Corner, Hardpoints> = {
  front: {
    WC: [0, 0, 310], spinTip: [0, 1, 310], LBJ: [0, -50, 150], UBJ: [0, -110, 490],
    Lf: [150, -410, 140], Lr: [-150, -410, 150], Uf: [150, -330, 470], Ur: [-150, -330, 470],
    Ro: [150, -80, 180], Ri: [150, -440, 180], SpringSeat: [0, -250, 150], DamperTop: [0, -280, 560],
  },
  rear: {
    WC: [0, 0, 310], spinTip: [0, 1, 310], LBJ: [0, -50, 150], UBJ: [0, -110, 490],
    Lf: [150, -410, 140], Lr: [-150, -410, 150], Uf: [150, -330, 470], Ur: [-150, -330, 470],
    Ro: [-150, -80, 180], Ri: [-150, -440, 180], SpringSeat: [0, -250, 150], DamperTop: [0, -280, 560],
  },
};

/** Donor-lock presets: DW pre-locks the donor upright (PLAN/§12 — load-bearing for solver UX). */
export const DLOCK: Record<CornerType, Locks> = {
  strut: {},
  dw: { WC: 1, spinTip: 1, LBJ: 1, Ro: 1 },
};

/** Throwing accessor — no silent undefined (PLAN.md §5.4). */
export function get(hp: Hardpoints, k: PointKey): Vec3 {
  const v = hp[k];
  if (!v) throw new Error(`hardpoint "${k}" is missing from this set`);
  return v;
}

/** Steer axis: strut = LBJ→top mount; double-wishbone = LBJ→UBJ. */
export const steerAxis = (hp: Hardpoints, type: CornerType): Vec3 =>
  type === "dw" ? sub(get(hp, "UBJ"), get(hp, "LBJ")) : sub(get(hp, "T"), get(hp, "LBJ"));

/** Upper steer-axis point: strut = T, double-wishbone = UBJ. */
export const topPt = (hp: Hardpoints, type: CornerType): Vec3 =>
  type === "dw" ? get(hp, "UBJ") : get(hp, "T");
