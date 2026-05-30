// io/solidworks — pure serializers for SolidWorks linked-equations / XYZ / project JSON.
//
// DOM-free (worker/test-clean); the download + FileReader helpers live in the UI. parseProject
// returns a discriminated result so callers surface parse errors instead of the prototype's
// silent empty-catch.

import { ORDER, get, type CornerType, type Hardpoints, type Locks } from "../core/geometry.ts";

export interface CornerData {
  type: CornerType;
  hp: Hardpoints;
  locks?: Locks;
}
export interface ProjectState {
  data: { front: CornerData; rear: CornerData };
  /** vehicle params — typed loosely until core/spec lands (PLAN §5.9). */
  veh: unknown;
  version?: number;
}

/** SolidWorks "Equations > Link to external file" text: FL_/RL_ prefixed per-axis equations. */
export function swEquations(front: CornerData, rear: CornerData): string {
  const L = ["' Suspension hardpoints (mm). Equations > Link to external file.", "' Suspension Geometry Maker v0.9", ""];
  const emit = (p: string, c: CornerData): void => {
    for (const k of ORDER[c.type]) {
      const v = get(c.hp, k);
      (["x", "y", "z"] as const).forEach((a, i) => L.push(`"${p}_${k}_${a}"= ${v[i]}`));
    }
  };
  L.push(`' FRONT (${front.type})`);
  emit("FL", front);
  L.push("", `' REAR (${rear.type})`);
  emit("RL", rear);
  return L.join("\n");
}

/** Tab-separated XYZ rows in ORDER, one point per line. */
export function xyzPoints(c: CornerData): string {
  return ORDER[c.type].map((k) => get(c.hp, k).join("\t")).join("\n");
}

export function serializeProject(state: ProjectState): string {
  return JSON.stringify(state, null, 2);
}

export type ParseResult = { ok: true; state: ProjectState } | { ok: false; error: string };

/** Parse a saved project, surfacing the failure reason rather than swallowing it. */
export function parseProject(text: string): ParseResult {
  let j: unknown;
  try {
    j = JSON.parse(text);
  } catch (e) {
    return { ok: false, error: `not valid JSON: ${(e as Error).message}` };
  }
  if (typeof j !== "object" || j === null || !("data" in j)) {
    return { ok: false, error: "missing top-level `data` (front/rear corners)" };
  }
  const data = (j as { data: unknown }).data;
  if (typeof data !== "object" || data === null || !("front" in data) || !("rear" in data)) {
    return { ok: false, error: "`data` must contain `front` and `rear` corners" };
  }
  return { ok: true, state: j as ProjectState };
}
