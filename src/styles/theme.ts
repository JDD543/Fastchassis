// styles/theme — colour palette, view definitions, and shared inline-style helpers (ported v0.9).

import type { CSSProperties } from "react";
import type { PointGroup } from "../core/geometry.ts";

export const ACCENT = "#f5a524";
export const CY = "#38bdf8";
export const GREEN = "#a3e635";
export const PINK = "#f472b6";
export const GRID = "#26262b";
export const BG = "#0d0e11";
export const PANEL = "#15161a";

export const GRPCOL: Record<PointGroup, string> = { upr: CY, cha: "#8a8b92", adj: ACCENT };

export interface ViewDef {
  name: string;
  hx: 0 | 1 | 2;
  hy: 0 | 1 | 2;
  fx: 1 | -1;
  fy: 1 | -1;
  xl: string;
  yl: string;
}
export const VIEWS: Record<string, ViewDef> = {
  front: { name: "FRONT", hx: 1, hy: 2, fx: -1, fy: 1, xl: "Y outboard →", yl: "Z up" },
  side: { name: "SIDE", hx: 0, hy: 2, fx: 1, fy: 1, xl: "X fwd →", yl: "Z up" },
  top: { name: "TOP", hx: 0, hy: 1, fx: 1, fy: -1, xl: "X fwd →", yl: "Y out" },
};

export const ackColor = (p: number | null | undefined): string =>
  p == null ? "#7a7b82" : p >= 85 && p <= 115 ? GREEN : p >= 60 && p <= 140 ? ACCENT : "#f06868";

export const inp: CSSProperties = {
  width: "100%",
  background: "#0d0e11",
  border: `1px solid ${GRID}`,
  color: "#e7e7ea",
  borderRadius: 3,
};

export const tabBtn = (on: boolean): CSSProperties => ({
  background: on ? ACCENT : "transparent",
  color: on ? "#0d0e11" : "#9a9ba2",
  border: `1px solid ${on ? ACCENT : GRID}`,
  borderRadius: 6,
  padding: "9px 12px",
  fontSize: 11,
  fontWeight: 700,
  cursor: "pointer",
  fontFamily: "'JetBrains Mono',monospace",
});

export const tabBig = (on: boolean): CSSProperties => ({
  ...tabBtn(on),
  background: on ? "#2a2c33" : "transparent",
  color: on ? "#fff" : "#9a9ba2",
  border: `1px solid ${on ? "#4a4b52" : GRID}`,
  padding: "11px 12px",
  fontSize: 12,
});

export const btn: CSSProperties = {
  background: "transparent",
  color: "#bcbdc4",
  border: `1px solid ${GRID}`,
  borderRadius: 6,
  padding: "9px 11px",
  fontSize: 11,
  fontWeight: 700,
  cursor: "pointer",
  fontFamily: "'JetBrains Mono',monospace",
};

export const svgStyle: CSSProperties = { width: "100%", display: "block", background: "#101116", borderRadius: 6 };

export const fmt = (x: number | null | undefined): string => (x == null ? "—" : x.toFixed(0));
