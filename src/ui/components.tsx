// ui/components — shared presentational primitives (ported from v0.9; recharts replaced by a
// hand-drawn SVG plot per the PLAN charting decision).

import type { CSSProperties, ReactNode } from "react";
import { ACCENT, GRID, PANEL } from "../styles/theme.ts";

export const SectionTitle = ({ children, style }: { children: ReactNode; style?: CSSProperties }) => (
  <div
    style={{
      fontFamily: "'Archivo',sans-serif",
      fontWeight: 800,
      fontSize: 12,
      letterSpacing: "0.08em",
      color: "#bcbdc4",
      marginBottom: 8,
      ...style,
    }}
  >
    {children}
  </div>
);

export const Panel = ({ title, children }: { title: string; children: ReactNode }) => (
  <div style={{ background: PANEL, border: `1px solid ${GRID}`, borderRadius: 8, padding: 8 }}>
    <div style={{ fontSize: 11, color: "#bcbdc4", fontWeight: 700, marginBottom: 4 }}>{title}</div>
    {children}
  </div>
);

export const Grid = ({ id }: { id: string }) => (
  <>
    <defs>
      <pattern id={id} width="34" height="34" patternUnits="userSpaceOnUse">
        <path d="M34 0H0V34" fill="none" stroke={GRID} strokeWidth="1" />
      </pattern>
    </defs>
    <rect width="100%" height="100%" fill={`url(#${id})`} />
  </>
);

export const Stat = ({ label, value, color, target }: { label: string; value: string; color: string; target: string }) => (
  <div style={{ flex: "1 1 150px", minWidth: 140, background: "#101116", border: `1px solid ${GRID}`, borderRadius: 6, padding: "7px 9px" }}>
    <div style={{ fontSize: 9, color: "#7a7b82" }}>{label}</div>
    <div style={{ fontSize: 15, fontWeight: 700, color }}>{value}</div>
    <div style={{ fontSize: 8, color: "#5a5b62" }}>{target}</div>
  </div>
);

export function Metrics({ rows }: { rows: [string, number | null, string][] }) {
  return (
    <div style={{ display: "grid", gridTemplateColumns: "repeat(auto-fit,minmax(130px,1fr))", gap: 6 }}>
      {rows.map(([l, val, u]) => (
        <div key={l} style={{ display: "flex", justifyContent: "space-between", padding: "7px 9px", background: PANEL, borderRadius: 4, fontSize: 11 }}>
          <span style={{ color: "#9a9ba2" }}>{l}</span>
          <span style={{ color: val == null ? "#5a5b62" : ACCENT, fontWeight: 700 }}>
            {val == null ? "—" : val.toFixed(2)} <span style={{ color: "#5a5b62" }}>{u}</span>
          </span>
        </div>
      ))}
    </div>
  );
}

/** Hand-drawn SVG line plot of one metric vs bump travel (replaces recharts). */
export function Plot({ title, data, y, unit, color }: { title: string; data: readonly { travel: number }[]; y: string; unit: string; color: string }) {
  const W = 300;
  const H = 170;
  const padL = 40;
  const padR = 12;
  const padT = 8;
  const padB = 24;
  const pts = data
    .map((r) => ({ x: r.travel, v: (r as Record<string, number | null | undefined>)[y] ?? null }))
    .filter((p): p is { x: number; v: number } => p.v != null && !isNaN(p.v));

  let body: ReactNode = (
    <text x={W / 2} y={H / 2} fill="#5a5b62" fontSize="11" textAnchor="middle">
      no data
    </text>
  );
  if (pts.length >= 2) {
    const xs = pts.map((p) => p.x);
    const vs = pts.map((p) => p.v);
    const xMin = Math.min(...xs);
    const xMax = Math.max(...xs);
    let vMin = Math.min(...vs, 0);
    let vMax = Math.max(...vs, 0);
    if (vMin === vMax) {
      vMin -= 1;
      vMax += 1;
    }
    const sx = (x: number) => padL + ((x - xMin) / (xMax - xMin || 1)) * (W - padL - padR);
    const sy = (v: number) => padT + (1 - (v - vMin) / (vMax - vMin || 1)) * (H - padT - padB);
    const path = pts.map((p, i) => `${i === 0 ? "M" : "L"}${sx(p.x).toFixed(1)} ${sy(p.v).toFixed(1)}`).join(" ");
    const zeroY = sy(0);
    const zeroX = sx(0);
    body = (
      <>
        {vMin < 0 && vMax > 0 && <line x1={padL} y1={zeroY} x2={W - padR} y2={zeroY} stroke="#4b4c54" strokeDasharray="2 4" />}
        {xMin < 0 && xMax > 0 && <line x1={zeroX} y1={padT} x2={zeroX} y2={H - padB} stroke="#4b4c54" strokeDasharray="2 4" />}
        <path d={path} fill="none" stroke={color} strokeWidth={2} />
        <text x={padL} y={H - 6} fill="#7a7b82" fontSize="9">
          {xMin.toFixed(0)}
        </text>
        <text x={W - padR} y={H - 6} fill="#7a7b82" fontSize="9" textAnchor="end">
          {xMax.toFixed(0)} mm
        </text>
        <text x={4} y={sy(vMax) + 4} fill="#7a7b82" fontSize="9">
          {vMax.toFixed(2)}
        </text>
        <text x={4} y={sy(vMin)} fill="#7a7b82" fontSize="9">
          {vMin.toFixed(2)}
        </text>
      </>
    );
  }

  return (
    <div style={{ background: PANEL, border: `1px solid ${GRID}`, borderRadius: 8, padding: "10px 8px 4px" }}>
      <div style={{ fontSize: 10, color: "#9a9ba2", fontWeight: 700, marginLeft: 8, marginBottom: 4 }}>
        {title} <span style={{ color: "#5a5b62" }}>({unit})</span>
      </div>
      <svg viewBox={`0 0 ${W} ${H}`} style={{ width: "100%", display: "block" }}>
        {body}
      </svg>
    </div>
  );
}
