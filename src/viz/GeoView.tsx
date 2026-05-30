// viz/GeoView — draggable front/side/top hardpoint canvas (ported v0.9).

import { useCallback, useRef } from "react";
import { get, LINKS, ORDER, PT, type CornerType, type Hardpoints, type Locks, type PointKey } from "../core/geometry.ts";
import type { Vec3 } from "../core/vec.ts";
import { ACCENT, GRID, GRPCOL, PANEL, type ViewDef } from "../styles/theme.ts";

interface Props {
  hp: Hardpoints;
  type: CornerType;
  locks: Locks;
  view: ViewDef;
  sel: PointKey;
  setSel: (k: PointKey) => void;
  setHP: (hp: Hardpoints) => void;
}

export function GeoView({ hp, type, locks, view, sel, setSel, setHP }: Props) {
  const ref = useRef<SVGSVGElement>(null);
  const W = 440;
  const H = 420;
  const pad = 46;
  const keys = ORDER[type];
  const xs = keys.map((k) => get(hp, k)[view.hx]);
  const ys = keys.map((k) => get(hp, k)[view.hy]);
  const span = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys), 200) * 1.18;
  const cxw = (Math.min(...xs) + Math.max(...xs)) / 2;
  const cyw = (Math.min(...ys) + Math.max(...ys)) / 2;
  const s = (Math.min(W, H) - 2 * pad) / span;
  const toS = (P: Vec3): [number, number] => [W / 2 + (P[view.hx] - cxw) * s * view.fx, H / 2 - (P[view.hy] - cyw) * s * view.fy];
  const fromS = (sx: number, sy: number): [number, number] => [cxw + (sx - W / 2) / (s * view.fx), cyw - (sy - H / 2) / (s * view.fy)];

  const drag = useRef<PointKey | null>(null);
  const onDown = (k: PointKey) => (e: React.PointerEvent) => {
    e.preventDefault();
    setSel(k);
    if (!locks[k]) drag.current = k;
  };
  const onMove = useCallback(
    (e: React.PointerEvent) => {
      const k = drag.current;
      if (!k || !ref.current) return;
      const r = ref.current.getBoundingClientRect();
      const sx = (e.clientX - r.left) * (W / r.width);
      const sy = (e.clientY - r.top) * (H / r.height);
      const [wx, wy] = fromS(sx, sy);
      const v = get(hp, k).slice() as number[];
      v[view.hx] = Math.round(wx);
      v[view.hy] = Math.round(wy);
      setHP({ ...hp, [k]: v as unknown as Vec3 });
    },
    [hp, view, setHP], // eslint-disable-line react-hooks/exhaustive-deps
  );
  const onUp = () => {
    drag.current = null;
  };

  const groundY = view.hy === 2 ? H / 2 - (0 - cyw) * s * view.fy : null;
  const axisPair: [PointKey, PointKey] = type === "dw" ? ["LBJ", "UBJ"] : ["LBJ", "T"];
  const wc = toS(get(hp, "WC"));
  const rr = 310 * s;

  return (
    <svg
      ref={ref}
      viewBox={`0 0 ${W} ${H}`}
      style={{ width: "100%", background: PANEL, border: `1px solid ${GRID}`, borderRadius: 8, touchAction: "none", display: "block" }}
      onPointerMove={onMove}
      onPointerUp={onUp}
      onPointerLeave={onUp}
    >
      <defs>
        <pattern id="g" width="34" height="34" patternUnits="userSpaceOnUse">
          <path d="M34 0H0V34" fill="none" stroke={GRID} strokeWidth="1" />
        </pattern>
      </defs>
      <rect width={W} height={H} fill="url(#g)" />
      {groundY != null && groundY > 0 && groundY < H && (
        <g>
          <line x1="0" y1={groundY} x2={W} y2={groundY} stroke="#3a3b42" strokeDasharray="5 5" />
          <text x={8} y={groundY - 5} fill="#5a5b62" fontSize="11">
            ground
          </text>
        </g>
      )}
      {LINKS[type].map(([a, b], i) => {
        const A = toS(get(hp, a));
        const B = toS(get(hp, b));
        return <line key={i} x1={A[0]} y1={A[1]} x2={B[0]} y2={B[1]} stroke="#4b4c54" strokeWidth="2.5" />;
      })}
      {(() => {
        const A = toS(get(hp, axisPair[0]));
        const B = toS(get(hp, axisPair[1]));
        return <line x1={A[0]} y1={A[1]} x2={B[0]} y2={B[1]} stroke={ACCENT} strokeWidth="1.5" strokeDasharray="4 3" opacity="0.55" />;
      })()}
      {view.name === "FRONT" ? (
        <ellipse cx={wc[0]} cy={wc[1]} rx={14} ry={rr} fill="none" stroke="#34353c" strokeWidth="2" />
      ) : view.name === "SIDE" ? (
        <circle cx={wc[0]} cy={wc[1]} r={rr} fill="none" stroke="#34353c" strokeWidth="2" />
      ) : null}
      {keys.map((k) => {
        const c = toS(get(hp, k));
        const on = sel === k;
        const col = GRPCOL[PT[k].grp];
        const lk = !!locks[k];
        return (
          <g key={k} onPointerDown={onDown(k)} style={{ cursor: lk ? "default" : "grab" }}>
            <circle cx={c[0]} cy={c[1]} r={on ? 16 : 14} fill="transparent" />
            {lk && <circle cx={c[0]} cy={c[1]} r={on ? 11 : 9} fill="none" stroke="#cfd0d6" strokeWidth="1" strokeDasharray="2 2" />}
            <circle cx={c[0]} cy={c[1]} r={on ? 7 : 5} fill={col} stroke={on ? "#fff" : "#0d0e11"} strokeWidth={on ? 2 : 1.5} />
            <text x={c[0] + 10} y={c[1] + 4} fill={on ? "#fff" : lk ? "#7a7b82" : "#9a9ba2"} fontSize="13" fontWeight={on ? 700 : 400}>
              {k}
            </text>
          </g>
        );
      })}
      <text x={W - 8} y={H - 8} fill="#5a5b62" fontSize="11" textAnchor="end">
        {view.xl} · {view.yl}
      </text>
    </svg>
  );
}
