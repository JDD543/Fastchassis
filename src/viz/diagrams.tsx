// viz/diagrams — front-elevation (roll centre), top-down (Ackermann), and side (roll axis /
// anti-dive) construction views (ported v0.9).

import type { Vec2 } from "../core/vec.ts";
import type { ElevationResult, AckStatic } from "../core/metrics.ts";
import type { Veh } from "../ui/SpecContext.tsx";
import { Grid, Panel, Stat } from "../ui/components.tsx";
import { ACCENT, ackColor, CY, GREEN, PINK, svgStyle } from "../styles/theme.ts";

export function ElevationView({ title, el, cogH }: { title: string; el: ElevationResult; cogH: number }) {
  const W = 460;
  const H = 320;
  const pad = 40;
  const ht = el.ht;
  const yMax = ht + 240;
  const zMin = -60;
  const zMax = Math.max(cogH, 820, ...el.arms.flat().map((p) => p[1])) + 70;
  const s = Math.min((W - 2 * pad) / (2 * yMax), (H - 2 * pad) / (zMax - zMin));
  const ox = W / 2;
  const oz = H - pad + zMin * s;
  const P = (Y: number, Z: number): [number, number] => [ox + Y * s, oz - Z * s];
  const rc = el.rcH;
  return (
    <Panel title={title}>
      <svg viewBox={`0 0 ${W} ${H}`} style={svgStyle}>
        <Grid id={"ge" + title} />
        <line x1="0" y1={P(0, 0)[1]} x2={W} y2={P(0, 0)[1]} stroke="#3a3b42" strokeDasharray="5 5" />
        <line x1={ox} y1="0" x2={ox} y2={H} stroke="#3a3b42" strokeDasharray="4 6" />
        <text x={ox + 4} y={14} fill="#5a5b62" fontSize="11">
          CL
        </text>
        {[1, -1].map((sgn) => {
          const b = P(sgn * ht, 0);
          const t = P(sgn * ht, 620);
          return <line key={sgn} x1={b[0]} y1={b[1]} x2={t[0]} y2={t[1]} stroke="#5b6470" strokeWidth="7" strokeLinecap="round" />;
        })}
        {rc != null &&
          [1, -1].map((sgn) => {
            const a = P(sgn * ht, 0);
            const b = P(0, rc);
            return <line key={sgn} x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} stroke={GREEN} strokeWidth="1.5" opacity="0.85" />;
          })}
        {el.arms.map((seg, i) => {
          const a = P(seg[0][0], seg[0][1]);
          const b = P(seg[1][0], seg[1][1]);
          return <line key={i} x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} stroke="#6b7480" strokeWidth="2.5" />;
        })}
        {el.IC &&
          (() => {
            const ic = P(el.IC[0], el.IC[1]);
            return ic[0] > -40 && ic[0] < W + 40 && ic[1] > -40 && ic[1] < H + 40 ? (
              <g>
                <circle cx={ic[0]} cy={ic[1]} r="3" fill="#8a8b92" />
                <text x={ic[0] + 5} y={ic[1]} fill="#7a7b82" fontSize="10">
                  IC
                </text>
              </g>
            ) : null;
          })()}
        {rc != null &&
          (() => {
            const r = P(0, rc);
            return (
              <g>
                <circle cx={r[0]} cy={r[1]} r="5" fill={GREEN} />
                <text x={r[0] + 7} y={r[1] + 4} fill={GREEN} fontSize="12" fontWeight="700">
                  RC {rc.toFixed(0)}
                </text>
              </g>
            );
          })()}
        {(() => {
          const c = P(0, cogH);
          const r = rc != null ? P(0, rc) : null;
          return (
            <g>
              {r && <line x1={c[0]} y1={c[1]} x2={r[0]} y2={r[1]} stroke={PINK} strokeWidth="1.5" strokeDasharray="4 3" />}
              <circle cx={c[0]} cy={c[1]} r="5" fill={PINK} />
              <text x={c[0] + 7} y={c[1] + 4} fill={PINK} fontSize="12" fontWeight="700">
                CoG {cogH}
              </text>
            </g>
          );
        })()}
      </svg>
    </Panel>
  );
}

export function TopView({ veh, ackS, ackD }: { veh: Veh; ackS: AckStatic; ackD: number | null }) {
  const W = 460;
  const H = 460;
  const pad = 46;
  const L = veh.wheelbase;
  const fh = veh.ftrack / 2;
  const rh = veh.rtrack / 2;
  const xMin = -360;
  const xMax = L + 340;
  const yMax = Math.max(fh, rh) + 260;
  const yMin = -yMax;
  const s = Math.min((H - 2 * pad) / (xMax - xMin), (W - 2 * pad) / (yMax - yMin));
  const cx = W / 2;
  const by = H - pad;
  const P = (X: number, Y: number): [number, number] => [cx + Y * s, by - (X - xMin) * s];
  const rectPts = (X: number, Y: number): string =>
    ([[150, 55], [150, -55], [-150, -55], [-150, 55]] as [number, number][]).map(([dx, dy]) => P(X + dx, Y + dy).join(",")).join(" ");
  const wheels: [string, number, number][] = [["RF", L, fh], ["LF", L, -fh], ["RR", 0, rh], ["LR", 0, -rh]];
  const clip = (Kv: Vec2, dir: Vec2): [number, number][] => {
    const out: [number, number][] = [];
    if (Math.abs(dir[0]) > 1e-6) {
      for (const X of [xMin, xMax]) {
        const t = (X - Kv[0]) / dir[0];
        out.push([X, Kv[1] + t * dir[1]]);
      }
    } else {
      for (const Y of [yMin, yMax]) {
        const t = (Y - Kv[1]) / dir[1];
        out.push([Kv[0] + t * dir[0], Y]);
      }
    }
    return out;
  };
  const sides = ackS
    ? [
        { K: ackS.Kv, Ro: ackS.Rov, dir: ackS.dir, Y0: ackS.Y0 },
        { K: [ackS.Kv[0], -ackS.Kv[1]] as Vec2, Ro: [ackS.Rov[0], -ackS.Rov[1]] as Vec2, dir: [ackS.dir[0], -ackS.dir[1]] as Vec2, Y0: ackS.Y0 == null ? null : -ackS.Y0 },
      ]
    : [];
  const conv = ackS && ackS.Xconv != null && ackS.Xconv > xMin && ackS.Xconv < xMax ? ackS.Xconv : null;
  return (
    <Panel title="TOP-DOWN — steering-arm (Ackermann) construction">
      <svg viewBox={`0 0 ${W} ${H}`} style={svgStyle}>
        <Grid id="gt" />
        <line x1={P(0, yMin)[0]} y1={P(0, yMin)[1]} x2={P(0, yMax)[0]} y2={P(0, yMax)[1]} stroke="#4b4c54" strokeDasharray="6 5" />
        <line x1={P(L, yMin)[0]} y1={P(L, yMin)[1]} x2={P(L, yMax)[0]} y2={P(L, yMax)[1]} stroke="#2f3037" strokeDasharray="4 6" />
        <line x1={cx} y1="0" x2={cx} y2={H} stroke="#2f3037" strokeDasharray="3 7" />
        <text x={P(0, yMax)[0] + 4} y={P(0, yMax)[1] - 5} fill="#7a7b82" fontSize="10">
          rear axle (ideal target)
        </text>
        {wheels.map(([n, X, Y]) => (
          <g key={n}>
            <polygon points={rectPts(X, Y)} fill="#22242a" stroke="#4b515c" strokeWidth="1.5" />
            <text x={P(X, Y)[0]} y={P(X, Y)[1] + 4} fill="#7a7b82" fontSize="10" textAnchor="middle">
              {n}
            </text>
          </g>
        ))}
        {sides.map((sd, k) => {
          const cl = clip(sd.K, sd.dir);
          const a = P(cl[0]![0], cl[0]![1]);
          const b = P(cl[1]![0], cl[1]![1]);
          const K = P(sd.K[0], sd.K[1]);
          const Ro = P(sd.Ro[0], sd.Ro[1]);
          return (
            <g key={k}>
              <line x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} stroke={ACCENT} strokeWidth="1.3" strokeDasharray="6 4" opacity="0.8" />
              <line x1={K[0]} y1={K[1]} x2={Ro[0]} y2={Ro[1]} stroke={ACCENT} strokeWidth="3" />
              <circle cx={K[0]} cy={K[1]} r="3.5" fill="#cfd0d6" />
              <circle cx={Ro[0]} cy={Ro[1]} r="4" fill={ACCENT} />
            </g>
          );
        })}
        {(() => {
          const c = P(0, 0);
          return (
            <g>
              <circle cx={c[0]} cy={c[1]} r="8" fill="none" stroke={GREEN} strokeWidth="2" />
              <circle cx={c[0]} cy={c[1]} r="2.5" fill={GREEN} />
              <text x={c[0] + 12} y={c[1] + 4} fill={GREEN} fontSize="10" fontWeight="700">
                ideal
              </text>
            </g>
          );
        })()}
        {conv != null &&
          (() => {
            const c = P(conv, 0);
            return <circle cx={c[0]} cy={c[1]} r="5" fill={ackColor(ackS.pct)} />;
          })()}
        {(() => {
          const c = P((L * veh.frontPct) / 100, 0);
          return (
            <g>
              <circle cx={c[0]} cy={c[1]} r="5" fill={PINK} />
              <text x={c[0] + 9} y={c[1] + 4} fill={PINK} fontSize="11" fontWeight="700">
                CoG
              </text>
            </g>
          );
        })()}
      </svg>
      <div style={{ display: "flex", flexWrap: "wrap", gap: 8, marginTop: 8, fontSize: 11 }}>
        <Stat label="Geometric Ackermann" value={ackS && ackS.pct != null ? ackS.pct.toFixed(0) + "%" : "—"} color={ackColor(ackS && ackS.pct)} target="100% = arms aim at rear-axle centre" />
        <Stat label="Arm line vs rear-axle ⌀" value={ackS && ackS.Y0 != null ? ackS.Y0.toFixed(0) + " mm" : "—"} color={ackColor(ackS && ackS.pct)} target="0 mm = through centre" />
        <Stat label="Dynamic @ steer" value={ackD != null ? ackD.toFixed(0) + "%" : "steer to read"} color={ackColor(ackD)} target="signed: negative = anti-Ackermann" />
      </div>
    </Panel>
  );
}

const ray = (from: Vec2, IC: Vec2 | null, len: number): Vec2 | null => {
  if (!IC) return null;
  const d: Vec2 = [IC[0] - from[0], IC[1] - from[1]];
  const n = Math.hypot(d[0], d[1]) || 1;
  return [from[0] + (d[0] / n) * len, from[1] + (d[1] / n) * len];
};

interface SideProps {
  mode: "rollaxis" | "antidive";
  veh: Veh;
  rcF?: number | null;
  rcR?: number | null;
  icF?: Vec2 | null;
  icR?: Vec2 | null;
  adF?: number | null;
  asR?: number | null;
}
export function SideView({ mode, veh, rcF, rcR, icF, icR, adF, asR }: SideProps) {
  const W = 460;
  const H = 280;
  const pad = 42;
  const L = veh.wheelbase;
  const r = 310;
  const xMin = -360;
  const xMax = L + 360;
  const zMax = Math.max(veh.cogH, rcF || 0, rcR || 0, 700) + 80;
  const zMin = -70;
  const s = Math.min((W - 2 * pad) / (xMax - xMin), (H - 2 * pad) / (zMax - zMin));
  const ox = pad - xMin * s;
  const oz = H - pad + zMin * s;
  const P = (X: number, Z: number): [number, number] => [ox + X * s, oz - Z * s];
  const cogX = (L * veh.frontPct) / 100;
  return (
    <Panel title={mode === "rollaxis" ? "SIDE VIEW — roll axis" : "SIDE VIEW — anti-dive / anti-squat"}>
      <svg viewBox={`0 0 ${W} ${H}`} style={svgStyle}>
        <Grid id={"gs" + mode} />
        <line x1="0" y1={P(0, 0)[1]} x2={W} y2={P(0, 0)[1]} stroke="#3a3b42" strokeDasharray="5 5" />
        {([[0, "REAR"], [L, "FRONT"]] as [number, string][]).map(([X, t]) => {
          const c = P(X, r);
          return (
            <g key={t}>
              <circle cx={c[0]} cy={c[1]} r={r * s} fill="none" stroke="#5b6470" strokeWidth="2" />
              <text x={c[0]} y={P(0, 0)[1] + 15} fill="#7a7b82" fontSize="10" textAnchor="middle">
                {t}
              </text>
            </g>
          );
        })}
        {mode === "rollaxis" ? (
          rcF == null || rcR == null ? (
            <text x={W / 2} y={H / 2} fill="#7a7b82" fontSize="11" textAnchor="middle">
              roll centres undefined
            </text>
          ) : (
            (() => {
              const A = P(0, rcR);
              const B = P(L, rcF);
              const zc = rcR + (rcF - rcR) * (cogX / L);
              const cg = P(cogX, veh.cogH);
              const ax = P(cogX, zc);
              const ang = (Math.atan2(rcF - rcR, L) * 180) / Math.PI;
              return (
                <g>
                  <line x1={A[0]} y1={A[1]} x2={B[0]} y2={B[1]} stroke={GREEN} strokeWidth="2" />
                  <circle cx={A[0]} cy={A[1]} r="5" fill={GREEN} />
                  <circle cx={B[0]} cy={B[1]} r="5" fill={GREEN} />
                  <text x={A[0]} y={A[1] - 8} fill={GREEN} fontSize="10" textAnchor="middle">
                    RC {rcR.toFixed(0)}
                  </text>
                  <text x={B[0]} y={B[1] - 8} fill={GREEN} fontSize="10" textAnchor="middle">
                    RC {rcF.toFixed(0)}
                  </text>
                  <line x1={cg[0]} y1={cg[1]} x2={ax[0]} y2={ax[1]} stroke={PINK} strokeWidth="1.5" strokeDasharray="4 3" />
                  <circle cx={cg[0]} cy={cg[1]} r="5" fill={PINK} />
                  <text x={cg[0] + 8} y={cg[1] + 4} fill={PINK} fontSize="11" fontWeight="700">
                    CoG
                  </text>
                  <text x={W - 8} y={18} fill={GREEN} fontSize="11" textAnchor="end" fontWeight="700">
                    roll axis {ang.toFixed(1)}°
                  </text>
                </g>
              );
            })()
          )
        ) : (
          (() => {
            const eF = ray([L, 0], icF ?? null, L * 0.5);
            const eR = ray([0, r], icR ?? null, L * 0.5);
            return (
              <g>
                {eF && (
                  <g>
                    <line x1={P(L, 0)[0]} y1={P(L, 0)[1]} x2={P(eF[0], eF[1])[0]} y2={P(eF[0], eF[1])[1]} stroke={ACCENT} strokeWidth="2" />
                    <circle cx={P(L, 0)[0]} cy={P(L, 0)[1]} r="4" fill={ACCENT} />
                    <text x={P(L, r)[0]} y={P(L, 2 * r)[1]} fill={ACCENT} fontSize="12" fontWeight="700" textAnchor="middle">
                      anti-dive {adF == null ? "—" : adF.toFixed(0) + "%"}
                    </text>
                  </g>
                )}
                {eR && (
                  <g>
                    <line x1={P(0, r)[0]} y1={P(0, r)[1]} x2={P(eR[0], eR[1])[0]} y2={P(eR[0], eR[1])[1]} stroke={CY} strokeWidth="2" />
                    <circle cx={P(0, r)[0]} cy={P(0, r)[1]} r="4" fill={CY} />
                    <text x={P(0, r)[0]} y={P(0, 2 * r)[1]} fill={CY} fontSize="12" fontWeight="700" textAnchor="middle">
                      anti-squat {asR == null ? "—" : asR.toFixed(0) + "%"}
                    </text>
                  </g>
                )}
                <text x={W - 8} y={H - 8} fill="#5a5b62" fontSize="9" textAnchor="end">
                  rays → side-view IC · brake bias {veh.brakeBiasF}%F
                </text>
              </g>
            );
          })()
        )}
      </svg>
    </Panel>
  );
}
