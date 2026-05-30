// ui/tabs/EditorTab — hardpoint editor, draggable view, sweep plots, static metrics, export.

import { useMemo, useState } from "react";
import { get, ORDER, PT, type Corner, type PointKey } from "../../core/geometry.ts";
import type { Vec3 } from "../../core/vec.ts";
import { makeSolver, staticMetrics, sweep } from "../../core/kinematics.ts";
import { swEquations, xyzPoints, serializeProject, parseProject } from "../../io/solidworks.ts";
import { GeoView } from "../../viz/GeoView.tsx";
import { Metrics, Plot, SectionTitle } from "../components.tsx";
import { ACCENT, btn, CY, GREEN, GRID, GRPCOL, inp, PANEL, PINK, tabBtn, VIEWS } from "../../styles/theme.ts";
import { download, readTextFile } from "../download.ts";
import { newCornerData, useSpec, type Veh } from "../SpecContext.tsx";

export function EditorTab({ corner }: { corner: Corner }) {
  const { data, veh, setData, setVeh } = useSpec();
  const [view, setView] = useState("front");
  const [sel, setSel] = useState<PointKey>("LBJ");
  const [steer, setSteer] = useState(0);

  const C = data[corner];
  const type = C.type;
  const hp = C.hp;
  const locks = C.locks;
  const hT = (corner === "front" ? veh.ftrack : veh.rtrack) / 2;

  const setHP = (n: typeof hp) => setData((d) => ({ ...d, [corner]: { ...d[corner], hp: n } }));
  const setType = (t: typeof type) => {
    setData((d) => ({ ...d, [corner]: newCornerData(t, corner) }));
    setSel("LBJ");
  };
  const toggleLock = (k: PointKey) =>
    setData((d) => {
      const lk = { ...d[corner].locks };
      if (lk[k]) delete lk[k];
      else lk[k] = 1;
      return { ...d, [corner]: { ...d[corner], locks: lk } };
    });
  const setVehK = (k: keyof Veh, val: string) => setVeh((v) => ({ ...v, [k]: parseFloat(val) || 0 }));
  const setComp = (k: PointKey, i: number, val: string) => {
    const v = get(hp, k).slice() as number[];
    v[i] = parseFloat(val) || 0;
    setHP({ ...hp, [k]: v as unknown as Vec3 });
  };

  const sw = useMemo(() => makeSolver(hp, type, hT), [hp, type, hT]);
  const stat = useMemo(() => staticMetrics(hp, type), [hp, type]);
  const swp = useMemo(() => sweep(hp, type, hT), [hp, type, hT]);
  const steered = useMemo(() => sw.solve(0, steer), [sw, steer]);

  const loadFile = async (file: File | undefined) => {
    if (!file) return;
    const text = await readTextFile(file);
    const res = parseProject(text);
    if (!res.ok) {
      alert(`Load failed: ${res.error}`);
      return;
    }
    const st = res.state as unknown as { data: typeof data; veh?: Veh };
    if (st.data) setData(st.data);
    if (st.veh) setVeh(st.veh);
  };

  return (
    <div style={{ display: "flex", flexWrap: "wrap" }}>
      <div style={{ flex: "3 1 360px", minWidth: 300, padding: 12 }}>
        <div style={{ display: "grid", gridTemplateColumns: "repeat(3,1fr)", gap: 6, marginBottom: 10 }}>
          {([["wheelbase", "Wheelbase"], ["ftrack", "Front track"], ["rtrack", "Rear track"]] as [keyof Veh, string][]).map(([k, l]) => {
            const drives = (k === "ftrack" && corner === "front") || (k === "rtrack" && corner === "rear");
            return (
              <div key={k} style={{ background: PANEL, border: `1px solid ${drives ? ACCENT : GRID}`, borderRadius: 6, padding: "4px 7px" }}>
                <div style={{ fontSize: 8, color: drives ? ACCENT : "#7a7b82" }}>
                  {l} mm{drives ? " ◂ drives" : ""}
                </div>
                <input type="number" inputMode="numeric" value={veh[k]} onChange={(e) => setVehK(k, e.target.value)} style={{ ...inp, fontSize: 15, padding: "5px 4px" }} />
              </div>
            );
          })}
        </div>
        <div style={{ display: "flex", gap: 6, marginBottom: 10, flexWrap: "wrap" }}>
          {Object.keys(VIEWS).map((v) => (
            <button key={v} onClick={() => setView(v)} style={tabBtn(view === v)}>
              {VIEWS[v]!.name}
            </button>
          ))}
        </div>
        <div style={{ display: "flex", alignItems: "center", gap: 8, marginBottom: 10 }}>
          <span style={{ fontSize: 10, color: "#7a7b82" }}>STEER</span>
          <input type="range" min={-40} max={40} value={steer} onChange={(e) => setSteer(+e.target.value)} style={{ accentColor: ACCENT, flex: 1 }} />
          <span style={{ fontSize: 11, color: ACCENT, minWidth: 80, textAlign: "right" }}>
            {steer}mm·{steered.steer.toFixed(1)}°
          </span>
        </div>
        <GeoView hp={hp} type={type} locks={locks} view={VIEWS[view]!} sel={sel} setSel={setSel} setHP={setHP} />
        <div style={{ display: "flex", gap: 6, marginTop: 10, flexWrap: "wrap" }}>
          <button style={btn} onClick={() => download("hardpoints_equations.txt", swEquations(data.front, data.rear))}>
            ↓ SOLIDWORKS
          </button>
          <button style={btn} onClick={() => download(`${corner}_${type}_xyz.txt`, xyzPoints(C))}>
            ↓ XYZ
          </button>
          <button style={btn} onClick={() => download("hardpoints.json", serializeProject({ data, veh }))}>
            ↓ JSON
          </button>
          <label style={{ ...btn, cursor: "pointer" }}>
            ↑ LOAD
            <input type="file" accept=".json" style={{ display: "none" }} onChange={(e) => void loadFile(e.target.files?.[0])} />
          </label>
        </div>
        <div style={{ display: "grid", gridTemplateColumns: "repeat(auto-fit,minmax(260px,1fr))", gap: 12, marginTop: 14 }}>
          <Plot title="CAMBER vs BUMP" data={swp.rows} y="camber" unit="°" color={ACCENT} />
          <Plot title="BUMP STEER (toe)" data={swp.rows} y="toe" unit="°" color={CY} />
          <Plot title="ROLL CENTRE HEIGHT" data={swp.rows} y="rcH" unit="mm" color={GREEN} />
          <Plot title="HALF-TRACK CHANGE" data={swp.rows} y="halftrack" unit="mm" color={PINK} />
          <Plot title="INSTALLATION RATIO" data={swp.rows} y="ir" unit="—" color="#c084fc" />
        </div>
      </div>
      <div style={{ flex: "1 1 280px", minWidth: 270, maxWidth: 420, padding: 12, borderTop: `1px solid ${GRID}` }}>
        <SectionTitle>CORNER TYPE</SectionTitle>
        <div style={{ display: "flex", gap: 6, marginBottom: 6 }}>
          {([["strut", "MacPherson"], ["dw", "Double wishbone"]] as ["strut" | "dw", string][]).map(([t, l]) => (
            <button key={t} onClick={() => setType(t)} style={{ ...tabBtn(type === t), flex: 1, fontSize: 10 }}>
              {l}
            </button>
          ))}
        </div>
        {type === "dw" && (
          <div style={{ fontSize: 9, color: "#7a7b82", marginBottom: 8, lineHeight: 1.5 }}>
            Hybrid adapter build: <span style={{ color: CY }}>cyan</span>=donor upright (fixed), <span style={{ color: ACCENT }}>orange</span>=adapter-freed (UBJ + upper arm), grey=chassis pickups.
          </div>
        )}
        <SectionTitle style={{ marginTop: 6 }}>HARD POINTS</SectionTitle>
        <div style={{ fontSize: 10, color: "#7a7b82", marginBottom: 8 }}>tap a row to highlight · drag points in the view</div>
        <div style={{ display: "flex", flexDirection: "column", gap: 5 }}>
          {ORDER[type].map((k) => {
            const p = PT[k];
            return (
              <div
                key={k}
                onClick={() => setSel(k)}
                style={{ background: sel === k ? "#1f2128" : PANEL, border: `1px solid ${sel === k ? ACCENT : GRID}`, borderRadius: 6, padding: "7px 9px", cursor: "pointer" }}
              >
                <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: 6 }}>
                  <span style={{ fontSize: 12, fontWeight: 700, color: GRPCOL[p.grp] }}>{k}</span>
                  <div style={{ display: "flex", alignItems: "center", gap: 6 }}>
                    <span style={{ fontSize: 8, color: GRPCOL[p.grp] }}>{p.grp === "upr" ? "UPRIGHT" : p.grp === "adj" ? "ADJ" : "CHASSIS"}</span>
                    <button
                      onClick={(e) => {
                        e.stopPropagation();
                        toggleLock(k);
                      }}
                      style={{
                        background: locks[k] ? ACCENT : "transparent",
                        color: locks[k] ? "#0d0e11" : "#7a7b82",
                        border: `1px solid ${locks[k] ? ACCENT : GRID}`,
                        borderRadius: 4,
                        padding: "2px 6px",
                        fontSize: 8,
                        fontWeight: 700,
                        cursor: "pointer",
                        fontFamily: "'JetBrains Mono',monospace",
                      }}
                    >
                      {locks[k] ? "LOCKED" : "free"}
                    </button>
                  </div>
                </div>
                <div style={{ fontSize: 9, color: "#7a7b82", marginBottom: 5 }}>{p.label}</div>
                <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr 1fr", gap: 5 }}>
                  {[0, 1, 2].map((i) => (
                    <div key={i} style={{ display: "flex", alignItems: "center", gap: 3 }}>
                      <span style={{ fontSize: 10, color: ACCENT, width: 8 }}>{"XYZ"[i]}</span>
                      <input type="number" inputMode="numeric" value={get(hp, k)[i]} onChange={(e) => setComp(k, i, e.target.value)} style={{ ...inp, fontSize: 16, padding: "7px 5px" }} />
                    </div>
                  ))}
                </div>
              </div>
            );
          })}
        </div>
        <SectionTitle style={{ marginTop: 16 }}>STATIC GEOMETRY</SectionTitle>
        <Metrics
          rows={[
            ["Camber", stat.camber, "°"],
            ["Toe", stat.toe, "°"],
            ["Caster", stat.caster, "°"],
            ["KPI", stat.kpi, "°"],
            ["Scrub", stat.scrub, "mm"],
            ["Trail", stat.trail, "mm"],
            ["Bump steer", swp.bsGrad == null ? null : swp.bsGrad * 10, "°/cm"],
          ]}
        />
      </div>
    </div>
  );
}
