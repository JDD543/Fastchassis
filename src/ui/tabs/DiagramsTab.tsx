// ui/tabs/DiagramsTab — vehicle-level construction diagrams (roll axis, Ackermann, anti-geo).

import { useMemo, useState } from "react";
import { makeSolver } from "../../core/kinematics.ts";
import { elevation, sideIC, antiDive, antiSquat, ackermannStatic, ackermannDynamic } from "../../core/metrics.ts";
import { ElevationView, TopView, SideView } from "../../viz/diagrams.tsx";
import { SectionTitle } from "../components.tsx";
import { ACCENT, CY, GREEN, GRID, inp, PANEL, PINK } from "../../styles/theme.ts";
import { useSpec, type Veh } from "../SpecContext.tsx";
import { fmt } from "../../styles/theme.ts";

export function DiagramsTab() {
  const { data, veh, setVeh } = useSpec();
  const F = data.front;
  const R = data.rear;

  const solF = useMemo(() => makeSolver(F.hp, F.type, veh.ftrack / 2), [F, veh.ftrack]);
  const elF = useMemo(() => elevation(F.hp, F.type, veh.ftrack / 2), [F, veh.ftrack]);
  const elR = useMemo(() => elevation(R.hp, R.type, veh.rtrack / 2), [R, veh.rtrack]);
  const [steer, setSteer] = useState(0);
  const dR = useMemo(() => solF.solve(0, steer).toe, [solF, steer]);
  const dL = useMemo(() => -solF.solve(0, -steer).toe, [solF, steer]);
  const icF = useMemo(() => sideIC(F.hp, F.type), [F]);
  const icR = useMemo(() => sideIC(R.hp, R.type), [R]);
  const adF = useMemo(() => antiDive(F.hp, F.type, veh.wheelbase, veh.cogH, veh.brakeBiasF / 100), [F, veh]);
  const asR = useMemo(() => antiSquat(R.hp, R.type, veh.wheelbase, veh.cogH), [R, veh]);
  const ackS = useMemo(() => ackermannStatic(F.hp, F.type, veh.wheelbase, veh.ftrack / 2), [F, veh.wheelbase, veh.ftrack]);
  // dR (from +steer) = inner-lock angle, dL = outer-lock angle → signed (anti-Ackermann negative)
  const ackD = useMemo(() => ackermannDynamic(dR, dL, veh.wheelbase, veh.ftrack), [dR, dL, veh.wheelbase, veh.ftrack]);

  const setV = (k: keyof Veh, val: string) => setVeh((v) => ({ ...v, [k]: parseFloat(val) || 0 }));
  const pair = { display: "grid", gridTemplateColumns: "repeat(auto-fit,minmax(320px,1fr))", gap: 12 } as const;

  return (
    <div style={{ padding: 12 }}>
      <SectionTitle>VEHICLE PARAMETERS</SectionTitle>
      <div style={{ display: "grid", gridTemplateColumns: "repeat(auto-fit,minmax(120px,1fr))", gap: 8, marginBottom: 10 }}>
        {([["wheelbase", "Wheelbase mm"], ["ftrack", "Front track mm"], ["rtrack", "Rear track mm"], ["cogH", "CoG height mm"], ["frontPct", "Front mass %"], ["brakeBiasF", "Front brake %"]] as [keyof Veh, string][]).map(([k, l]) => (
          <div key={k} style={{ background: PANEL, border: `1px solid ${GRID}`, borderRadius: 6, padding: "6px 8px" }}>
            <div style={{ fontSize: 9, color: "#7a7b82", marginBottom: 3 }}>{l}</div>
            <input type="number" inputMode="numeric" value={veh[k]} onChange={(e) => setV(k, e.target.value)} style={{ ...inp, fontSize: 16, padding: "6px 5px" }} />
          </div>
        ))}
      </div>
      <div style={{ display: "flex", alignItems: "center", gap: 8, marginBottom: 14 }}>
        <span style={{ fontSize: 11, color: "#7a7b82" }}>STEER</span>
        <input type="range" min={-40} max={40} value={steer} onChange={(e) => setSteer(+e.target.value)} style={{ accentColor: ACCENT, flex: 1, maxWidth: 360 }} />
        <span style={{ fontSize: 11, color: ACCENT, minWidth: 130, textAlign: "right" }}>
          rack {steer} · R {dR.toFixed(1)}° L {dL.toFixed(1)}°
        </span>
      </div>
      <div style={pair}>
        <ElevationView title={`FRONT AXLE — ${F.type === "dw" ? "double wishbone" : "strut"}`} el={elF} cogH={veh.cogH} />
        <ElevationView title={`REAR AXLE — ${R.type === "dw" ? "double wishbone" : "strut"}`} el={elR} cogH={veh.cogH} />
      </div>
      <div style={{ marginTop: 12 }}>
        <TopView veh={veh} ackS={ackS} ackD={ackD} />
      </div>
      <div style={{ ...pair, marginTop: 12 }}>
        <SideView mode="rollaxis" veh={veh} rcF={elF.rcH} rcR={elR.rcH} />
        <SideView mode="antidive" veh={veh} icF={icF} icR={icR} adF={adF} asR={asR} />
      </div>
      <div style={{ marginTop: 12, fontSize: 10, color: "#7a7b82", lineHeight: 1.7 }}>
        <b style={{ color: "#bcbdc4" }}>Reading:</b> elevation lines run from each contact patch through that side's instant centre → cross the centreline at the{" "}
        <b style={{ color: GREEN }}>roll centre</b>; gap up to the <b style={{ color: PINK }}>CoG</b> is the roll-moment arm. Front RC {fmt(elF.rcH)} / rear RC {fmt(elR.rcH)} mm. Top view:{" "}
        <b style={{ color: ACCENT }}>steering-arm lines</b> should converge at the <b style={{ color: GREEN }}>rear-axle centre</b> for 100% Ackermann. Side views show the{" "}
        <b style={{ color: GREEN }}>roll axis</b> and <b style={{ color: ACCENT }}>anti-dive</b>/<b style={{ color: CY }}>anti-squat</b>.
      </div>
    </div>
  );
}
