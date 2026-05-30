// ui/tabs/AnalysisTab — read-only dashboard wiring the analysis modules (spec → rates → brakes →
// transfer) so the new physics is usable end-to-end. Derived from the design-default spec plus the
// current front/rear geometry's roll-centre heights. A first surfacing; per-module editing tabs
// (Mass/Rates/Brakes/Balance) are the next UI step.

import { useMemo } from "react";
import { DEFAULT_SPEC, derive } from "../../core/spec.ts";
import { GRAVITY } from "../../core/units.ts";
import { elevation } from "../../core/metrics.ts";
import { sweep } from "../../core/kinematics.ts";
import { cornerRates, axleRollStiffnessFromSprings, solveARBs, rollGradient } from "../../core/rates.ts";
import { biasFrontAt, axleTorques, thermal, checkDonorDiscs, type BrakeInput } from "../../core/brakes.ts";
import { tlltd, balanceConsistency, axleGeomFromMetrics, type AxleTransferInput } from "../../core/transfer.ts";
import { Metrics, SectionTitle } from "../components.tsx";
import { GREEN, GRID, PANEL } from "../../styles/theme.ts";
import { useSpec } from "../SpecContext.tsx";

function Flags({ items }: { items: { code: string; message: string }[] }) {
  if (!items.length) return <div style={{ fontSize: 10, color: GREEN }}>no flags</div>;
  return (
    <div style={{ display: "flex", flexDirection: "column", gap: 4, marginTop: 4 }}>
      {items.map((f, i) => (
        <div key={i} style={{ fontSize: 10, color: "#f0a0a0", background: "#241a1a", border: "1px solid #5a2a2a", borderRadius: 4, padding: "5px 8px" }}>
          <b>{f.code}</b> — {f.message}
        </div>
      ))}
    </div>
  );
}

export function AnalysisTab() {
  const { data, veh } = useSpec();

  const result = useMemo(() => {
    try {
      const spec = DEFAULT_SPEC;
      const t = spec.targets;
      const d = derive(spec);

      // roll-centre heights from the current geometry
      const elF = elevation(data.front.hp, data.front.type, veh.ftrack / 2);
      const elR = elevation(data.rear.hp, data.rear.type, veh.rtrack / 2);
      const rcF = elF.rcH;
      const rcR = elR.rcH;

      // motion ratio near static, per axle, from the sweep
      const irAt0 = (hp: typeof data.front.hp, type: typeof data.front.type, hT: number): number => {
        const rows = sweep(hp, type, hT).rows;
        let best = rows[0];
        for (const r of rows) if (Math.abs(r.travel) < Math.abs((best?.travel ?? 1e9))) best = r;
        return best?.ir ?? 1;
      };
      const irF = irAt0(data.front.hp, data.front.type, veh.ftrack / 2);
      const irR = irAt0(data.rear.hp, data.rear.type, veh.rtrack / 2);

      // rates
      const rF = cornerRates({ rideFreqHz: t.rideFreqFront.value, sprungCornerMassKg: d.sprung.frontSprungCornerKg, springIR: irF, damperIR: irF, zetaBump: t.dampingZetaBump.value, zetaRebound: t.dampingZetaRebound.value });
      const rR = cornerRates({ rideFreqHz: t.rideFreqRear.value, sprungCornerMassKg: d.sprung.rearSprungCornerKg, springIR: irR, damperIR: irR, zetaBump: t.dampingZetaBump.value, zetaRebound: t.dampingZetaRebound.value });
      const tF = veh.ftrack / 1000;
      const tR = veh.rtrack / 1000;
      const kPhiSpringF = axleRollStiffnessFromSprings(rF.wheelRateNpm, rF.wheelRateNpm, tF);
      const kPhiSpringR = axleRollStiffnessFromSprings(rR.wheelRateNpm, rR.wheelRateNpm, tR);

      const sprungWeightN = d.sprung.sprungMassKg * GRAVITY;
      const aMm = t.wheelbase.value * (1 - d.axle.frontPct / 100); // CG behind front
      const geom = rcF != null && rcR != null ? axleGeomFromMetrics(rcF, rcR, t.wheelbase.value, aMm) : null;
      const hsM = d.cg.z / 1000; // proxy: total CG height for sprung CG
      const hRAM = geom ? geom.hRAatCGmm / 1000 : 0.05;

      const arb = solveARBs({
        sprungWeightN,
        hsM,
        hRAM,
        rollGradientTargetDeg: t.rollGradient.value,
        tlltdFrontFrac: t.tlltdFront.value / 100,
        kPhiSpringFrontNmRad: kPhiSpringF,
        kPhiSpringRearNmRad: kPhiSpringR,
      });
      const rg = rollGradient(sprungWeightN, hsM, hRAM, arb.kPhiTotalNmRad);

      // brakes
      const brakeInp: BrakeInput = { massKg: d.cg.totalMassKg, pctFrontStatic: d.axle.frontPct / 100, cgHeightM: t.cgHeight.value / 1000, wheelbaseM: t.wheelbase.value / 1000, tyreRadiusM: t.tyreLoadedRadius.value / 1000 };
      const ax = t.designDecel.value;
      const biasF = biasFrontAt(brakeInp, ax);
      const torq = axleTorques(brakeInp, ax, biasF);
      const therm = thermal({ massKg: brakeInp.massKg, v1: 50, v2: 0, biasFront: biasF, mRotorFrontKg: 5.5, mRotorRearKg: 4.5 });
      const capF = 1600; // representative donor front caliper capacity (Nm) — placeholder
      const brakeFlags = checkDonorDiscs({ wheelTorqueDemandNm: torq.front.wheelTorqueNm, caliperCapacityNm: capF, safetyFactor: 1.5, peakRotorTempC: therm.dTFrontC + 40, hasRejectionData: false });

      // transfer / balance
      const ws = sprungWeightN;
      const mkAxle = (sprungCornerKg: number, unsprungAxleKg: number, kPhiAxle: number, trackMm: number, zRC: number | null): AxleTransferInput => ({
        WsN: ws,
        WsAxleN: sprungCornerKg * 2 * GRAVITY,
        WusAxleN: unsprungAxleKg * GRAVITY,
        ay: 1,
        tAxleM: trackMm / 1000,
        kPhiAxleNmRad: kPhiAxle,
        kPhiTotalNmRad: arb.kPhiTotalNmRad,
        hsM,
        hRAM,
        zRCAxleM: (zRC ?? 0) / 1000,
        husAxleM: t.tyreLoadedRadius.value / 1000,
      });
      const balance =
        rcF != null && rcR != null
          ? tlltd(mkAxle(d.sprung.frontSprungCornerKg, d.sprung.frontUnsprungAxleKg, arb.kPhiTotalFrontNmRad, veh.ftrack, rcF), mkAxle(d.sprung.rearSprungCornerKg, d.sprung.rearUnsprungAxleKg, arb.kPhiTotalRearNmRad, veh.rtrack, rcR))
          : null;
      const balanceFlags = balance
        ? balanceConsistency({ tlltdFront: balance.tlltdFront, pctFrontStatic: d.axle.frontPct / 100, trackFrontMm: veh.ftrack, trackRearMm: veh.rtrack, WsN: ws, hsM, hRAM, kPhiTotalNmRad: arb.kPhiTotalNmRad })
        : [];

      return { d, rcF, rcR, rF, rR, arb, rg, biasF, torq, therm, brakeFlags, balance, balanceFlags, error: null as string | null };
    } catch (e) {
      return { error: (e as Error).message } as { error: string };
    }
  }, [data, veh]);

  if ("error" in result && result.error) {
    return <div style={{ padding: 12, color: "#f0a0a0" }}>Analysis error: {result.error}</div>;
  }
  const r = result as Exclude<typeof result, { error: string }>;
  const card = { background: PANEL, border: `1px solid ${GRID}`, borderRadius: 8, padding: 12 } as const;

  return (
    <div style={{ padding: 12, display: "grid", gridTemplateColumns: "repeat(auto-fit,minmax(320px,1fr))", gap: 12 }}>
      <div style={card}>
        <SectionTitle>MASS &amp; CG (design-default spec)</SectionTitle>
        <Metrics
          rows={[
            ["Total mass", r.d.cg.totalMassKg, "kg"],
            ["%front", r.d.axle.frontPct, "%"],
            ["CG height", r.d.cg.z, "mm"],
            ["CG behind front", r.d.cg.x, "mm"],
            ["Front axle", r.d.axle.frontN, "N"],
            ["Rear axle", r.d.axle.rearN, "N"],
            ["Sprung", r.d.sprung.sprungMassKg, "kg"],
            ["Unsprung", r.d.sprung.unsprungMassKg, "kg"],
            ["Yaw inertia Izz", r.d.inertia.Izz, "kg·m²"],
            ["Pitch inertia Iyy", r.d.inertia.Iyy, "kg·m²"],
          ]}
        />
      </div>

      <div style={card}>
        <SectionTitle>RATES &amp; DAMPING</SectionTitle>
        <Metrics
          rows={[
            ["Front wheel rate", r.rF.wheelRateNpm / 1000, "N/mm"],
            ["Rear wheel rate", r.rR.wheelRateNpm / 1000, "N/mm"],
            ["Front spring rate", r.rF.springRateNpm / 1000, "N/mm"],
            ["Rear spring rate", r.rR.springRateNpm / 1000, "N/mm"],
            ["Front damper (bump)", r.rF.damperBumpShaftNsPerM, "Ns/m"],
            ["Front damper (reb.)", r.rF.damperReboundShaftNsPerM, "Ns/m"],
            ["Roll gradient", r.rg.deg, "°/g"],
            ["ARB front share", r.arb.fracFront * 100, "%"],
            ["ARB rear share", r.arb.fracRear * 100, "%"],
          ]}
        />
        <Flags items={r.arb.flags} />
      </div>

      <div style={card}>
        <SectionTitle>BRAKES</SectionTitle>
        <Metrics
          rows={[
            ["Front bias @ design", r.biasF * 100, "%"],
            ["Brake force", r.torq.brakeForceN, "N"],
            ["Front wheel torque", r.torq.front.wheelTorqueNm, "Nm"],
            ["Rear wheel torque", r.torq.rear.wheelTorqueNm, "Nm"],
            ["Front rotor ΔT (1 stop)", r.therm.dTFrontC, "°C"],
            ["Rear rotor ΔT (1 stop)", r.therm.dTRearC, "°C"],
          ]}
        />
        <Flags items={r.brakeFlags} />
      </div>

      <div style={card}>
        <SectionTitle>BALANCE (TLLTD)</SectionTitle>
        {r.balance ? (
          <Metrics
            rows={[
              ["TLLTD front", r.balance.tlltdFront * 100, "%"],
              ["Front transfer", r.balance.frontN, "N"],
              ["Rear transfer", r.balance.rearN, "N"],
              ["Front RC", r.rcF, "mm"],
              ["Rear RC", r.rcR, "mm"],
              ["— elastic (F)", r.balance.front.elasticN, "N"],
              ["— geometric (F)", r.balance.front.geometricN, "N"],
              ["— unsprung (F)", r.balance.front.unsprungN, "N"],
            ]}
          />
        ) : (
          <div style={{ fontSize: 11, color: "#7a7b82" }}>roll centres undefined for current geometry</div>
        )}
        <Flags items={r.balanceFlags} />
      </div>
    </div>
  );
}
