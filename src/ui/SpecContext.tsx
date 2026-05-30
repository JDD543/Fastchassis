// ui/SpecContext — shared app state + the single place KinematicsCtx is assembled.
//
// In Phase 1 `veh` is still the loose prototype object; Phase 2 replaces it with core/spec's
// TargetSpec + MassSchedule (the real centre). The context boundary stays the same so that
// swap is localised. brakeBiasF is stored as a percent here and converted to a fraction ONCE
// in ctxFor — the prototype divided by 100 in two places (a desync risk), this does it once.

import { createContext, useContext, useMemo, useState, type ReactNode } from "react";
import { clone } from "../core/vec.ts";
import { STRUT, DW, DLOCK, type CornerType, type Corner, type Hardpoints, type Locks } from "../core/geometry.ts";
import { mm } from "../core/units.ts";
import type { KinematicsCtx } from "../core/types.ts";

export interface CornerData {
  type: CornerType;
  hp: Hardpoints;
  locks: Locks;
}
export interface Veh {
  wheelbase: number;
  ftrack: number;
  rtrack: number;
  cogH: number;
  frontPct: number;
  brakeBiasF: number; // percent (0..100)
}
export interface ProjectData {
  front: CornerData;
  rear: CornerData;
}

/** Provisional vehicle params (§2.1) — migrates into core/spec in Phase 2. */
export const VEH0: Veh = { wheelbase: 2530, ftrack: 1570, rtrack: 1570, cogH: 300, frontPct: 44, brakeBiasF: 65 };

const defaultData = (): ProjectData => ({
  front: { type: "strut", hp: clone(STRUT.front), locks: {} },
  rear: { type: "strut", hp: clone(STRUT.rear), locks: {} },
});

export interface SpecState {
  data: ProjectData;
  veh: Veh;
  setData: React.Dispatch<React.SetStateAction<ProjectData>>;
  setVeh: React.Dispatch<React.SetStateAction<Veh>>;
  ctxFor: (corner: Corner) => KinematicsCtx;
}

const Ctx = createContext<SpecState | null>(null);

export function SpecProvider({ children }: { children: ReactNode }) {
  const [data, setData] = useState<ProjectData>(defaultData);
  const [veh, setVeh] = useState<Veh>(VEH0);

  const value = useMemo<SpecState>(
    () => ({
      data,
      veh,
      setData,
      setVeh,
      ctxFor: (corner: Corner): KinematicsCtx => {
        const track = corner === "front" ? veh.ftrack : veh.rtrack;
        return {
          hT: mm(track / 2),
          wheelbase: mm(veh.wheelbase),
          track: mm(track),
          cogH: mm(veh.cogH),
          brakeBiasF: veh.brakeBiasF / 100, // percent → fraction, ONCE
        };
      },
    }),
    [data, veh],
  );

  return <Ctx.Provider value={value}>{children}</Ctx.Provider>;
}

export function useSpec(): SpecState {
  const v = useContext(Ctx);
  if (!v) throw new Error("useSpec must be used within <SpecProvider>");
  return v;
}

/** Default corner data + lock presets when switching corner type. */
export function newCornerData(type: CornerType, corner: Corner): CornerData {
  return { type, hp: clone((type === "dw" ? DW : STRUT)[corner]), locks: { ...DLOCK[type] } };
}
