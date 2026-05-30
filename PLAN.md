# SIMOOM — Definitive Implementation Plan

> Chassis / suspension design-reference tool for a mid-engine, RWD, lightweight tubular-spaceframe track roadster on a 2009 VW Scirocco Mk3 (PQ35) donor.
>
> This is the build-ready plan. Implementation sessions build directly against it. Every numeric figure tagged DERIVED in the design reference is an **informed starting point to verify against wheel-travel budget and on track** — not a commitment.

---

## 1. Overview & Architecture

### 1.1 The governing idea: one shared truth at the centre

The entire architecture is **one shared TargetSpec + MassSchedule at the centre (`core/spec`)**, with every other module being either a **SOLVER** (places/sizes hardpoints or rates to hit targets) or a **CHECKER** (flags violations) that *hangs off that centre*.

```
                         ┌──────────────────────────┐
                         │        core/spec          │   ← THE CENTRE
                         │  TargetSpec + MassSchedule │     depends_on: []
                         │  CG, %front, axle weights, │
                         │  sprung/unsprung split,    │
                         │  inertias (Izz/Iyy)        │
                         └──────────────────────────┘
                                     ▲
        ┌──────────────┬─────────────┼──────────────┬───────────────┐
        │              │             │              │               │
   kinematics      metrics        rates          brakes           aero
   (validated)   (validated+     (NEXT)          (NEXT)           (NEXT)
        │         pitch new)        │              │               │
        └──────────────┴────────────┴──────────────┴───────────────┘
                                     │
                              ┌──────────────┐
                              │ core/transfer │  ← INTEGRATOR, closes the
                              │ Milliken 3-term│    balance loop (§5–6)
                              │ TLLTD, balance │    built LAST
                              └──────────────┘
                                     │
                              ┌──────────────┐
                              │  core/frame   │  ← 3D beam FEA (later)
                              │  K_T, buckling │
                              └──────────────┘
```

**Design philosophy (§0):** *Design fixes the envelope; the track dials within it.* Effort goes on geometry that cannot change once welded — wheelbase, CG, motion-ratio curves, bump-steer, frame stiffness. Springs/alignment/bar settings are tuned at the circuit.

**Target tagging (§0)** drives tool behaviour, three classes:
- **DERIVED** — tool computes from higher-level choices (you set roll gradient; ARB rate falls out).
- **PREFERENCE** — a trade-off range with no single optimum; tool offers a band + trade-off, you choose.
- **CONSTRAINT** — a bound, not a goal (packaging minimum, regulation, donor-fixed value).

### 1.2 The closed BALANCE LOOP (§5–6) — the reason the tool exists

Geometry (RC heights, anti) + mass (CG, distribution, sprung/unsprung) + rates (roll stiffness F/R) combine to **TLLTD** and thus steady-state under/oversteer. Changing the ARB split (rates) changes TLLTD (transfer) changes the balance flag; changing RC height (geometry/metrics) changes the geometric load-transfer term — that is the loop `core/transfer` exposes and checks.

### 1.3 Division of labour with SolidWorks

The tool **sets and checks** targets (roll/pitch gradient, torsional rigidity, member stress/buckling). **Final validation — full FEA with shells/panels/welds, surfacing — stays in SolidWorks.** The JS beam solver does relative comparison, member sizing, K_T estimate and soft-bay finding; it **cannot** validly do shell/lozenging, stressed-skin panels, weld/fatigue detail, curved members, or large deflection.

### 1.4 Honest caveat threaded throughout

The ride-frequency / roll-gradient method is a respected baseline but arguably over-simplified versus picking targets from an explicit wheel-travel budget. Treat all DERIVED numbers as informed starting points; verify against travel and on track. The flat-ride 10–20% rear-freq offset is a convention, not a law.

---

## 2. Tech-Stack Decision

### 2.1 Verdict: **MODIFY** (keep the stack essentials, harden the config)

**Stack: TypeScript 5.6 + React 18.3 + Vite 5 + Vitest 2 — KEEP.** For a single Windows dev building a numerically-heavy, browser-based, eventually-3D design tool, this is the canonical choice. Vite/Vitest share one transform pipeline; Vitest gives Jest-like ergonomics ideal for the validated-module discipline; the R3F 3D roadmap (§22) lives in this exact stack so no engine switch is needed.

**Scaffold verdict: MODIFY.** The on-disk Phase-0 scaffold (Vite react-ts template, split app/node tsconfigs, project references, isolatedModules, `moduleResolution: bundler`, `jsx: react-jsx`, Vitest sharing Vite transform) is clean and idiomatic with **no defects**. A real `dist/` build plus `*.tsbuildinfo` on disk **prove the toolchain compiled and bundled end-to-end** in the authoring environment. `App.tsx` and `smoke.test.ts` are correct placeholders. The verdict is MODIFY only because the project needs additive config hardening, not because anything is wrong.

### 2.2 Required scaffold changes (apply in the same change as Phase 1 starts)

1. **Enable `noUncheckedIndexedAccess: true` and `exactOptionalPropertyTypes: true`** in `tsconfig.app.json` and `tsconfig.node.json`. The entire numeric core is array/matrix-indexed (vec ops, Gaussian-elimination `solveLin`, LM Jacobian) — these flags catch the silent `undefined`/NaN class of solver bugs. **Prerequisite:** adopt `readonly`-tuple types (`Vec3 = readonly [number,number,number]`, fixed-size matrix rows) so the flag does not force a spray of `!` assertions. **Pilot on `vec.ts` + `solveLin` before committing project-wide;** if the dynamic-size LM Jacobian proves too noisy, scope the flag to `core/*` via a separate tsconfig rather than abandoning it.
2. **Introduce branded unit types** (`core/units.ts`, §4) — single canonical scheme, see conflict resolution below.
3. **Add a path alias `@/ -> src/`** in `vite.config.ts` (`resolve.alias`) and matching `"paths"` in `tsconfig.app.json`.
4. **Split test environments:** default test environment `node` (fast, no jsdom) for `core/**`, `io/**`, `workers/**`; jsdom only for `ui/**`, `viz/**` via `environmentMatchGlobs`. Currently everything runs under jsdom unnecessarily.
5. **Drop vitest globals leakage:** remove `types: ["vitest/globals"]` from `tsconfig.app.json` and `globals: true` from `vite.config.ts`; use the explicit `import { describe, it, expect } from 'vitest'` pattern the smoke test already uses.
6. **REMOVE `recharts` now.** It is in `dependencies`, pulls **66 transitive d3 packages**, and is **imported nowhere in `src/`**. The prototype hand-draws SVG 39× vs only 3 recharts references. Decide the sweep-curve library at first chart use — lowest-friction is hand-drawn SVG (the project already has the idiom); revisit uPlot (perf for many-point sweeps) or visx (SVG primitives matching the diagrams) only if curve density warrants. **Do not pull 66 d3 packages for 3 line charts.**
7. **Add `"engines": { "node": ">=20" }`** to `package.json` and document the Node/PATH setup. (Node is absent on the current dev machine — this is a **developer-environment note, not a blocking risk**, since the build artifacts prove the toolchain works.)
8. **Plan the Web Worker boundary now** for the §18 frame FEA (`new Worker(new URL('./frame.worker.ts', import.meta.url), { type: 'module' })`). Keep `core/*` pure and DOM-free so the heavy linear solve stays off the main thread and the numerics stay testable without jsdom.

### 2.3 Deferred / coupled decisions

- **React 18 → 19:** stay on 18.3 through all core-porting phases. The decision is really a *coupled three-way* call at the Phase 8 (R3F 3D) boundary: React version + R3F major (v8=React18, v9=React19) + `@types/react` major. Decide all three together; not before.
- **State management:** plain React state + `useMemo` now. Add **Zustand** (tiny, worker-friendly) only if prop-drilling the shared spec store becomes painful. Do not add preemptively.
- **Repo layout:** **flat single package.** A monorepo is unjustified for one dev; the `src/core | io | ui | viz` split already gives clean boundaries.
- **Optional libs:** `@react-three/fiber + drei + three` (recommended, Phase 8); `comlink` (optional, worker RPC); `tinybench`/vitest bench (optional, guard solver perf).

---

## 3. Repository Layout (mirrors design-reference §21)

```
src/
  core/
    units.ts            # NEW — branded unit types (THE canonical scheme; defined ONCE)
    types.ts            # NEW — shared cross-module value types (KinematicsCtx, etc.)
    vec.ts              # PORT (validated)
    geometry.ts         # PORT (validated) — owns its own defaults incl. 310mm WC
    spec.ts             # NEW — THE CENTRE: TargetSpec + MassSchedule, depends_on: []
    kinematics.ts       # PORT (validated) — owns rcFromIC
    metrics.ts          # PORT (validated) + NEW pitch-gradient; re-exports rcFromIC
    solver.ts           # PORT (validated) — Levenberg-Marquardt
    rates.ts            # NEXT — §9 springs/dampers/ARB + §9.1 damping
    brakes.ts           # NEXT — §10 bias + torque/thermal
    aero.ts             # NEXT — §11 load + balance
    transfer.ts         # NEXT — §5/§6/§8 Milliken 3-term, TLLTD, balance loop, anti-geom join
    frame/              # LATER — ONE module boundary, sub-folder for testability
      index.ts          #   barrel — downstream imports ONLY from here
      section.ts        #   section props + material library
      element.ts        #   12-DOF beam element
      assemble.ts       #   global K assembly + solve
      checks.ts         #   stress/buckling/K_T checkers
      loadcases.ts      #   §18 quasi-static load cases
  io/
    solidworks.ts       # PORT (validated) — pure serializers (DOM-free)
  workers/
    frame.worker.ts     # LATER — Web Worker boundary for frame FEA
  ui/
    App.tsx             # shell + tab router
    SpecContext.tsx     # shared-truth provider
    tabs/
      EditorTab.tsx  DiagramsTab.tsx  MassTab.tsx  RatesTab.tsx
      BrakesTab.tsx  BalanceTab.tsx   FrameTab.tsx  View3DTab.tsx
  viz/
    GeoView.tsx  ElevationView.tsx  TopView.tsx  SideView.tsx  shared.ts
    three/
      Scene3D.tsx       # Phase 8 — R3F, lazy-loaded
```

**Frame note:** `core/frame/*` is split into 6 files for unit-testability but is **ONE module boundary** externally. Downstream modules import from `core/frame/index.ts` (barrel), never individual sub-files, preserving the §21 `core/frame` module identity.

---

## 4. Resolved Inter-Agent Conflicts (binding decisions)

These were flagged HIGH/MEDIUM by the architecture-coherence verdict. Decisions are binding; implementation sessions follow them.

| # | Conflict | Binding decision |
|---|----------|------------------|
| C1 | **Circular dep `spec ↔ metrics`** (spec wanted `axleGeomFromMetrics()` pulling z_RC from metrics; metrics ctx reads from spec) | **`core/spec` depends on NOTHING downstream.** `axleGeomFromMetrics` (z_RC/h_RA assembly) **moves to `core/transfer`**, which legitimately depends on both spec and metrics. Spec exposes only mass-schedule-derived quantities. Kinematics/metrics receive a plain `KinematicsCtx` value object (see C5), not a back-reference. |
| C2 | **Cycle `spec ↔ geometry`** (spec imported geometry types; geometry wanted spec's tyre radius) | **`core/geometry` owns its own defaults**, including the 310 mm WC / loaded radius as a plain constant. Spec stores `track`/`wheelbase`; `hT = track/2` is computed by the **caller** (the §1 note: hT lives in spec-consumed ctx, not in geometry). Spec does **not** import geometry; geometry does **not** import spec. |
| C3 | **`core/units` specified 3× with incompatible brand schemes** (`{__brand:B}` vs `{__brand:'Mm'}` vs `{__mm:void}`) | **Defined ONCE** in `core/units.ts` using the canonical `Brand<T,B> = T & { readonly __brand: B }` helper. The other two cluster specs are deleted; everything imports from `src/core/units`. |
| C4 | **`rcFromIC` home undecided** (latent metrics↔kinematics cycle) | **`rcFromIC` lives in `core/kinematics`** (tiny pure IC+track→height helper; kinematics needs it to populate `CornerState.rcH`). `core/metrics` **imports/re-exports** it. Graph stays acyclic: `kinematics → (vec, geometry)`; `metrics → (vec, geometry, kinematics)`. No back-edge. |
| C5 | **`KinematicsCtx` placed in geometry** (re-introduces veh/ctx coupling geometry is meant to shed) | **`KinematicsCtx` lives in `core/types.ts`** (or `core/units.ts`) — it is vehicle-level data, not geometry. Both geometry-consumers and spec import it. Geometry stays free of vehicle-level params, even transitionally. |
| C6 | **`spec.validate()` becoming a checker** (centre is not a checker per §0) | **`spec.validate()` is SELF-CONTAINED data validity only:** band membership (cgHeight ∈ 280–340), wheelbase ≥ package-min, sprung-fraction sanity, trackF≠trackR warning. Any check needing a downstream-computed value (TLLTD fights distribution, roll-gradient instability, K_T vs roll stiffness) is a CHECKER and lives in `transfer`/`rates`/`frame`. |
| C7 | **DERIVED targets baked into spec as achieved values** | **Spec holds the user-chosen TARGET value + class + band only** (the immutable goal-of-record). Each downstream module returns its own **achieved-value result object** compared against the spec target by the UI. Spec never stores or computes downstream results → no circular dep. |
| C8 | **IR / motion-ratio curve has no producer** (prototype sweep emits no IR; no spring/damper hardpoint exists) | **Add spring/damper attachment points to `core/geometry`** (lower-arm spring seat + damper top) in Phase 1; extend `kinematics.sweep` to emit an **IR column** (`IR = element displacement / wheel travel`). This is a **Phase-1 task gated before Phase-3 rates** so `core/rates`' declared input is real. Spring IR and damper IR are **separate** inputs. |
| C9 | **Golden values not independent + Node absent** | Golden tier split into **CORRECT** (independent oracle, hand/textbook — must hold forever), **FIDELITY** (reproduces prototype, may change when a documented fix lands), and **FIX-PENDING** (assert the corrected property, never pin the old buggy value). See §7. Generate prototype-derived numbers by **executing the JSX once a JS runtime is installed**; commit the generator script. |

**Deferred decisions** (flagged, not blocking): sprung/unsprung allocation convention (proposed `sprungFraction: Frac` per item, wheel/upright/hub/rotor fully unsprung, arms/spring/driveshaft ~50/50); `solveARBs` over-determination relaxation order (proposed: hold ride-freq, relax the 55–60% band, report actual fraction as a check); roll-gradient exact-vs-simplified denominator (proposed: default exact, warn when ratio > 0.1); in-roll RC vs symmetric-bump RC for the balance geometric term (proposed: ship BalanceTab with explicit "symmetric-bump RC" caveat, add roll sweep later); design-decel `Ax` source-of-truth (proposed: a spec target so bias and ΔW_x cannot desync).

---

## 5. Per-Module Specifications

> Units convention (§1): mm/deg/kg/N at component level; m/N at vehicle level. **Weights are N, accelerations are g at every public boundary; kg→N conversion is forced once at spec entry.** All branded scalars come from `core/units`.

### 5.1 `core/units.ts` — NEW (foundation, blocks everything)

**Responsibility:** Branded scalar unit types + boundary converters. Single defence against silent mm/m, deg/rad, kg/N mixing — the highest-consequence bug class (multiple review lenses flag `W_s` in N-not-kg and frame mm-vs-m). Pure; brands erased at runtime, zero cost.

**Public API (canonical, see C3):**
```ts
export type Brand<T, B extends string> = T & { readonly __brand: B };
export type Mm=Brand<number,'mm'>; M; Mm2; Mm3; Mm4;
export type Deg=Brand<number,'deg'>; Rad;
export type Kg=Brand<number,'kg'>; N; Nm; NmPerRad; NmPerDeg; NPerM; NsPerM;
export type Hz; G; Mps; Frac; Pct; KgM2; Pa;
export const GRAVITY = 9.80665; // m/s² — the one place g lives
export const mm,m,deg,rad,kg,newtons,hz,gAccel: (n:number)=>Brand;
export const mmToM,mToMm,degToRad,radToDeg,nmPerRadToDeg: converters;
export const weight = (mass: Kg): N;  // mass·g — the only kg→N bridge
export const raw = <T extends number>(x:T): number; // unwrap at math boundary
```
**Equations:** `W = m·g` (§1,§4); Nm/rad→Nm/deg ×(π/180) (§9,§17); mm→m (§1).
**Test (node):** compile-time `// @ts-expect-error` asserting `Mm` ⊄ `M`, `Deg` ⊄ `Rad`, `Kg` ⊄ `N`. Runtime: `weight(kg(100))===980.665` (±1e-9), `degToRad(deg(180))≈π`, `mmToM(mm(1570))===1.57`.
**Depends on:** none.
**Risk:** brands don't survive arithmetic — gate function boundaries only; keep `Vec3` as plain `number` triples internally and re-brand at spec/IO boundaries.

### 5.2 `core/types.ts` — NEW (shared value types)

**Responsibility:** Cross-module value types that would otherwise create cycles. Hosts `KinematicsCtx` (C5).
```ts
export interface KinematicsCtx { hT: Mm; wheelbase: Mm; track: Mm; cogH: Mm; brakeBiasF: number }
```
**Depends on:** `core/units`.

### 5.3 `core/vec.ts` — PORT (validated)

**Responsibility:** Pure 3D vector + numerical primitives. Typed port of prototype one-liners (`sub/add/sc/dot/cross/norm/unit/rot/alignRot/lineX/clone`). Operates on plain `Vec3 = readonly [number,number,number]` (NOT branded — hot-loop performance). Hardened with `noUncheckedIndexedAccess` on.

**Public API:** vector ops as above; plus:
```ts
export interface NewtonResult { x:number; converged:boolean; residual:number }
export function newton(f,x0,opts?): NewtonResult; // BEHAVIOUR CHANGE: returns converged flag
export function lineX(p1,p2,p3,p4): Vec2 | null;
```
**Equations:** Rodrigues `rot` (§7), `alignRot` (§7), clamped Newton (tie-rod/upper-arm, §7), 2D line-line `lineX` (IC/RC, §7).
**Test (node, tol 1e-9 to 1e-12 — CORRECT tier):** `cross([1,0,0],[0,1,0])=[0,0,1]`; `norm([3,4,0])=5`; `rot` about z by π/2 maps +x→+y and preserves norm; `alignRot` of parallel vectors returns p unchanged (`sn<1e-9` branch); `lineX` crossing matches hand value, parallel→null. **CRITICAL:** `newton` now returns `{x,converged,residual}` — solve `x²-2=0` → `converged:true`; `f=x²+1` → `converged:false` (regression guard for the silent-failure bug). Pin default opts identical to prototype: `iters=60, tol=1e-8, clamp=0.3, eps=1e-4`.
**Depends on:** none.
**Risk:** `newton` behaviour change ripples into kinematics — callers must check `converged` and return null/NaN on failure so `sweep` can drop the row. Promote magic-number epsilons to named consts but **keep VALUES identical** or goldens shift.

### 5.4 `core/geometry.ts` — PORT (validated)

**Responsibility:** Static hardpoints, link topology, group/colour metadata, draw order, upright pack (UPK), default DW/strut sets (front/rear), donor-lock presets (DLOCK), accessors (`steerAxis`, `topPt`, `get`). **Owns its own defaults including 310 mm WC (C2).** VEH0 removed (migrates to spec). **C8: adds spring/damper attachment points** to PointKey union + ORDER + default sets.

**Public API:**
```ts
export type CornerType='strut'|'dw'; Corner='front'|'rear';
export type PointKey = 'WC'|'spinTip'|'LBJ'|'UBJ'|'T'|'Cf'|'Cr'|'Lf'|'Lr'|'Uf'|'Ur'|'Ro'|'Ri'
                     | 'SpringSeat'|'DamperTop'; // C8 additions
export type Hardpoints = Record<PointKey, Vec3>; // partial-by-type; touch via ORDER[type]
export const PT,ORDER,UPK,LINKS,STRUT,DW,DLOCK;
export const steerAxis,topPt,get; // get() THROWS on missing — no silent undefined
```
**Equations:** steer axis strut=LBJ→T, dw=LBJ→UBJ (§7); contact-patch origin, X fwd / Y outboard(+) / Z up (§1).
**Test (node, CORRECT/structural):** `ORDER[type]` keys ⊆ `PT`; every `LINKS` endpoint + `UPK` member ∈ `ORDER[type]`; `DLOCK.dw` locks exactly `{WC,spinTip,LBJ,Ro}`, `DLOCK.strut={}` (§12 donor-lock); golden default coords byte-for-byte (`STRUT.front.LBJ=[5,-40,150]`, `DW.front.UBJ=[0,-110,490]`); `steerAxis(DW.front,'dw')=[0,-60,340]`.
**Depends on:** `core/vec`, `core/units`.
**Risk:** `Hardpoints` as full `Record` is a lie per type — only ever index `ORDER[type]` keys; `get()` centralises the throw. `DLOCK.dw` is load-bearing for solver Ackermann-unreachable behaviour — do not drop.

### 5.5 `core/spec.ts` — NEW — **THE CENTRE** (§21)

**Responsibility:** Single shared truth: §2 `TargetSpec` (every target tagged DERIVED/PREFERENCE/CONSTRAINT, value+band) + `MassSchedule` (items `{name,mass,x,y,z,bound,sprungFraction}`). Pure derivations: CG(x,y,z), %front, axle weights, cross-weight, **sprung/unsprung corner-mass split** (hard prerequisite for rates), Izz/Iyy inertias (§4). §3 wheelbase-minimum stack-up; §4 CG-by-axle-lift. **`depends_on: []` of any solver/checker (C1). Does NOT compute z_RC (that's transfer, C1). Owns target goals only, not achieved values (C7).**

**Public API:**
```ts
export type TargetClass='DERIVED'|'PREFERENCE'|'CONSTRAINT';
export interface Band<U=number>{min?:U;max?:U}
export interface Target<U=number>{value:U;cls:TargetClass;band?:Band<U>;source?:string}
export type Bound='fixed'|'moveable'|'derived';
export interface MassItem{name:string;mass:Kg;x:Mm;y:Mm;z:Mm;bound:Bound;
  sprungFraction:Frac;corner?:'FL'|'FR'|'RL'|'RR';range?:{axis;min:Mm;max:Mm}}
export interface TargetSpec{totalMass:Target<Kg>;frontPct:Target<Pct>;cgHeight:Target<Mm>;
  wheelbase:Target<Mm>;trackFront:Target<Mm>;trackRear:Target<Mm>;
  rideFreqFront:Target<Hz>;rideFreqRear:Target<Hz>;rollGradient:Target<number>;
  tlltdFront:Target<Pct>;pitchGradientBrake:Target<number>;pitchGradientAccel:Target<number>;
  antiDive:Target<Pct>;antiSquat:Target<Pct>;dampingZetaBump;dampingZetaRebound;
  brakeBiasFront:Target<Pct>;designDecel:Target<G>;torsionalStiffness:Target<NmPerDeg>;
  tyreLoadedRadius:Target<Mm>}
export interface Spec{targets:TargetSpec;massSchedule:MassItem[];stackUp:StackUpSegment[]}
export interface DerivedSpec{cg:CGResult;axle:AxleLoads;corners:SprungSplit;
  inertia:Inertias;wheelbaseMin:Mm;wheelbasePackageOk:boolean}
export const DEFAULT_SPEC: Spec; // provisional §2.1: mass~775kg, frontPct 43, cgH 300, WB 2475, track 1570 F/R
export const cg,axleLoads,sprungSplit,inertias,wheelbaseMinimum,cgHeightFromLift,derive,validate;
```
**Equations:** %front=c/L; Wf=W·c/L, Wr=W·a/L (§4); CG=Σmᵢrᵢ/Σmᵢ (§4); cross-weight=(FR+RL)/W (§4); **CG-by-lift** `h = h_axle + ΔW_rear·L/(W·tan(asin(H/L)))` (§4) — **h_axle DEFINED as static wheel-centre height above ground, suspension locked, tyre-radius change neglected** (review fix); Izz=Σmᵢ(xᵢ²+yᵢ²), Iyy=Σmᵢ(xᵢ²+zᵢ²) about CG (§4,§13 — **do NOT conflate yaw/pitch axes**); wheelbase_min=Σ stack-up segments (§3, package wins per §2.1); sprung corner mass = corner mass − unsprung items − (1−sprungFraction)·shared items.
**Test (node, CORRECT tier):** `cgHeightFromLift` GOLDEN (reviewer-verified): W=10kN, L=2.5m, h_axle=0.3, H=0.4, ΔW_rear backed to give true h=0.5 → recovers **0.500 exactly**. axleLoads reproduces %front=c/L by hand; inertias: two ±r point masses on x → Izz=Iyy=Σm·r² and assert Izz uses (x²+y²), Iyy uses (x²+z²); sprungSplit closure (Σ corner sprung + axle unsprung·g + shared = totalWeight); `validate()` warns at cgHeight 400 (outside band) and at trackF≠trackR (mean-track lateral transfer no longer exact, §5).
**Depends on:** `core/units`, `core/vec`, `core/types`. **(NOT geometry, NOT metrics — C1/C2.)**
**Risks / HIGH-severity review fixes folded in:**
- **W_s/W_s,axle/W_us MUST be WEIGHTS in N**, Ay in g (the single most common silent error). `axleLoads`/`sprungSplit` output branded `N`; mass stays `Kg`; `weight()` is the only bridge. Inertias convert mm→m once at entry.
- **h_axle semantics** documented in param names + docstring + small-angle guard on H/L (review).
- **Sprung/unsprung allocation** is a documented, adjustable convention, not a law — `sprungFraction` per item, error propagates to ride-freq + damper rate.

### 5.6 `core/kinematics.ts` — PORT (validated)

**Responsibility:** Validated forward corner solvers: `buildStrut`, `buildDW`, `makeSolver`, `sweep` (bump sweep, returns travel/camber/toe/rcH/halftrack **+ IR column (C8)** + near-static bump-steer gradient), `staticMetrics`. **Owns `rcFromIC` (C4).** Faithful typed port; behaviour preserved to golden values.

**Public API:**
```ts
export interface CornerState{P:Partial<Record<PointKey,Vec3>>;travel;camber;toe;
  halftrack;rcH:number|null;steer;ir?:number}
export interface Solver{solve(th,dR):CornerState}
export function buildStrut(hp,hT):Solver; buildDW; makeSolver;
export function staticMetrics(hp,type):StaticMetrics; // kpi/caster/scrub/trail/camber/toe
export interface SweepRow{travel;camber;toe;rcH;halftrack;ir} // C8: ir added
export function sweep(hp,type,hT):SweepResult; // {rows, bsGrad}
export function rcFromIC(IC:Vec2|null,WCy,hT):number|null; // C4 home
```
**Equations:** strut/DW kinematic chains (§7); camber=−atan2(sp_z,sp_y) (§1); toe=atan2(sp_x,sp_y) (§1); camber gain d(camber)/d(travel), bump steer d(toe)/d(travel) (§7); **IR = element displacement / wheel travel — a curve, not a constant** (§9, C8).
**Test (node):** **CORRECT tier (hand/textbook oracle):** DW front kpi=10.0080° (=atan2(60,340)), caster=0, scrub=23.5294mm (=(0−150)/340 proj), trail=0; strut front kpi=11.8024°, caster=1.2825°, scrub=8.6567mm, trail=8.3582mm; strut rcH(0)=82.8455mm, DW rcH(0)=15.1807mm — *all independently re-derived and confirmed.* **FIDELITY tier (regression locks vs prototype, NOT correctness oracles):** sweep row shape, front/rear bumpSteer sign flip, steer response. **Pin at the canonical golden ctx (wheelbase 2530 / track 1570 / hT 785 / brakeBiasF 65) — see §7 wheelbase conflict.** **Convergence guard:** no sweep row silently emits NaN; on `newton` failure the row is dropped/flagged.
**Depends on:** `core/vec`, `core/geometry`. (NOT metrics — C4.)
**Risk:** **C8 IR** — before adding the column, confirm spring/damper hardpoints exist in geometry. **Determinism:** iterate sweep by integer index (`th=(i−22)*0.01`) not float accumulation, so row counts are stable across engines (do NOT pin raw row counts — §7). Keep magic-number values identical to prototype.

### 5.7 `core/metrics.ts` — PORT (validated) + NEW pitch-gradient

**Responsibility:** Front/side-view derived metrics + the §8 pitch-gradient addition (the only genuinely new physics in the port tier). Port `elevation`, `sideIC`, `antiDive`, `antiSquat`, `ackermannStatic`, `ackermannDynamic`, `metricsAll`. Re-export `rcFromIC` from kinematics (C4). NEW `pitchGradientSprings`/`antiEffRequired` with review corrections.

**Public API (selected):**
```ts
export function antiDive(hp,type,L,h,brakeBiasFFrac): number|null;
export function antiSquat(hp,type,L,h): number|null;
export function ackermannStatic(hp,type,L,hf): AckStatic;
export function ackermannDynamic(dR,dL,L,track): number|null; // SIGN-FIXED, can return negative
export function metricsAll(hp,type,c:KinematicsCtx): MetricsAll;
export interface PitchInput{W_N:N;h_m:M;L_m:M;a_m:M;c_m:M;KrideFront_Npm:NPerM;KrideRear_Npm:NPerM}
export function pitchGradientSprings(p:PitchInput): PitchResult; // SI inputs
export function antiEffRequired(pitchTarget_degPerG,p:PitchInput): number;
export { rcFromIC } from './kinematics'; // C4
```
**Equations:** RC = contact-patch→IC line ∩ centreline (§7); front-view IC (DW arm intersection; strut lower-arm ∩ perp-to-strut line) (§7); side-view IC by finite difference (§8); **%anti-dive_front = %brake_front·(L/h)·tan(θ_f), θ_f from front CONTACT PATCH** (§8); **%anti-squat_rear = (L/h)·tan(φ_r), φ_r from rear WHEEL CENTRE** (§8); geometric Ackermann %, cot identity (§12); K_pitch = K_ride,f·a² + K_ride,r·c² (§8); **NEW** `pitch_gradient_springs = (W·h)/K_pitch · (180/π) deg/g` and **NEW** `anti_eff_required = 1 − (pitch_target_rad·K_pitch)/(W·h)`.
**Test (node):** **CORRECT tier:** ackermannStatic DW front pct=−57.106%/Y0=1146.4mm, strut front −55.889%/Y0=1151.6mm (independently confirmed); pitch INDEPENDENT hand example: W=7500N, h=0.30, L=2.53, a=1.4421, c=1.0879, KrideF=44000, KrideR=52000 → Kpitch=153048.1 Nm/rad, Mpitch=2250 Nm/g, pitchGradientSprings=0.84232 deg/g, antiEffRequired(1.2)=−0.42464 (negative ⇒ springs alone overshoot soft target). Dimensional sanity: result is deg/g not rad (guards the omitted ×180/π). **FIX-PENDING:** ackermannDynamic on an anti-Ackermann geometry returns NEGATIVE and agrees in sign with ackermannStatic — do not pin the old positive value.
**Depends on:** `core/vec`, `core/geometry`, `core/kinematics`.
**Risks / HIGH-severity review fixes folded in:**
- **ackermannDynamic SIGN BUG** — port MUST fix: identify inner/outer from steer direction, compute signed cot(δ_out)−cot(δ_in); negative (anti-Ackermann) representable. Add test asserting fix; do NOT golden-lock the buggy value.
- **antiDive/antiSquat ||1e-9 guard** — return `null` below a physical x-denominator threshold (IC nearly overhead = physically infinite anti), mirroring `sideIC`. Test the consumed % (±0.5 pp) not the raw IC; add a Richardson stability check and a short-swing-arm test case (the near-horizontal default masks transcription errors).
- **Pitch 'lever' ambiguity** — implement the CORRECTED closed form (lever=L cancels → W·h); document derivation in a code comment so no one re-introduces `lever`.
- **Pitch per-axle split** — `pitchGradientSprings` is a single scalar (spring pitch stiffness), but expose **SEPARATE** `antiEffRequired` keyed to a brake target (front anti-dive, ~1.0–1.6 deg/g) and an accel target (rear anti-squat, ~1.5–2.3 deg/g). One scalar cannot trim two independent per-axle/per-load-case effects.
- **Anti reference-point comment** — document WHY front (WC−IC) and rear (IC−WC) denominators have opposite sense (front IC rearward, rear IC forward) so a refactor doesn't "fix" the asymmetry. Add a sign-pinning test.

### 5.8 `core/solver.ts` — PORT (validated)

**Responsibility:** Levenberg-Marquardt target matcher. Port `lmSolve`, `solveLin`, `TARGETS`/`TOL`/`DEP`, `reachable`. Consumer of the shared spec (solver-local target spec, not the centre).

**Public API:**
```ts
export type MetricKey='camber'|'toe'|'caster'|'kpi'|'scrub'|'rcH'|'camberGain'|'bumpSteer'|'ack'|'antiDive'|'antiSquat';
export const TARGETS,TOL,DEP; export function reachable(key,type,locks):boolean;
export function solveLin(A,b): number[]|null;
export function lmSolve(hp0,type,ctx,free,targets): SolveResult;
```
**Equations:** nonlinear least-squares, residual `(metric−target)/TOL`, normal equations `(JᵀJ+λI)dx=−Jᵀr`, central-difference Jacobian (§7,§12); box constraint ±200mm; λ adaptation; `reachable` gates on DEP membership + unlocked.
**Test (node — outcomes, NOT exact points):** `solveLin` known 3×3 within 1e-10, singular→null. `reachable`: DW `ack` with `DLOCK.dw` and only UBJ/arms free → reachable iff a DEP point is unlocked (pins §12 donor-Ackermann UX). Convergence: free spinTip, target camber=−1.5° → report row `within=true`. Over-determined → rms reported, ≥1 `within=false`, no throw. Box constraint: no coord moves >200mm. **Do NOT golden-lock solved hardpoints** (iteration-path/JIT dependent) — assert post-solve metrics within tolerance.
**Depends on:** `core/vec`, `core/geometry`, `core/kinematics`, `core/metrics`.
**Risk:** `evalx()` must treat the new legitimate `null` metrics (antiDive overhead, ackermann) as clean "unreachable/invalid", not silent whole-solve failure. `noUncheckedIndexedAccess` flags `M[r][c]`/`J[i][j]` — use local row vars, keep numerics identical.

### 5.9 `io/solidworks.ts` — PORT (validated)

**Responsibility:** Pure serializers — `swEquations` (FL_/RL_ linked-equation text), `xyzPoints` (tab-separated XYZ), `serializeProject`, `parseProject` (discriminated result, **surfaces parse errors** — fixes the silent empty-catch). DOM helpers (`download`, FileReader) move to UI.

**Public API:**
```ts
export interface CornerData{type:CornerType;hp:Hardpoints;locks:Locks}
export interface ProjectState{data:{front:CornerData;rear:CornerData};veh:unknown}
export function swEquations(front,rear): string; xyzPoints(corner): string;
export function serializeProject(state): string;
export function parseProject(text): {ok:true;state}|{ok:false;error:string};
```
**Test (node, FIDELITY snapshot):** `swEquations` full string committed verbatim as a snapshot generated FROM the prototype (after a runtime exists); assert byte-equality including the literal `"= ` spacing and FL_/RL_ ordering. `serializeProject→parseProject` round-trips deep-equal; malformed JSON → `{ok:false}` (regression guard).
**Depends on:** `core/geometry`.
**Risk:** no DOM import may leak in (worker/test-clean). `ProjectState.veh: unknown` now; firm + add a version field for migration when spec lands.

### 5.10 `core/rates.ts` — NEXT (§9 + §9.1)

**Responsibility:** Springs, dampers, ARBs from the IR curve. **ONE call returns spring AND damper targets** from the same wheel rate + sprung corner mass. Inverts ride-freq→wheel rate→spring rate; computes axle roll stiffness; **back-solves the two required total axle roll stiffnesses (hence ARB rates) from roll-gradient + TLLTD** (ARB is a DERIVED OUTPUT, 55–60% is a sanity band, not a knob). Recomputes damping when K changes (Cc ∝ √K_w).

**Public API (selected):**
```ts
export interface CornerRateInput{rideFreq:Hz;sprungCornerMass:Kg;springIR:number;damperIR:number;zetaBump;zetaRebound}
export function cornerRates(inp): CornerRateOutput; // wheelRate,springRate,Cc,damperRateBump/Rebound (shaft-ref)
export function axleRollStiffnessFromSprings(kwL,kwR,track): NmPerRad; // 0.5·Kw·t²
export function rollGradient(sprungWeight:N,hs,hRA,kPhiTotal,opts?:{exact?:boolean}): Deg;
export function solveARBs(inp:ARBSolveInput): ARBSolveResult; // back-solves; flags
export function pitchStiffness(kRideF,kRideR,a,c): NmPerRad;
export function flatRideRearFreq(frontFreq,offsetPct=0.15): Hz; // convention not law
export type RateFlag={code:'ARB_OVER_60PCT'|'NEGATIVE_ARB_REQUIRED'|'ROLL_GRADIENT_UNSTABLE'|'OVERDETERMINED_RELAXED_RIDE_RATE';...}
```
**Equations:** K_w=K_spring·IR², f=(1/2π)√(K_w/m), K_spring=(2π·f)²·m/IR² (§9); K_φ,spring=0.5·K_w·t² (full track, per-wheel K_w, factor 0.5 covers both springs — no double-count) (§9); roll_gradient=[W_s·(h_s−h_RA)/K_φ,total]·(180/π) (§9); Cc=2√(K_w·m), C_w=ζ·Cc, **C_damper=C_w/damperIR²** (§9.1); K_pitch=K_ride,f·a²+K_ride,r·c² (§8); K_φ,ARB,axle=K_φ,total,axle−K_φ,spring,axle (§9).
**Test (node, CORRECT hand-verified):** f with Kw=30000 N/m, m=180kg → 2.055 Hz; K_φ,spring with t=1.57m → 36976.5 Nm/rad; Cc=4648.7 Ns/m; damperRateBump(ζ=0.3,IR=0.7)=2846 Ns/m. `solveARBs` springs-exceed-total → `NEGATIVE_ARB_REQUIRED`; over-determined → `OVERDETERMINED_RELAXED_RIDE_RATE` reporting which target relaxed. `ROLL_GRADIENT_UNSTABLE` fires when W_s(h_s−h_RA)/K > 0.1.
**Depends on:** `core/units`, `core/spec` (DerivedSpec: sprungWeight, hs, cornerSprungMass), `core/kinematics` (IR curve), `core/types`.
**Risks / review fixes folded in:**
- **BLOCKED until spec sprung/unsprung split exists** (hard prerequisite — `m_corner,sprung` has no source otherwise).
- **springIR ≠ damperIR** — keep distinct inputs even if defaults equal (spring/damper may not share mounting).
- **roll-gradient missing jacking-feedback term** — exact denominator `K_φ,total − W_s(h_s−h_RA)`; default exact mode, warn if ratio > 0.1.
- **ζ, Cc, C_w are WHEEL-referenced; only C_damper is shaft-referenced** (÷IR²) — document, mirrors spring K_w/K_spring.
- **55–60% ARB fraction is a CHECK band, not a free target** — system is over-determined (2 bars, >2 constraints); hold ride-freq, report actual fraction, flag.
- **W_s in N not kg** — branded `N` enforces (a kg slip is a 9.8× error).
- **Derive damper inside the same function that sets K_spring** so they can never desync.

### 5.11 `core/brakes.ts` — NEXT (§10)

**Responsibility:** (1) dynamic brake bias as a **function of decel** (the bias-vs-decel locus, slope h/L); its value at design decel is the `brakeBias` anti-dive consumes. (2) torque + repeat-stop thermal sizing CHECKING the donor 312/286 mm discs.

**Public API (selected):**
```ts
export function biasFrontAt(inp,ax:G): number; // = pctFront_static + Ax·(h/L)
export function biasLocus(inp,axMin,axMax,steps): {ax;biasFront}[];
export function axleTorques(inp): {front:AxleTorque;rear:AxleTorque}; // torqueWheel=torqueAxle/2
export function caliperCapacity(c:CaliperSpec): Nm; // = nFaces(=2)·μ_pad·F_clamp·R_eff
export function thermal(inp): ThermalResult; // per-rotor energy + single-stop + equilibrium
export function checkDonorDiscs(t,th,d): BrakeFlag[];
export type BrakeFlag={code:'MU_EQUAL_ASSUMPTION'|'CALIPER_UNDERSIZED'|'PEAK_TEMP_EXCEEDED'|'NO_REJECTION_DATA'|'REAR_LOCK_AT_PARTIAL_G';...}
```
**Equations:** W_f,dyn=W_f+W·Ax·(h/L); bias_front=W_f,dyn/W=pctFront+Ax·(h/L) (§10.1); F_brake=m·Ax·g, F_brake,axle=bias_axle·F_brake, T_axle=F_brake,axle·R_tyre, **T_wheel=T_axle/2** (§10.2); caliper develops **2·μ_pad·F_clamp·R_eff ≥ T_wheel·SF**, R_eff=(Ro+Ri)/2 (§10.2); E=½m(v₁²−v₂²), **E_rotor=E_total·bias_axle/2** (§10.2); ΔT≈E_rotor/(m_rotor·c), c≈460 J/kg·K; repeat-stop equilibrium: heat_in_per_lap = heat_rejected.
**Test (node, CORRECT):** biasFront(0)=static pctFront; slope d(bias)/d(Ax)=h/L exactly (two-point check). Torque: m=750kg, Ax=1g, biasF=0.65, rTyre=0.31m → F_brake=7355N, front axle 4780N, T_axle=1482Nm, T_wheel=741Nm. **Caliper factor-of-2:** capacity(nFaces=2)==2×capacity(nFaces=1) (regression guard). Thermal per-rotor: 50→0 m/s, m=750 → E=937500J, front per-rotor=304688J, with m_rotor=5kg,c=460 → ΔT=132.5°C. `PEAK_TEMP_EXCEEDED` when peak+ambient>600; `NO_REJECTION_DATA` when lap rejection absent; `MU_EQUAL_ASSUMPTION` always present on bias.
**Depends on:** `core/units`, `core/spec`.
**Risks / MEDIUM review fixes folded in:**
- **'Ideal bias = W_f,dyn/W' assumes equal F/R μ** — flag `MU_EQUAL_ASSUMPTION`; on this rear-biased mid-engine car with possible staggered tyres the optimum shifts toward the higher-μ axle. Keep as starting estimate.
- **Single-point bias is wrong shape** — expose `biasLocus`; flag `REAR_LOCK_AT_PARTIAL_G` where a fixed split over-biases rear below design g.
- **Caliper torque /2 + factor-of-2 faces** — define `T_wheel=T_axle/2` and `2·μ_pad·F_clamp·R_eff`; distinguish R_tyre (loaded rolling, sets demand) from R_eff (mean pad, sets capacity).
- **Per-rotor energy split** — `E_rotor=E_total·bias_axle/2`, not 100% into one rotor.
- **Donor-disc check needs a numeric threshold** — define pass/fail (peak ΔT+ambient ≤ ~600°C cast iron); single-stop adiabatic is the spike on a rising baseline — repeat-stop fade needs the heat balance, never silently report "adequate".

### 5.12 `core/aero.ts` — NEXT (§11)

**Responsibility:** Aero LOAD and BALANCE only (no CFD/surfaces). Downforce/drag vs speed, balance-vs-speed, ride-height sensitivity (linear dClA/dh, Fz↔dh loop resolved), travel-budget checks. **Feeds `core/transfer` as added VERTICAL axle load (NOT an equivalent ARB delta)** — avoids double-counting. Supplies the platform-height argument to anti-dive.

**Public API (selected):**
```ts
export function downforce(p,v:Mps): N; drag(p,v): N; // ½ρv²·ClA / ½ρv²·CdA
export function aeroAxleLoad(p,v): {front:N;rear:N}; // vertical load, split by %front_aero
export function resolveRideHeight(p,v,rh): {deltaH;clA_effective;pctFront_effective;fz;iterations};
export function travelCheck(p,vTop,rh,budget): AeroFlag[];
export function balanceVsSpeed(p,vMin,vMax,steps,rh?): BalanceVsSpeedRow[];
export type AeroFlag={code:'TRAVEL_BUDGET_EXCEEDED'|'FLOOR_STALL_OUTSIDE_LINEAR_BAND'|'NO_RIDE_HEIGHT_SENSITIVITY';...}
```
**Equations:** F_z=½ρv²·ClA, F_x=½ρv²·CdA, ρ=1.2 (§11); front aero load=F_z·%front_aero (§11); ride-height loop deltaH=Fz/axle-spring-rate, ClA(h)=ClA0+dClA_dh·deltaH, iterate (§11); travel check at vTop vs available (§11).
**Test (node, CORRECT):** Fz at v=50, ClA=1.0, ρ=1.2 → 1500N; double-v → 4× Fz; aeroAxleLoad pctFront=0.4 → front 600, rear 900. `resolveRideHeight` with dClA_dh=0 → deltaH=Fz/k, iterations≤1; with >0 → fixed-point converges, clA_effective>clA0. `TRAVEL_BUDGET_EXCEEDED` when deltaH>available; `NO_RIDE_HEIGHT_SENSITIVITY` when sensitivity requested with 0 coeff.
**Depends on:** `core/units`, `core/spec`, `core/rates` (axle spring rate for ride-height coupling).
**Risks / MEDIUM review fixes folded in:**
- **Aero enters transfer as vertical axle LOAD modifying grip via tyre load-sensitivity, NOT as a stiffer-front-bar equivalent** — document the injection point; keep `aeroAxleLoad`'s return type distinct from any roll-stiffness type (avoid double-count).
- **Ride-height sensitivity is linear about design height; real floors stall** — `FLOOR_STALL_OUTSIDE_LINEAR_BAND` flag + documented validity band; cap fixed-point iterations.

### 5.13 `core/transfer.ts` — NEXT — THE INTEGRATOR (§5/§6/§8)

**Responsibility:** Closes the balance loop. Longitudinal transfer (total CG height), lateral total, **Milliken three-term per-axle decomposition** (elastic + geometric + unsprung), TLLTD(front), the §6 **consistency check** (flag when RC heights + CG + roll-stiffness split imply a TLLTD that fights weight distribution). **Hosts `axleGeomFromMetrics` (z_RC/h_RA assembly — moved here per C1).** Consumes derived brake bias (Ax for ΔW_x), aero axle load (consistency context only), roll stiffnesses (rates). Hosts pitch-gradient consumption split into braking (front anti-dive) and accel (rear anti-squat) cases.

**Public API (selected):**
```ts
export function longitudinalTransfer(W:N,ax:G,h:M,L:M): N; // ΔW_x = W·Ax·(h/L), TOTAL weight/CG
export function lateralTotal(W:N,ay:G,h:M,meanTrack:M): N; // valid only equal F/R track
export function axleLateralTransfer(inp:AxleTransferInput): AxleTransferTerms; // Milliken 3-term
export function tlltd(inp,opts?:{aeroFront?:N;aeroRear?:N}): TLLTDResult;
export function balanceConsistency(inp): TransferFlag[]; // §6
export function pitchGradientSprings(inp,useSprungMass?:boolean): Deg;
export function antiRequired(pitchTargetBrake,pitchTargetAccel,springs): {antiDiveRequired;antiSquatRequired};
export function axleGeomFromMetrics(rcFrontH:Mm,rcRearH:Mm,L:Mm,a:Mm): AxleGeom; // C1: moved here
export type TransferFlag={code:'TLLTD_FIGHTS_DISTRIBUTION'|'MEAN_TRACK_INVALID_ASYMMETRIC'|'CLOSURE_RESIDUAL_HIGH'|'ROLL_INSTABILITY';...}
```
**Equations:** ΔW_x=W·Ax·(h/L), total W and h (§5); ΔW_y,total=W·Ay·(h/t), mean track valid only equal F/R (§5); **ΔW_y,axle = elastic (W_s·Ay/t_axle)·[(K_φ,axle/K_φ,total)·(h_s−h_RA)] + geometric (W_s,axle·Ay/t_axle)·z_RC,axle + unsprung (W_us,axle·Ay/t_axle)·h_us,axle** (Milliken three-term, §5); TLLTD_front=transferFront/(transferFront+transferRear) (§5/§6); baseline front roll-stiffness fraction ≈ static front% **+ ~5 percentage points (additive, not relative)** → understeer (§6); pitch (W·h)/K_pitch·(180/π), lever=L cancels (§8); h_RA = straight-line interp of front/rear z_RC (§5, so three terms sum to total only ~1%).
**Test (node, CORRECT):** **Closure** — build the 750kg car, sum the three terms both axles, assert within **3%** of W·Ay·h/t (reviewer got 1974 vs 1949 N, ~1.3% — the residual is the linear h_RA interp artifact, do NOT assert exact). Elastic knob: increasing kPhiFront raises transferFront and tlltdFront monotonically (more understeer). With zRC_F=zRC_R=h and hRA=h, geometric term collapses. `balanceConsistency`: tlltdFront < pctFront → `TLLTD_FIGHTS_DISTRIBUTION`. `MEAN_TRACK_INVALID_ASYMMETRIC` when trackF≠trackR. `ROLL_INSTABILITY` when W_s(h_s−h_RA)/kPhiTotal → 1.
**Depends on:** `core/units`, `core/spec`, `core/rates`, `core/brakes`, `core/aero`, `core/metrics`. **Built LAST** — the join point of the whole loop.
**Risks / review fixes folded in:**
- **Do NOT inject aero into the elastic Milliken term** — aero is vertical-load context for the grip/consistency check only; keep `aeroFront/aeroRear` in `opts`, out of `axleLateralTransfer`'s elastic math.
- **Closure is approximate** (~3% tolerance, linear h_RA interp).
- **ΔW_x uses TOTAL weight/CG** (correct for axle load/bias/link loads) but spring-deflection pitch uses SPRUNG mass — expose `useSprungMass`, document the asymmetry.
- **Anti split into braking + accel cases** tied to the two separate §2 targets — a single scalar is physically wrong.
- **Mean-track total valid only for equal F/R track** — `MEAN_TRACK_INVALID_ASYMMETRIC`; always use per-axle three-term sum (carries t_axle), mean-track form display-only.
- **In-roll RC, not symmetric-bump RC**, is what the geometric term needs — metrics currently computes only symmetric-bump RC; ship with explicit caveat, add roll sweep later (deferred).

### 5.14 `core/frame/*` — LATER (§17/§18) — ONE module boundary

> Drive sizing with quasi-static load cases × dynamic amplification 1.5–3×. The tool SETS AND CHECKS targets; final SolidWorks shell/panel/weld FEA must MEET them.

**`section.ts`** — section props + material library.
- API: `roundSection(OD,wall)`, `rectSection(B,H,wall)`, `MATERIALS:Record<MaterialId,Material>` (`'T45'|'DOM'|'4130'|'mild'`), `sectionFromSpec`.
- Equations (§15): Round A=(π/4)(D²−d²), I=(π/64)(D⁴−d⁴), **J=2I (exact)**, Z=I/(D/2). Rect A=B·H−b·h, I_x=(B·H³−b·h³)/12.
- **HIGH-SEVERITY FIX:** rect torsion J **MUST be the St-Venant Bredt thin-wall constant** `J_eff = 4·Am²·t/perimeter` (Am = mid-wall enclosed area), **NOT polar I_p (Ix+Iy)**. Using polar moment over-estimates square-longeron torsional stiffness — and K_T is the headline output. Set `warningWarping` flag (Bredt still ignores warping restraint at welded nodes → optimistic; cross-reference shell-FEA caveat).
- Test (node, CORRECT): round OD=30 wall=2 → A=175.93, I=17329 mm⁴, **J/I==2 to 1e-12**. rect 40×40×2 → Bredt J=109786 mm⁴, **assert J ≠ Ix+Iy**; assert `warningWarping` set. Material sanity G≈E/2.6.

**`element.ts`** — 12-DOF Euler-Bernoulli beam element + local→global transform.
- API: `localStiffness(props,mat,L)`, `transform(p0,p1,rollDeg?)`, `globalStiffness`.
- **MEDIUM FIX:** implement the **full per-plane bending block {12EI/L³, 6EI/L², 4EI/L, 2EI/L}** plus EA/L axial and GJ/L torsion — not the literal "12EI/L³ etc." reading, which under-builds node moment transfer and corrupts K_T. Record the Euler-Bernoulli (shear neglected) assumption.
- Test (node, CORRECT): K symmetric to 1e-9; rigid-body modes → K·u≈0; cantilever tip δ=FL³/3EI within 0.5%; pure-torsion twist=T·L/(GJ) within 0.5%; transform orthogonality TᵀT=I; explicit vertical-member (direction-cosine degeneracy) test.

**`assemble.ts`** — global K assembly, BCs, solve K·u=F.
- API: `assembleGlobalK`, `applyBCs`, `solve`.
- **MEDIUM RISK:** convert all mm geometry **once at module entry to a single SI system (m, N, Pa)** — a mm/m slip gives K_T off by orders of magnitude. Return a `conditioning` estimate and `singular` flag (not NaN) for soft bays.
- Test (node): mesh refinement converges to analytic cantilever; under-constrained → `singular:true`; reaction equilibrium ΣR=−ΣF to 1e-6; portal-frame golden from a matrix-structural-analysis text.
- Perf: dense Gauss is O(n³); ~200 nodes = 1200 DOF — borderline. Plan banded solver / worker before this is the bottleneck.

**`checks.ts`** — stress/buckling/K_T checkers + soft-bay report.
- API: `memberChecks`, `torsionalStiffness(frame,hubs,F)`, `softBayReport`.
- Equations (§18/§17): σ=N/A±M·c/I, SF=σ_yield/σ; Euler P_cr=π²·E·I/(Kₑ·Lₑ)², **Kₑ=1 pinned-pinned (conservative for welded nodes — recorded conservatism)**, N_comp<P_cr/SF; **K_T=T/θ, couple T=F·t_front, θ≈(δ_L+δ_R)/t_front → ×180/π**.
- Test (node): K_T golden from a **textbook closed-section torsion result** (Bredt constant computed by hand, J definition stated) — NOT a self-consistent hand calc; order-of-magnitude guard 1e3–1e4 Nm/deg. **Bredt-vs-polar regression at assembly level:** single straight square tube in pure torsion, assert twist matches T·L/(G·J_Bredt) and DIFFERS from T·L/(G·I_polar) by the known ratio — so a regression that swaps J for polar fails loudly. Adding a diagonal to an open bay must INCREASE K_T (monotonic). Flag when K_T < total roll stiffness from rates (§17 tunability criterion).
- **MEDIUM FIX:** beam-only K_T **omits shear panels** which dominate at the cockpit opening — label K_T as **RELATIVE-comparison + soft-bay tool only**, may differ from the panelled structure by a LARGE factor; absolute §17 certification stays in SolidWorks/shell FEA.
- **INCONSISTENCY FIX:** K_T target is **DERIVED as 3–5× the actual computed total roll stiffness**, not the fixed 3000–5000 Nm/deg band (the band only reconciles with the multiplier at the soft ~1.5 deg/g roll-gradient end). Present 3000–5000 as illustrative only; flag when band and multiplier disagree.
- **AMBIGUITY FIX:** reword the "truss can't estimate K_T" claim — a fully-triangulated truss DOES give finite K_T; the real reasons a beam solver is needed are (1) partially-triangulated bays go singular in a pin model, (2) welded nodes transfer moments.

**`loadcases.ts`** — §18 quasi-static cases (bump, braking, cornering, combined, single-wheel kerb strike) × amplification 1.5–3×.
- API: `buildLoadCases(spec,transfer,brakes,pickups,opts)`, `pickupLoads`.
- Depends on `spec`, `transfer`, `brakes`, `kinematics` (link directions) — trails them; stub with hand loads for early element/assemble testing. Adapter-clamp/donor-upright joint is **out of scope** (§18) — supply its load cases only.

**`frame.worker.ts`** (`src/workers/`) — Web Worker boundary; receives serialisable FrameModel+loads+constraints, runs assemble+solve+checks off-thread, posts back. Test the handler function directly (node); serialisation round-trip (`structuredClone`, no class instances).

### 5.15 UI & viz modules (summary — full specs in cluster notes)

- **`ui/App.tsx`** — thin shell: tab router + corner selector; provides `SpecContext`. Decomposes the monolithic prototype App.
- **`ui/SpecContext.tsx`** — shared-truth provider; typed selectors derive `KinematicsCtx` **in ONE place** (retires the two-place ctx desync), sprung/unsprung corner masses, CG/%front/inertias.
- **`ui/tabs/`** — `EditorTab` + `DiagramsTab` (ports), `MassTab` (NEW, edits the centre), `RatesTab`/`BrakesTab`/`BalanceTab`/`FrameTab` (consumers of the NEXT/later modules), `View3DTab` (Phase 8, lazy).
- **`viz/`** — `GeoView`, `ElevationView`, `TopView`, `SideView` (hand-drawn SVG ports; extract magic numbers like 310mm wheel radius to config), `shared.ts` (primitives; **no recharts** — hand-SVG or uPlot/visx for curves).
  - Preserve the contact-patch (front) vs wheel-centre (rear) anti reference labels in `SideView`; ensure `TopView` anti-Ackermann reads negative.
- **`viz/three/Scene3D.tsx`** (Phase 8) — R3F, **animate through the actual `core/kinematics` solve** (no duplicated physics); keep geometry builders pure/testable; lazy-loaded behind `View3DTab`.

---

## 6. Phased Build Sequence (validated chunks)

Each phase is checked green before the next is layered on (design-reference §20). `core/*` stays pure/DOM-free; node test environment for `core/**`+`io/**`+`workers/**`, jsdom only for `ui/**`+`viz/**`.

**Phase 0 — Scaffold hardening** (one change): enable `noUncheckedIndexedAccess`+`exactOptionalPropertyTypes` (pilot on vec/solveLin first), add `@/` alias, split test envs, drop vitest globals leakage, **remove recharts**, add `engines`. Land `core/units.ts` (canonical brands) + `core/types.ts`.

**Phase 1 — Validated port (the "done" tier in TypeScript):**
1. `core/vec.ts` (with `newton` `{x,converged,residual}` change; CORRECT-tier goldens). Remove `smoke.test.ts`.
2. `core/geometry.ts` (golden default coords; **add spring/damper hardpoints — C8**).
3. `core/kinematics.ts` (owns `rcFromIC`; **add IR column to sweep — C8**; CORRECT + FIDELITY goldens at the canonical ctx).
4. `core/metrics.ts` (port + **fix ackermannDynamic sign, antiDive null-on-overhead**; **NEW pitch-gradient** against independent hand math).
5. `core/solver.ts` (test outcomes, not exact points).
6. `io/solidworks.ts` (pure serializers; `parseProject` discriminated result; FIDELITY snapshot).
7. UI backbone: `App.tsx` shell + `SpecContext`; port `EditorTab`/`DiagramsTab`/`viz/*`; move `download`/FileReader to UI; assemble `KinematicsCtx` in ONE place; delete `smoke.test.ts`.

**Phase 2 — The centre:** `core/spec.ts` — TargetSpec + MassSchedule with **sprung/unsprung split** (hard prerequisite for rates), `derive()`/`validate()` (self-contained checks only — C6), §3 stack-up, §4 CG-by-lift (reviewer golden h=0.500). Then `MassTab` (first new tab). **This unblocks rates and transfer.**

**Phase 3 — Rates:** `core/rates.ts` (needs spec sprung mass + IR curve). `RatesTab`.

**Phase 4 — Brakes:** `core/brakes.ts` (needs spec only; parallel with rates). `BrakesTab`.

**Phase 5 — Aero:** `core/aero.ts` (needs rates' axle spring rate for ride-height coupling).

**Phase 6 — Transfer (closes the loop):** `core/transfer.ts` — Milliken three-term, TLLTD, `balanceConsistency`, `axleGeomFromMetrics` (C1), pitch split. `BalanceTab`. **Cluster integration test:** run the full loop on the 750kg fixture — (a) TLLTD lands near pctFront+5pp at baseline ARB split, (b) stiffening the front bar moves TLLTD front, (c) closure residual <3%, (d) all flag codes reachable.

**Phase 7 — Frame FEA:** bottom-up `section → element → assemble → checks → loadcases → frame.worker`, each fully golden-tested before the next (Bredt-J, element matrix, solver). `loadcases` trails transfer/brakes; `element`/`assemble`/`checks` validate with hand loads immediately. `FrameTab`.

**Phase 8 — 3D viz:** install `three`/`@react-three/fiber`/`drei`; pure geometry builders + `Scene3D` + `View3DTab` (lazy). Animate through `core/kinematics`. Reassess React 18→19 + R3F major + `@types/react` as one coupled decision here.

---

## 7. Testing & Validation Discipline

**Golden-value tiering (resolves the independence conflict — C9):** every golden is tagged with provenance.

- **CORRECT** — independent oracle (hand/textbook derivation). Must hold forever. Examples (all independently re-derived and confirmed): DW kpi=10.0080°, scrub=23.5294mm, caster=0/1.2825°, trail=0/8.358mm; strut rcH=82.8455mm, DW rcH=15.1807mm; ackermannStatic DW −57.106%/1146.4mm, strut −55.889%/1151.6mm; round-tube J=2I; cgHeightFromLift h=0.500; the pitch hand example; the rates/brakes/transfer worked numbers.
- **FIDELITY** — reproduces prototype behaviour (a regression lock, NOT a correctness oracle): sweep shape, sideIC magnitudes, swEquations format snapshot. **Generate by executing the prototype JSX once a JS runtime is installed; commit the generator script** (do not hand-transcribe — that is the very transcription risk the suite guards against).
- **FIX-PENDING** — never pin the old buggy value; assert the corrected property (ackermannDynamic returns NEGATIVE on anti-Ackermann and agrees in sign with ackermannStatic; antiDive returns null near-overhead).

**Canonical golden fixture (resolves wheelbase conflict):** ONE committed constants file pins `{wheelbase, trackF, trackR, hT, cogH, brakeBiasF, frontPct}` that **both** the kinematics goldens and `DEFAULT_SPEC` reference. Freeze the kinematics goldens at the prototype ctx (**wheelbase 2530 / track 1570 / hT 785 / brakeBiasF 65**); make `DEFAULT_SPEC`'s wheelbase/CoG either equal it or **explicitly decouple with a comment**. A guard test asserts agreement (or deliberate decoupling). Switching from 2530→2475 shifts the Ackermann golden by 1.24 pp = 25× tolerance — so this guard is mandatory. Note the prototype VEH0 `frontPct:44` vs design-doc 43% divergence — pick one for CoG-marker goldens.

**Other disciplines:**
- **Determinism:** iterate sweeps by integer index, not float accumulation; do NOT pin raw row counts or exact endpoint travel — assert shape invariants (monotonicity, sign relationships) and metric values at interpolated travels.
- **Sensitive finite-difference values** (sideIC): test the *consumed* % (±0.5 pp) not the raw IC; add Richardson stability check + a short-swing-arm test case.
- **Iterative solver:** test outcomes (metrics-within-tolerance, reachability, box constraint, error paths), never exact solved hardpoints.
- **Frame:** assemble in single SI system; assert K_T order-of-magnitude + Bredt-vs-polar regression at the assembly level.
- **Units:** branded types force kg→N and mm→m at boundaries; compile-time `@ts-expect-error` tests guard the brands.
- **Per-golden provenance comment** so a future change knows which assertions may move.
- **Tolerances:** angles 1e-3 deg, lengths 1e-2 mm, masses/forces 1e-3, inertia 1e-2 kg·m², closure 3%, anti % ±0.5 pp, pure algebraic identities 1e-9–1e-12.

---

## 8. Risks & Open Questions

**Environment:**
- **Node absent on the dev machine** — a developer-environment note (the `dist/` + `*.tsbuildinfo` artifacts prove the toolchain compiles/bundles). Must be on PATH before FIDELITY goldens can be generated and before `npm test`/`dev` run. Add `engines` + document setup.

**Technical risks:**
- `noUncheckedIndexedAccess` + array-heavy numerics — adopt readonly-tuple discipline, pilot on vec/solveLin; scope to `core/*` via separate tsconfig if the LM Jacobian is too noisy (do not silently disable the flag).
- Frame dense Gauss O(n³) at ~1200 DOF — design banded/Cholesky + worker boundary before it bottlenecks.
- Bredt-vs-polar J for square longerons (HIGH) — explicit assembly-level regression test.
- Beam-only K_T omits shear panels — label relative-only; certify in SolidWorks.

**Deferred decisions (flagged, choose at the relevant phase):**
1. Sprung/unsprung allocation convention — proposed `sprungFraction: Frac` per item; arms/spring/driveshaft ~0.5, wheel/upright/hub/rotor 0.
2. Per-corner sprung-mass allocation (static split vs RCVD distribution) — affects ride-freq sensitivity.
3. `solveARBs` over-determination relaxation order — proposed: hold ride-freq, relax 55–60% band, report fraction as a check.
4. Roll-gradient denominator — proposed: default exact, warn at ratio > 0.1.
5. In-roll RC vs symmetric-bump RC for the geometric term — ship BalanceTab with caveat, add roll sweep later.
6. Tyre loaded radius home — resolved to geometry default (C2); confirm the WC z=310 golden.
7. Design-decel `Ax` source-of-truth — proposed: a spec target (so bias and ΔW_x cannot desync).
8. Charting library — recharts removed; decide hand-SVG vs uPlot/visx at first sweep-curve.
9. Frame topology authoring + pickup→node mapping (manual vs nearest-node).
10. K_T target policy — resolved to DERIVED (3–5× computed roll stiffness, C in §5.14); 3000–5000 illustrative.
11. Phase-8 React/R3F/@types coupled version decision.
12. Aero into the balance loop — needs a tyre load-sensitivity model the cluster lacks; for v1 aero may only feed travel-budget + balance-vs-speed display without modulating mechanical TLLTD. Confirm scope.
13. Thermal repeat-stop equilibrium needs heat-rejection data not yet in spec — v1 reports single-stop spike + `NO_REJECTION_DATA`, defer fade sizing (or add a cooling field to spec).
14. Brake bias μ split — keep μ-equal idealisation + flag for v1, or add μ_F/μ_R input now.
