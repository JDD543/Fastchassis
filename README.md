# SIMOOM — chassis & suspension design tool

An interactive vehicle-dynamics tool for a mid-engine, RWD, lightweight tubular-spaceframe
track roadster on a 2009 VW Scirocco Mk3 (PQ35) donor. TypeScript + React + Vite.

One shared **target spec + mass schedule** sits at the centre; every other module is a
**solver** (places/sizes hardpoints or rates to hit targets) or a **checker** (flags
violations) hanging off it.

## Tabs

- **Editor** — strut / double-wishbone hardpoint editing with a draggable 2D view, live
  bump-sweep plots (camber, bump-steer, roll-centre, half-track, installation ratio) and
  SolidWorks / XYZ / JSON export.
- **Diagrams** — front-elevation roll centres, top-down Ackermann construction, side-view
  roll axis and anti-dive / anti-squat.
- **Solver** — Levenberg–Marquardt target matcher: free/locked points moved to hit kinematic
  targets.
- **Analysis** — derived mass / CG / inertia, spring & damper rates, roll gradient, ARB split,
  brake bias / torque / thermal, and the TLLTD balance loop.

## Modules (`src/core`)

`units` · `vec` · `geometry` · `kinematics` · `metrics` · `solver` · `spec` (the centre) ·
`rates` · `brakes` · `aero` · `transfer` · `frame/*` (3D beam FEA) · `io/solidworks`.

The engineering reference (equations, targets, sources) is `SIMOOM_Design_Reference.md`;
`PLAN.md` is the build plan and `DESIGN_REVIEW.md` the critical review of the reference.

## Develop

```bash
npm install
npm run dev        # http://localhost:5173
npm test           # validated-module test suite (Vitest)
npm run typecheck
npm run build      # → dist/
```

## Deploy

Pushing to `main` builds and publishes to GitHub Pages via `.github/workflows/deploy.yml`
(enable **Settings → Pages → Source: GitHub Actions** once).

---

*All design figures are starting bands and rules of thumb to be verified against measured data
and on track. Built with [Claude Code](https://claude.com/claude-code).*
