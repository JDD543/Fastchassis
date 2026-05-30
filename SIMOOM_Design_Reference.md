# Project SIMOOM — Design Reference

*Mid-engine, RWD, lightweight tubular-chassis track roadster. Donor: 2009 VW Scirocco Mk3 (PQ35).*
*Working codename "SIMOOM" (a hot desert wind) — rename freely.*

This is the human-facing engineering reference: the equations, the targets with their
reasoning and sources, and the design principles. It is the companion to the interactive
tool (kinematics + solver) and to the project memory file used by the coding agent.

*Revision note (2026-05-30): equations and scoping corrected per the multi-agent design review
in `DESIGN_REVIEW.md` — pitch gradient (§8), brakes (§10), square-tube torsion (§18), roll
gradient + sprung/unsprung split (§9), Ackermann sign (§12), roll-centre in-roll case (§7),
aero ride-height model (§11), and unit discipline (§4/§5). See `PLAN.md` for the build.*

---

## 0. How to read this document

Every target is tagged:

- **[DERIVED]** — computable from other choices. The tool can hand you a number. You set the
  *higher-level* target (e.g. a roll gradient) and these fall out (e.g. ARB rate).
- **[PREFERENCE]** — a compromise with no single optimum. The tool offers a *range plus the
  trade-off*, and you choose. Final design will usually make these adjustable anyway.
- **[CONSTRAINT]** — a bound, not a goal (packaging minimum, regulation, donor-fixed value).

Guiding principle: **design fixes the envelope; the track dials within it.** Springs,
alignment and bar settings get tuned at the circuit. Wheelbase, CG, motion-ratio curves,
bump-steer behaviour, and frame stiffness cannot be changed once welded — so those are
where the real design effort goes.

---

## 1. Coordinate system and sign conventions

- **X** forward, **Y** outboard to the right (+), **Z** up. Right-handed.
- Origin at the tyre **contact patch** of the corner being modelled.
- Units: mm, degrees, kg, N. Vehicle-level work uses m and N where noted.
- Camber: negative = top of tyre leans in (motorsport convention used here).
- Toe: positive = toe-in (leading edges closer).
- Track half-width `hT = track / 2`. Front corner uses front track; rear uses rear track.

---

## 2. Vehicle target spec (the spine)

Everything downstream consumes these. Recommended starting bands for a light, non-aero
track car, with the reasoning:

| Target | Class | Starting band | Why / source |
|---|---|---|---|
| Total mass | [PREFERENCE] | minimise; ~700–850 kg dry | Lower mass beats more power on tight tracks; less of everything (brakes, tyre load, inertia). |
| Weight distribution %front | [PREFERENCE] | 42–46% front (mid-engine) | Mid-engine sits rear-biased; slight rear bias aids traction, costs a little entry stability. |
| CG height | [PREFERENCE] | target ~300 mm (band 280–340) | Sets all load transfer; low roadster seating + low engine make ~300 mm realistic. |
| Wheelbase | [PREFERENCE] / [CONSTRAINT] | ~2450–2500 mm (provisional) | Track × ~1.55–1.6; shorter than donor (2578) for agility; confirm against packaging (§3). |
| Track F/R | [PREFERENCE] | ~1570 mm F/R (donor anchor) | Scirocco Mk3 (~1571/1575); reuses donor hub/offset/PCD; widen later if tyres/arms allow. |
| Ride frequency F | [DERIVED] | 1.5–2.5 Hz (non-aero race) | Penske/3DM/OptimumG bands. |
| Ride frequency R | [DERIVED] | ~10–20% above front (flat ride) | Olley flat-ride; see §9 caveat. |
| Roll gradient | [DERIVED] | 0.7–1.5 deg/g (≈0.2–0.7 if very stiff) | OptimumG tech tip. |
| TLLTD (front) | [DERIVED] | static front weight % + ~5 pp | OptimumG / Giaraffa baseline (additive points, §6). |
| Pitch gradient (brake) | [DERIVED] | ~1.0–1.6 deg/g | ADAMS design practice. |
| Pitch gradient (accel) | [DERIVED] | ~1.5–2.3 deg/g | ADAMS design practice. |
| Anti-dive | [DERIVED] | low; 0–30% | Solved from pitch gradient (§8). |
| Anti-squat | [DERIVED] | low; 0–30% | Solved from pitch gradient (§8). |
| Damping ratio ζ | [DERIVED] | ~0.2–0.4 bump, 0.4–0.7 rebound | From wheel rate + sprung mass (§9.1). |
| Brake bias (front) | [DERIVED] | = dynamic front load fraction | From CG/wheelbase/decel; feeds anti-dive (§10). |
| Brake torque / thermal | [DERIVED] | size for repeat-stop | Mass × decel × radius; check donor discs (§10). |
| Downforce / aero balance | [PREFERENCE/INPUT] | low/none for now | Feeds balance + ride-vs-speed (§11); no CFD. |
| Static camber / caster / toe | [PREFERENCE] | tune on track | Tyre/track dependent; deferred. |
| Chassis torsional stiffness | [DERIVED] | ≥ total roll stiffness; aim 3–5× | SAE 2000-01-3554; see §17. |

**Honest caveat that applies to the whole [DERIVED] column:** the ride-frequency /
roll-gradient method is a respected baseline, but serious practitioners argue it is
over-simplified versus picking targets from an explicit wheel-travel budget. Treat these
as informed starting points, then verify against travel and on track.

### 2.1 Provisional starting set (anchored to the donor track)

These are first-cut numbers to start the geometry from, not commitments:

```
Track (F/R)   ≈ 1570 mm        ← anchor: Scirocco Mk3 donor (~1571/1575); equalised F/R
Wheelbase     ≈ 2450–2500 mm   ← track × ~1.55–1.6 (agility-biased); donor is 2578 mm
CG height     ≈ 300 mm         ← design target (low roadster seating + low engine)
%front        ≈ 43% (57% rear) ← mid-engine RWD starting balance
```

Reasoning chain: track is the firm anchor because we reuse the donor uprights/hubs (PCD,
offset, bearing), so ~1570 mm is the natural starting width and can be widened later only as
far as new arms and tyre/bodywork clearance allow. Wheelbase is **not** derived from track —
it is chosen — but the ~1.5–1.7 wheelbase/track band gives a sane window, and biasing short
(≈1.56, ~2450 mm) suits a light track car and trims a little off the donor's 2578 mm. The hard
check is §3: the mid-engine longitudinal stack-up (front structure + pedal box + driver +
bulkhead + transverse EA888 + DQ250 + rear structure) sets a **minimum** wheelbase, and if that
minimum exceeds ~2450 mm the wheelbase grows to fit the package — package wins over preference.
CG height is a target to *achieve* by packaging, then confirm by measurement at race weight with
the driver aboard.

---

## 3. Wheelbase: why it is not derivable, and what bounds it

There is **no formula** that outputs an optimal wheelbase from track and "track use". It is a
stability(long)/agility(short) trade. A loose heuristic puts wheelbase/track around
**1.5–1.7**; there is also a respected counter-view that you should make the wheelbase as
long as is reasonable because mass outboard of the axles hurts ride and stability.

The hard bound is **packaging**: wheelbase ≥ longitudinal stack-up of
(front crush + pedal box + driver + bulkhead + engine + transaxle + rear structure).
The tool should display this minimum next to your chosen wheelbase so the conflict between
"the wheelbase I want for handling" and "the wheelbase the package allows" is visible on
screen, not discovered in CAD.

Provisional starting figure (§2.1): **~2450–2500 mm**, from the ~1570 mm donor track at a
wheelbase/track ratio of ~1.55–1.6 — agility-biased and slightly under the donor's 2578 mm.
This holds only if the mid-engine stack-up fits inside it; if not, the wheelbase grows to the
package minimum.

---

## 4. Mass, axle loads and CG

Let `L` = wheelbase, `a` = CG distance behind front axle, `c` = CG ahead of rear axle (a+c=L),
`t` = track, `h` = CG height, `W = m·g` total weight.

```
%front      = c / L
Front weight  Wf = W · c / L
Rear weight   Wr = W · a / L
Corner static = from the four scale readings; cross-weight % = (FR+RL)/W
```

**CG height** by raising one axle by height `H` (level car gives only a,c):

```
h = h_axle + (ΔW_rear · L) / (W · tan(asin(H / L)))
```

where `ΔW_rear` is the rear-axle weight increase when the front is lifted by `H`. **Valid only
if** `h_axle` is the static wheel-centre height above ground, the suspension is locked solid
during the lift (or its deflection accounted for), and the tyre-radius change under the tilted
load is neglected; standard practice subtracts wheel-centre height then adds loaded radius. In
practice: weigh axle loads level, then lifted; back out `h`. Do it with the car at race
weight, driver aboard (the driver is ~10% of mass and forward — it moves both %front and h).

**Mass schedule** is the shared truth: every major item as {mass, x, y, z, bound,
sprungFraction}. CG and inertias are derived from it; balance work (§6) and the rates module
(§9) consume it. Items are *fixed* (engine/transaxle by driveline), *moveable-within-range*
(fuel, battery, ballast, driver at its forward limit), or *derived* (corner masses). **Each
item also carries a sprung/unsprung split** — wheel/tyre/upright/hub/rotor fully unsprung,
arms/spring/driveshaft ~50/50 by convention (or a per-item sprung fraction) — because the
sprung corner mass `m_corner,sprung` is a hard prerequisite for ride frequency and damping
(§9, §9.1); using total corner mass overstates sprung mass and corrupts both. The allocation
is a documented convention, not a law.

**Inertia (note the axis):**
- **Yaw (polar) inertia** Izz — about the vertical axis. Governs how willingly the car
  changes direction (turn-in/response). Mid-engine layout centralises mass to keep this low.
- **Pitch inertia** Iyy — about the lateral axis. Governs *transient* pitch (how fast it
  dives), NOT the steady pitch angle. Do not conflate the two when reasoning about anti-geometry.

```
Point-mass inertia about an axis: I = Σ mᵢ · rᵢ²   (rᵢ = perpendicular distance to axis)
```

---

## 5. Weight transfer

**Longitudinal (braking/acceleration), Ax in g:**

```
ΔW_x = W · Ax · (h / L)          (front gains under braking, rear under acceleration)
```

This is fixed by mass, CG height and wheelbase. Anti-geometry does **not** change it — it
only changes how much goes through the springs vs the links (§8).

**Lateral total, Ay in g:**

```
ΔW_y,total = W · Ay · (h / t)     (summed inner→outer over both axles, t ≈ mean track)
```

The mean-track total is **exact only when front and rear tracks are equal** (they are, at
~1570 mm — but §2.1 allows later asymmetric widening). If they diverge, sum the per-axle
three-term expressions below (which each carry their own `t_axle`); the tool warns when
`trackFront ≠ trackRear`.

**Per-axle lateral transfer (Milliken three-term decomposition)** — the heart of balance:

```
ΔW_y,axle = (W_s·Ay / t_axle) · [ (K_φ,axle / K_φ,total) · (h_s − h_RA) ]    ← elastic (roll-stiffness)
          + (W_s,axle·Ay / t_axle) · z_RC,axle                              ← geometric (via roll centre)
          + (W_us,axle·Ay / t_axle) · h_us,axle                             ← unsprung
```

- `W_s` sprung weight, `h_s` sprung CG height, `h_RA` roll-axis height at that station.
  **`W_s`, `W_s,axle` and `W_us,axle` are WEIGHTS in newtons (= mass·g), and `Ay` is in g** —
  the dimensional check `[N]·[m]/[N·m/rad] = rad` only closes for weights. Force the kg→N
  conversion once, at the spec boundary (a kg/N slip here is a silent 9.81× error).
- `z_RC,axle` roll-centre height (geometry — instant, no body roll) — the **in-roll** roll
  centre (one wheel up, one down), not the symmetric-bump value; see the §7 migration note.
- The **elastic** term is what you tune with springs/ARBs (roll-stiffness distribution).
- **TLLTD (front)** = front share of total lateral transfer. Raising front roll stiffness
  (stiffer front bar) moves load to the front axle → more understeer. This is the primary
  balance knob.

---

## 6. Balance loop

The closed loop the tool exists to expose:

```
geometry  → roll-centre heights, anti-geometry
mass      → CG height, weight distribution, sprung/unsprung split
rates     → roll stiffness front/rear
together  → TLLTD → steady-state balance (under/oversteer tendency)
```

**Baseline:** set front roll-stiffness fraction ≈ static front weight % + ~5 **percentage
points** (additive, not a 5% relative increase — e.g. ~43% static → ~48% front) as a starting
point, then trim. A consistency check worth building: if your chosen RC heights + CG +
roll-stiffness split imply a TLLTD that fights your weight distribution, flag it.

---

## 7. Suspension kinematics (definitions and construction)

All computed by the tool's validated forward model; here are the definitions for reference.

- **Instant centre (IC), front view:** intersection of the upper and lower control-arm lines
  (for a strut: the line perpendicular to the strut axis at the top, and the lower-arm line).
- **Roll centre (RC):** intersection of the line from the tyre contact patch through the IC
  with the vehicle centreline. Height above ground = `z_RC`.
- **Camber gain:** d(camber)/d(wheel travel), deg per cm. Want negative gain in bump so the
  outside wheel keeps camber in roll. Set by IC location (FVSA length): shorter swing arm =
  more gain (and more RC migration / scrub).
- **Bump steer:** d(toe)/d(wheel travel), deg per cm. Target ≈ 0 across travel. Set by the
  tie-rod inner/outer positions relative to the lower-arm arc. The single most important
  kinematic curve to get flat.
- **Caster** `τ` and **mechanical trail:** from the side-view steer-axis inclination. Trail
  gives self-centring and feel.
- **KPI (kingpin inclination)** and **scrub radius:** from the front-view steer-axis. Scrub
  near zero (or slightly positive) for clean braking; KPI gives some camber-on-steer.
- **Roll-centre migration:** how the roll centre moves **vertically and laterally** through
  travel/roll. Large migration = inconsistent balance. Keep it controlled (favours longer FVSA,
  lower RC). Compute the full RC point `[y, z]`, not just the centreline-crossing height — the
  lateral half of the definition matters. **And mind the case:** intersecting one corner's
  contact-patch→IC line with the centreline gives the RC only in **symmetric bump** (mirror-image
  left/right ICs). The true **in-roll** RC (one wheel up, one down) is the intersection of the two
  divergent contact-patch→IC lines — that is what destabilises balance and feeds the §5 geometric
  term `z_RC,axle`. Add a roll sweep for it; until then, treat the reported RC/migration as the
  symmetric-bump value and label it so.

**Steer axis:** strut = LBJ→top mount; double-wishbone = LBJ→UBJ.

---

## 8. Anti-geometry and pitch (the derivable part)

**The right target is pitch gradient**, in degrees of body pitch per g of longitudinal
acceleration — the longitudinal twin of roll gradient. Professional practice: pick a pitch
gradient and *tune the side-view "anti" geometry to hit it*, exactly as you tune ARB rate to
hit roll gradient. The "pitch centre" is the longitudinal equivalent of the roll centre.

**Anti-dive (front, outboard brakes — force acts at the contact patch):**

```
%anti-dive_front = %brake_front · (L / h) · tan(θ_f)
```

`θ_f` = side-view angle of the line from the front contact patch through the front instant
centre. Wheelbase `L` and CG height `h` are explicit — your intuition was right.

**Anti-squat (rear, driven via halfshafts from a chassis-mounted diff — force acts at the wheel centre):**

```
%anti-squat_rear = (L / h) · tan(φ_r)
```

`φ_r` = side-view angle from the rear **wheel centre** through the rear instant centre.
(With inboard brakes the reference would be the contact patch; this car has outboard front
brakes and chassis-mounted rear drive, which is why the references differ.)

When the instant centre is (near) vertically above its reference point the x-denominator → 0
and anti is physically **infinite/undefined**: report `null` (or "effectively vertical") rather
than the huge spurious % a `||1e-9` fallback would feed into the solver and pitch logic.

**Solve order — springs first, anti as trim (this reconciles "race cars use almost none"
with "GT cars use ~30%"):**

1. Ride-frequency targets fix the ride rates → these already provide most pitch stiffness.
2. Pitch stiffness from axle ride rates and their distance from CG:
   ```
   K_pitch ≈ K_ride,front · a²  +  K_ride,rear · c²     (Nm/rad; K_ride = both wheel rates of that axle, N/m)
   ```
3. Steady pitch the springs alone give. The inertial pitch moment per g is `M_pitch = W·h`,
   so the "lever" of earlier drafts is just `L`, which cancels `ΔW_x per g = W·h/L`:
   ```
   pitch_gradient_springs = (W · h) / K_pitch · (180/π)        (deg/g)   ← note the rad→deg
   ```
   Use the **sprung** weight/CG here (only the sprung mass deflects the springs); the
   total-mass form is right for axle-load/bias/link-load work but slightly overstates spring pitch.
4. Anti makes up only the shortfall to the target. **Front anti-dive and rear anti-squat are
   independent** — different load cases (braking vs acceleration), separate §2 targets — so
   solve TWO cases, not one scalar:
   ```
   anti_eff_required = 1 − (pitch_gradient_target_rad · K_pitch) / (W · h)
   ```
   evaluated for the **braking** case (→ front anti-dive, scaled by %brake_front, target
   ~1.0–1.6 deg/g) and the **acceleration** case (→ rear anti-squat, target ~1.5–2.3 deg/g).

For a light, low-CG, stiffly-sprung car the springs nearly get there → required anti is
small (hence race cars run little). For a heavier, higher-CG car that also wants to hold an
aero platform height under braking, the same equation demands ~30%. **Same physics,
different inputs — not two different rules.**

**Costs the steady number does not show (so target the *minimum* anti that meets pitch +
platform goals):** anti binds the suspension, adds harshness, couples braking into caster/
steer, and creates a transient tyre-load spike as stiff links suddenly carry load. Keep some
dive — drivers use it as braking feedback.

---

## 9. Springs, dampers, anti-roll bars (rates)

**Motion ratio / installation ratio** `IR = (spring or damper displacement) / (wheel vertical travel)`,
read from the geometry over the travel sweep (it is a *curve*, not a constant — rising or
falling rate comes from this). Spring and damper generally do **not** share a mounting, so carry
`springIR` and `damperIR` as separate curves: `K_w = K_spring·IR²` uses the spring IR; the
damper rate (§9.1) uses the damper IR.

```
Wheel rate            K_w = K_spring · IR²
Ride frequency (Hz)   f   = (1 / 2π) · √( K_w / m_corner,sprung )
Spring rate needed    K_spring = K_w / IR²,  with K_w = (2π·f)² · m_corner,sprung
```

`K_w` inversely ∝ IR² — a low motion ratio needs a stiff spring for the same frequency.

**Roll stiffness per axle (from ride springs):**

```
K_φ,spring  = 0.5 · K_w · t²            (Nm/rad)  → ×(π/180) for Nm/deg
```

Add the ARB contribution `K_φ,ARB`. Total axle roll stiffness = spring + bar.

**Roll gradient (deg/g):**

```
roll_gradient = W_s · (h_s − h_RA) / [ K_φ,total − W_s · (h_s − h_RA) ] · (180/π)
```

The bracketed subtraction is the **jacking / CG-translation feedback** the linearised form
`[W_s·(h_s−h_RA)/K_φ,total]·(180/π)` omits (valid only when `K_φ,total ≫ W_s·(h_s−h_RA)`).
Compute the ratio `W_s·(h_s − h_RA)/K_φ,total` and warn when it exceeds ~0.1 — a few-percent
error for a ~750 kg car, and as the ratio → 1 the car is near roll instability (a useful flag).

**Flat ride:** set rear ride frequency ~10–20% above front so the rear settles faster over
a bump and flattens pitch. Caveat: the benefit depends on wheelbase and speed (it is a
time-delay effect), so at racing speeds many cars relax or even invert this for handling/aero
reasons — treat it as a starting convention, not a law.

**ARB sizing target:** ride-frequency fixes the spring roll stiffness (`K_φ,spring = 0.5·K_w·t²`
per axle); the roll-gradient and TLLTD targets together fix the two required *total* axle roll
stiffnesses, so the bar rates are **forced**: `K_φ,ARB,axle = K_φ,total,axle − K_φ,spring,axle`.
The bar fraction (often ~55–60% of total) is therefore a **derived output to check, not a free
knob** — the system is over-determined (two bars, more than two constraints), so you generally
cannot hold both axles' roll-gradient, TLLTD *and* a fixed 55–60% fraction unless the ride rates
also move. Read 55–60% as a sanity band ("if a bar must supply >~60%, the springs are too soft /
the ride-freq target too low"); flag the over-determination and report which target was relaxed
(recommended: hold ride frequency, relax the band).

### 9.1 Damping (the missing half of the spring work)

A spring rate is incomplete without a damping target — the damper is sized from the **same**
wheel rate and sprung corner mass we just used, as a fraction of critical damping. So the rates
module outputs spring **and** damper targets from one calculation. [DERIVED]

```
Critical damping (at the wheel)   Cc = 2 · √( K_w · m_corner,sprung )      (N·s/m)
Damper rate at the wheel          C_w = ζ · Cc
Damper rate at the shaft          C_damper = C_w / damperIR²                (damper IR, not spring IR)
```

`ζ`, `Cc` and `C_w` are all **wheel-referenced** (from the wheel rate and sprung corner mass);
only the final `C_damper` is **shaft-referenced** (÷ damperIR²) — mirroring the spring side
(`K_w` wheel, `K_spring` shaft). Do not apply `ζ` to `C_damper` directly. `ζ` is the damping
ratio. Bands (starting points; race cars run underdamped, more in rebound than bump):

| Mode | ζ band | Note |
|---|---|---|
| Ride (bump) | ~0.2–0.4 | low, to absorb the surface |
| Ride (rebound) | ~0.4–0.7 | higher, to control the spring's release |
| Roll/handling (transient) | toward critical | crisper transient response |

Practical split: rebound force roughly 2–3× bump at a given shaft speed; digressive curves
(firm at low shaft speed for control, softer at high speed for kerbs). The steady number sets
the *target*; final valving (shim stacks, bump/rebound/high/low-speed knees) is a dyno-and-track
job. So this is a [DERIVED] target the tool sets, not a shim stack it specifies.

Critical-damping coupling worth flagging: `Cc` rises with √K_w, so every time you restiffen a
spring (or pick a low motion ratio that demands a stiff spring), the damper target moves with it —
the tool should recompute damping whenever rates change.

---

## 10. Brakes

Brakes couple into balance and into anti-geometry through the **same** spec (mass, CG height,
wheelbase, decel target), so they belong in the system, not bolted on. Two distinct outputs:

### 10.1 Brake bias (derived — and it feeds anti-dive)

Ideal front bias tracks the **dynamic** front-axle load fraction under the design decel `Ax` (g),
because the axle that carries more load can take more brake torque without locking:

```
Dynamic front load   W_f,dyn = W_f + ΔW_x       with  ΔW_x = W · Ax · (h / L)   (from §5)
Ideal front bias     bias_front(Ax) = %front_static + Ax · (h / L)         (= W_f,dyn / W)
```

This is [DERIVED] from CG height, wheelbase and mass — the spine again — and the value at the
design decel is the `brakeBias` the anti-dive calculation (§8) consumes. **Ideal bias is a line
of slope `h/L`, not a single point:** a fixed split (or bias-bar setting) matches the ideal at
only one decel — below it the rear over-biases and locks early, above it the front does (the
longitudinal twin of the §11 balance-vs-speed argument). Output `bias_front(Ax)` as a locus and
show where a chosen fixed split crosses it and the rear-lock margin at partial g. **`bias_front =
W_f,dyn/W` also assumes equal front/rear tyre–road μ** — the full optimum is `bias_front/bias_rear
= (μ_f·W_f,dyn)/(μ_r·W_r,dyn)`; on this rear-biased mid-engine car with possibly staggered tyres
the optimum shifts toward the higher-μ axle. Keep `W_f,dyn/W` as the starting estimate, flagged
as a μ-equal idealisation. (Real bias is also tuned with a bias bar / different master-cylinder
ratios on track; this is the design centre.)

### 10.2 Brake sizing (derived — torque and thermal)

```
Decel force            F_brake      = m · Ax · g                          (total, N)
Per-axle brake force   F_brake,axle = bias_axle · F_brake
Axle torque demand     T_axle       = F_brake,axle · R_tyre               (R_tyre = loaded rolling radius)
Per-wheel torque       T_wheel      = T_axle / 2                          (two wheels per axle)
Caliper capacity       2 · μ_pad · F_clamp · R_eff ≥ T_wheel · SF         (2 = both disc faces)
                       R_eff = (R_o + R_i)/2 mean pad radius; F_clamp = P_line · A_piston · n_piston
Thermal (per stop)     E       = ½ · m · (v₁² − v₂²)                      (total KE dumped, J)
Per-rotor energy       E_rotor = E · bias_axle / 2                        (split by bias, two rotors/axle)
Rotor temp rise        ΔT ≈ E_rotor / (m_rotor · c)                       (cast iron c ≈ 460–540 J/kg·K)
Repeat-stop equilibrium  heat-in per lap = heat rejected (≈ h·A·ΔT)       (the case that sizes for fade)
```

Keep `R_tyre` (loaded rolling radius — sets torque *demand*) distinct from `R_eff` (mean pad
radius — sets caliper *capacity*). The single-stop adiabatic ΔT is only the spike on a rising
baseline; **fade is a repeat-stop heat-balance problem**, so size on the equilibrium temperature.

Size rotor mass/diameter and cooling for the **repeat-stop** case (laps), not one stop — fade is
a thermal-mass-and-cooling problem. The donor 312 mm front / 286 mm rear discs are a
[CONSTRAINT] to check against the torque and thermal demand. **Define explicit pass/fail criteria**
rather than "likely adequate": (a) peak single-stop ΔT + ambient ≤ the rotor/pad working limit
(state the assumed limit, ~600 °C for cast iron); (b) repeat-stop equilibrium temperature from the
heat balance ≤ that limit; (c) caliper capacity ≥ `T_wheel · SF`. Emit a `NO_REJECTION_DATA` flag
if cooling/rejection data is absent rather than silently reporting "adequate".

---

## 11. Aerodynamics (load and balance, not surfaces)

For a non-aero or low-aero track car you do **not** need CFD in this tool, and it should not
pretend to. What matters is the *coupling*: aero load and its balance feed the same ride and
balance loops as mechanical grip. Modelling the surfaces is out of scope; modelling their load
and balance contribution is in. [PREFERENCE / INPUT]

```
Downforce        F_z = ½ · ρ · v² · Cl · A          (ρ ≈ 1.2 kg/m³; Cl·A = lift coefficient × area)
Drag             F_x = ½ · ρ · v² · Cd · A
Aero balance     %front_aero = (centre-of-pressure share at the front axle)
```

How it couples — and why it cannot be ignored:

- **Ride height / springs:** `F_z` grows with v², adding wheel load and compressing the
  suspension at speed. Model ride-height sensitivity as **linear coefficients about the design
  height** — `dClA/dΔh` and `d(%front_aero)/dΔh` — and resolve the closed loop (`F_z` lowers ride
  height → changes `Cl·A` and centre-of-pressure → changes `F_z`) by linearising or fixed-point
  iteration. Flag when downforce at top speed blows the travel budget, with a caveat that real
  floors are non-linear / can stall, so outside the linear band the number is unreliable.
- **Balance:** aero balance combines with mechanical TLLTD (§6). Front-biased downforce raises
  high-speed understeer like a stiffer front bar does *directionally*, but **mechanistically it is
  different and must not be double-counted**: a stiffer bar shifts the lateral-transfer split (the
  §5 elastic term) at fixed grip, whereas front downforce adds **vertical load** to the front axle,
  changing its grip ceiling via tyre load-sensitivity. So aero enters `core/transfer` as an added
  vertical axle load, not an equivalent ARB delta. It is **speed-dependent** — a car balanced
  mechanically at low speed can push at high speed — so show balance vs speed, not a single number.
- **Anti-dive link:** holding a splitter or floor at constant height under braking is one of the
  few legitimate reasons to add anti-dive (§8) — the platform argument.

So aero enters as a small parameter set (Cl·A, Cd·A, aero-balance %, ride-height sensitivity)
that feeds the balance and ride loops, with consistency checks against travel and balance-vs-speed.
No geometry of wings/floors here — that is a separate CFD/track exercise.

---

## 12. Steering and Ackermann

```
100% (parallel-steer-free) Ackermann:  cot(δ_outer) − cot(δ_inner) = t / L
```

The tool's geometric % is based on the steering-arm lines (kingpin through tie-rod outer)
converging at the rear-axle centre: 100% = converge at centre, 0% = parallel, negative =
anti-Ackermann. On this car the front steering arm is the **donor part (locked)**, so
Ackermann is leverage-limited — the solver will improve it via rack position but report it
cannot fully reach a target without modifying the steering arm.

**Dynamic Ackermann** (from the actual steered angles) must use the **signed**
`cot(δ_outer) − cot(δ_inner)`, identifying inner/outer from the steer *direction* — not from
which angle is larger in magnitude — so an anti-Ackermann geometry (outer wheel steered more,
which the static metric correctly reports negative, e.g. the donor-locked front) reads negative
and agrees in sign with the static value. Modelling one corner and mirroring it assumes a
perfectly symmetric central-rack / mirrored-arm geometry; document that assumption and model both
corners if built-in left/right asymmetry ever matters.

---

## 13. Mid-engine / transverse-drivetrain specifics

- **Driveshaft angularity and plunge** [CONSTRAINT]: with a relocated transverse transaxle,
  check CV-joint working angle and plunge travel over the *full* suspension stroke (and steer,
  if ever front-driven). This bites hard on mid-engine conversions — the tool should flag
  angle/plunge violations over travel.
- **Polar (yaw) inertia** [PREFERENCE]: centralise heavy masses near the CG, low, to keep
  yaw inertia low for responsive direction change. This is *the* mid-engine advantage; do not
  squander it by hanging mass at the ends.
- **Packaging conflict zone**: driver-forward + pedal box crowds the front bulkhead and the
  front suspension pickups. Model the occupant package (H-point, helmet envelope, pedal reach)
  early because it sets CG height and %front — the inputs to all of §5–6.
- **Cooling**: front radiator + long coolant runs to a rear engine; route and mass it in the
  schedule.

---

## 14. Tubular spaceframe — principles

- **Triangulation is the whole game.** An untriangulated four-bar box shears into a
  parallelogram; add a diagonal and it becomes two triangles whose members carry pure
  tension/compression. In an *ideal* spaceframe no member is in bending.
- **Build around the hardpoints.** Fix suspension pickups and engine/transaxle mounts first,
  then build the frame to connect them — never the reverse.
- **Concurrent nodes.** Member centrelines meeting at a joint should intersect at a single
  point. Offset nodes inject bending into the tubes (and into the welds).
- **Semi-spaceframe reality.** The cockpit opening, footwell and engine bay cannot be fully
  triangulated. Carry their shear with **stressed panels** (bonded/riveted/welded aluminium or
  steel skin) and/or a backbone. A spaceframe analysed without its shear panels is misleading —
  most road-going "spaceframes" are really semi-spaceframes.
- **Costin's principle:** two torsionally stable sub-structures pin-jointed at two nodes give
  torsional continuity — useful for reasoning about how bays combine.
- **Minimise unsupported compression lengths** (buckling, §16) and never feed a point load into
  the middle of a tube span — feed it into a node.
- **Suspension brackets** must be well gusseted and triangulated so the pickup behaves as
  effectively rigid; the bracket and its local frame are part of the stiffness path.

---

## 15. Tube section choice

In a *properly triangulated* frame, members are axial and **round vs square barely matters**
for the truss action. The differences are second-order and practical:

| | Round | Square / Rectangular |
|---|---|---|
| Torsion (per weight) | Better | Worse |
| Buckling / compression (per weight) | Slightly better | Slightly worse; walls can "pant" |
| Bending the strong way | — | Better (boxed-beam) |
| Fabrication | Needs fishmouth/cope cuts | Butt joints, far easier |
| Panel / bracket mounting | Harder | Easier (flat faces) |
| Failure mode | — | Lozenges/pants → compliance + fatigue cracks |

**Pragmatic combination (common and sensible):** square/rectangular for longerons, main
crossmembers and anywhere you mount panels or brackets; round for diagonals, bracing and the
roll structure (best torsion + buckling per weight). DOM/CDS round also has higher UTS than
commercial square.

**Section properties** (outer/inner dimensions; subscript o/i):

```
Round:   A = (π/4)(D² − d²)
         I = (π/64)(D⁴ − d⁴)        (bending)
         J = (π/32)(D⁴ − d⁴) = 2I   (torsion, clean for round)
         Z = I / (D/2)              (section modulus)

Rect:    A = B·H − b·h
         I_x = (B·H³ − b·h³) / 12
         J_eff = 4·A_m²·t / perimeter   (Bredt thin-wall closed-box St-Venant constant;
          A_m = mid-wall enclosed area) — NOT the polar moment I_x+I_y, and it still ignores
          warping restraint at welded nodes, so treat square J as optimistic (see §18).
```

---

## 16. Materials

| Grade | Strength | Ductility | Weldability | Notes |
|---|---|---|---|---|
| Mild steel 1018/1020 (ERW/CFS) | Low (~36–65 ksi yield) | High (deforms, absorbs crash energy) | Easy MIG/TIG | Cheapest; needs thick wall (~3 mm / .120"); heavy. |
| DOM 1020/1026 | Medium | Good | Easy (ER70S-2) | Seamless-like, certifiable, tight tolerance; strong practical default. |
| CDS / BS6323 | Medium | Good | Easy | UK cold-drawn-seamless; kit-car staple. |
| T45 (BS4 T45) | High | Good (better than 4130) | Weldable with **no post-weld heat treatment**; can weld to mild | UK motorsport favourite; strength of chromoly without the HT hassle. 15CDV6 is the continental analogue. |
| 4130 chromoly | Highest per weight (~85 ksi yield) | Lower (can be brittle if mis-welded) | Needs care; thin wall (<3 mm) weldable without HT using correct filler (ER80S-D2 / ER70S-2); thick sections want pre/post heat; **use normalized "condition N"; avoid welding to mild steel** | ~20–30% weight saving via thinner wall + smaller OD; demands good TIG. |

**Iron law:** identical OD and wall = identical weight regardless of grade. Weight savings
only come from going *thinner / smaller*, which requires the stronger grade to keep strength
and buckling margin. So 4130/T45 pay off only if you actually reduce section.

**Wall thickness** is set by buckling and dent/handling resistance, plus any regulation
minimums. Typical chassis longerons 25–40 mm OD, 1.6–3 mm wall; reference cage minimums (e.g.
SCCA/NHRA) are a sanity anchor: ~1.5"×.095" DOM or 1.625"×.083" 4130 for a car of this mass.

**For SIMOOM:** T45 (or CDS/DOM) is the pragmatic UK-buildable choice — strong, ductile,
weldable without heat treatment, and weldable to mild-steel brackets. 4130 only where a
specific member's weight justifies the welding discipline.

---

## 17. Chassis stiffness — targets and how to measure

**Torsional stiffness** `K_T = T / θ` (Nm/deg). It matters because roll-stiffness-distribution
tuning only works if the frame does not absorb the front/rear roll-moment difference as twist.
If the chassis is too soft, the car simply will not respond to ARB changes.

**Target (the key chassis←→suspension link):**
- Minimum for a *tunable* car: `K_T ≥ total suspension roll stiffness` — the criterion from
  SAE 2000-01-3554 (Leeds) is that then ≥80% of the calculated load transfer actually reaches
  the wheels.
- Practical race-car aim: **3–5× total roll stiffness** (passenger cars run 7–40×).
- Absolute sense-check for this class: well-built clubmans/sports spaceframes land in the low
  thousands of Nm/deg (FSAE cars ~1500–2600 Nm/deg; a stout GT40-type semi-spaceframe can reach
  ~12,000). For SIMOOM, make the K_T target **DERIVED as 3–5× the actual computed total roll
  stiffness**, not a fixed absolute band: for a ~750 kg car at ~1.0 deg/g the total roll stiffness
  is ~1750 Nm/deg, so 3–5× ≈ 5300–8800 Nm/deg — *above* a naïve 3000–5000 band, which only
  reconciles at the soft (~1.5 deg/g) roll-gradient end. Treat ~3000–5000 Nm/deg as an
  illustrative order of magnitude and flag when the fixed band and the 3–5× rule disagree for the
  chosen roll gradient.

**Measuring it (bench, once built):**

```
Couple method:  apply equal/opposite vertical forces ±F at the two front hubs, fix the rear axle.
                T = F · t_front
                θ ≈ (δ_left + δ_right) / t_front     (rad)   → ×180/π for degrees
                K_T = T / θ
```

```
3-corner method (Frank Matich):  support 3 wheels, load the 4th by F, measure deflection δ there.
                The number is a mix of bending and torsion ≈ single-wheel bump — quick and useful.
```

**Bending stiffness** matters too (engine/occupant sag between axles) but torsion governs
handling; size for torsion, check bending.

---

## 18. First-pass structural analysis / FEA scope

**Use a 3D frame (beam) solver, not a pin-jointed truss.** A truss gives only axial loads and
assumes frictionless pin joints — too idealised. (A *fully* triangulated truss does have a finite
elastic torsional stiffness, but a pin model goes **singular wherever a bay is not fully
triangulated** — the cockpit/footwell/engine-bay openings — and discards the moment transfer at
welded nodes.) A 3D beam element (12 DOF per element: axial, two-plane bending, torsion) captures
the bending and torsion that actually govern spaceframe stiffness, and is well within reach in
plain JS.

```
Truss element axial stiffness:   k = (A·E / Lₑ)            (along member axis, projected by direction cosines)
Member axial force:              N = (A·E / Lₑ) · (u_j − u_i)·ê
Frame element (Euler-Bernoulli): 12×12 stiffness — EA/Lₑ (axial), GJ/Lₑ (torsion), and the FULL
                                 per-bending-plane block {12EI/Lₑ³, 6EI/Lₑ², 4EI/Lₑ, 2EI/Lₑ}
                                 (the 6EI/Lₑ² coupling and 4/2EI/Lₑ rotational terms carry node
                                 moment transfer — do NOT abbreviate to "12EI/Lₑ³ etc."); shear
                                 neglected (slender tubes). Ref: Przemieniecki / any matrix-structural text.
Torsion constant J in GJ/Lₑ:     ST-VENANT, never the polar moment for non-circular sections —
                                 round  J = 2I (exact);  closed square/rect  J_eff = 4·A_m²·t / perimeter
                                 (Bredt). Polar I_p over-estimates square torsional stiffness → biases
                                 K_T HIGH for exactly the §15 longeron sections.
Solve:                           K · u = F   (assemble, apply BCs, solve) — in ONE SI system (m, N, Pa),
                                 converting mm geometry once at entry (I in mm⁴ vs m⁴ is a 1e12 factor);
                                 guard with a K_T order-of-magnitude assert (expect 1e3–1e4 Nm/deg).
Torsional stiffness from FEA:    apply the front-hub couple (§17), read the twist — RELATIVE-comparison
                                 and soft-bay finding ONLY; omits shear panels (which dominate the
                                 cockpit/footwell), so it may differ from the panelled structure by a
                                 LARGE factor. Absolute K_T certification stays in SolidWorks/shell FEA.
Euler buckling (compression):    P_cr = π²·E·I / (Kₑ·Lₑ)²    (Kₑ = 1 pinned-pinned — chosen first-pass
                                 conservatism; welded nodes are partially fixed, 0.5 < Kₑ < 1)
Member sizing:                   σ = N/A ± M·c/I ;  SF = σ_yield / σ ;  and N_compression < P_cr / SF
```

**What this *validly* does (great as an iteration + target-setting aid):**
- Relative comparisons — does adding this diagonal / closing this bay help, and by how much?
- Member load extraction → tube sizing and buckling checks.
- A torsional-stiffness *estimate* to design toward the §17 target.
- Finding soft / under-triangulated bays.

**What it cannot validly do (so final validation stays in proper FEA):**
- Shell behaviour — square-tube lozenging/panting, local wall buckling.
- Stressed-skin / shear panels and bonded joints (and the cockpit opening is exactly where
  these dominate).
- Weld and joint detail, stress concentrations, fatigue.
- Curved / non-prismatic members, contact, large deflection.

**So the division of labour is exactly as intended:** the tool *sets and checks targets* —
torsional rigidity (Nm/deg), bending, member stress and buckling SF — and the final SolidWorks
model (with shells, panels and welds, validated in full FEA) must *meet* those targets. The
adapter-clamp interface (the donor-upright joint) is a dedicated FEA + fatigue job; the tool
only supplies its load cases.

**Load cases to drive sizing** (quasi-static, with a dynamic amplification factor, say 1.5–3×):
bump (vertical), braking, cornering, combined, and single-wheel kerb strike. Resolve each into
the upright, get the link loads, feed the frame solver.

---

## 19. Lightweight-build tips (Caterham / Locost / FSAE wisdom)

- Set suspension and driveline hardpoints first; build the frame to them.
- Triangulate every bay you can; shear-panel the ones you cannot (footwell, cockpit, bay sides).
- Keep nodes concurrent; never load a tube mid-span.
- Jig on a flat reference table; check symmetry by measuring diagonals — a tweaked frame is a
  permanent handling fault.
- Centralise and lower mass (yaw inertia + CG).
- Cap and seal tube ends; protect the inside of a steel frame against corrosion (cavity wax).
- A 1/12 balsa model (Herb Adams) is a cheap way to *feel* where triangulation matters — or
  just use the frame solver now.
- Add lightness by removing material the load path does not need — *after* the load path is
  proven, not before.

---

## 20. Suggested design sequence

```
1. Vehicle target spec (§2) + occupant/mass package → CG, %front  (locks the inputs to balance)
2. Wheelbase/track within packaging bounds (§3)
3. Suspension geometry: hardpoints → kinematic targets via the solver (§7)
4. Rates: motion-ratio curve → springs **and dampers** to ride-freq + roll-gradient + TLLTD + ζ (§9, §9.1)
5. Anti-geometry trimmed to pitch-gradient target (§8)
6. Brakes: dynamic bias (feeds anti-dive) + torque/thermal sizing, check donor discs (§10)
7. Aero (if any): downforce/balance/ride-height params → balance-vs-speed + travel checks (§11)
8. Load cases (incl. aero load + brake bias) → link/pickup loads (§18)
9. Frame: triangulation + sections + material to the torsional-stiffness target (§14–18)
10. Packaging/clearance + driveshaft angularity checks throughout (§13)
11. Validate the final SolidWorks frame in proper FEA against the §17 targets
```

Build in validated chunks. Each module is checked (in the tool's test suite, or by hand with
the equations above) before the next is layered on.

---

## 21. Module map (where each lives in the build)

One shared **target spec** and **mass schedule** at the centre; everything else is a *solver*
(places/sizes to hit targets) or a *checker* (flags violations) hanging off them.

```
core/spec        target spec + mass schedule (the shared truth)            [the centre]
core/vec         vector ops + clone                                        [done]
core/geometry    point sets, link topology, defaults                       [done]
core/kinematics  buildStrut, buildDW, sweep, static metrics                [done, validated]
core/metrics     RC/IC, anti-dive/squat, Ackermann, pitch gradient         [done + pitch to add]
core/solver      Levenberg-Marquardt target matcher                        [done, validated]
core/rates       motion ratio, wheel rate, ride freq, roll stiffness,
                 roll gradient, ARB split, AND damping (ζ → Cc)            [NEXT]
core/brakes      dynamic bias (→ anti-dive), torque + thermal sizing       [NEXT]
core/aero        Cl·A, Cd·A, aero balance, ride-height sensitivity →
                 balance-vs-speed + travel checks (no CFD)                  [NEXT]
core/transfer    longitudinal + lateral load transfer, TLLTD,
                 consuming aero load and derived brake bias                 [after rates/brakes/aero]
core/frame       3D beam/frame FEA: member loads, buckling, K_T estimate   [later]
io/solidworks    linked-equation / XYZ / JSON export                       [done]
ui/, viz/        editor, diagrams, solver tabs; 3D (R3F) is Phase 2        [done; 3D later]
```

---

## 22. Roadmap notes

- **3D visualisation (Phase 2):** in-browser via Three.js / React Three Fiber — real tube
  geometry with radii, wheels/tyres, and suspension animated through the *actual* solved
  kinematics, with PBR materials and orbit camera. Stays in the same JS stack; renders to PNG
  for documentation. A separate game engine (Unity/Unreal) is overkill unless a driving sim is
  wanted. High-fidelity surfacing remains SolidWorks' job; the in-tool 3D is for design intent,
  packaging, motion-check and presentation.
- **Frame solver (§18):** the 3D beam/frame analysis module, after rates/brakes/aero/transfer.

---

## 23. References (named sources)

- OptimumG tech tips — *Springs & Dampers* (roll gradient, magic number), *Bar Talk*,
  *Torsional Stiffness*, *The Anti-Antis* (optimumg.com).
- Penske / 3DM / Suspension Secrets — ride-frequency and roll-rate ranges and worked methods.
- SAE 2000-01-3554, *The Effect of Chassis Stiffness on Race Car Handling Balance* (Leeds) —
  the chassis-vs-roll-stiffness rule.
- Milliken & Milliken, *Race Car Vehicle Dynamics* (RCVD) — load-transfer decomposition, roll/
  pitch, ride.
- Herb Adams, *Chassis Engineering* — triangulation, modelling, practical design.
- Costin & Phipps, *Racing and Sports Car Chassis Design* — spaceframe principles.
- Ron Champion, *Build Your Own Sports Car for as Little as £250* — Locost build practice.
- K. Tse, longitudinal anti-geometry analysis (kktse.github.io) — anti-dive/squat equations and
  pitch-centre treatment.
- Formula Student "Pat's Column" — round vs square tube guidance.
- ProFormance Metals / HP Academy / Moore Race Chassis — tube grade and weldability comparisons.

*All figures above are starting bands and rules of thumb from these sources, to be verified
against this car's measured data and on track. Equations are standard vehicle-dynamics /
mechanics relations restated for reference.*
