# SIMOOM Design Document — Critical Engineering Review

A synthesis of domain-reviewer and verifier findings against the SIMOOM design reference (a design-reference + interactive-tool spec for a mid-engine, RWD, lightweight tubular-spaceframe track roadster on a VW Scirocco Mk3 / PQ35 donor). Findings are grouped by engineering area, deduplicated across reviewers, and tagged with severity, the relevant document section, and a recommended correction.

---

## 1. Executive Summary

**Overall verdict: the document is physically sound at its core and architecturally coherent, but has a small number of equation-level and scoping errors that must be fixed before the dependent tool modules are built.**

The governing philosophy — "design fixes the envelope; the track dials within it," with a single shared spec + mass schedule at the centre and every other module a solver or checker hanging off it — is correct and well-organised. Independent re-derivation confirmed the large majority of the load-bearing equations: the Milliken three-term lateral-transfer decomposition sums to the total; anti-dive/anti-squat percentages and their contact-patch-vs-wheel-centre reference convention are correct; the rate/ride-frequency/roll-stiffness/critical-damping chain is internally consistent; round-tube section properties and the J = 2I identity are exact; and the kinematic statics (KPI, caster, scrub, trail, Ackermann sign) reproduce by hand.

The defects cluster in a few places. The **§8 pitch-gradient block uses an undefined "lever" term** and conflates two independent per-axle anti effects into one scalar. The **§10.2 brake/caliper sizing chain has real equation errors** (missing factor of 2 for disc faces, undefined axle-vs-wheel torque step, single-rotor energy that should be split by axle bias). The **§18 frame element silently applies a single GJ/L torsion term to square sections** whose true St-Venant constant (Bredt) differs from the polar moment — biasing the headline torsional-stiffness number high for exactly the longeron sections §15 recommends. Several **unit ambiguities (W_s in N vs kg, mm vs m in the frame assembly)** are latent high-consequence bug sources. And the prototype carries an **Ackermann-dynamic sign bug** that contradicts the (correct) static Ackermann sign convention.

None of these invalidate the approach. The document's own honest caveats (ride-frequency method is a baseline to verify against a travel budget; beam FEA cannot certify K_T absolutely; treat DERIVED numbers as starting points) are appropriate and should be retained. The HIGH-priority items in §7 below should be resolved as the corresponding modules (rates, brakes, transfer, frame) are written.

---

## 2. Findings by Area

Severity scale: **HIGH** (must fix before/while building the dependent module — wrong magnitude or wrong sign in a load-bearing output), **MEDIUM** (ambiguity or omission that will mislead an implementer), **LOW** (clarification, convention note, or robustness).

### 2.1 Vehicle Dynamics (§4, §5, §6, §8, §9)

**[MEDIUM] §8 — Pitch-gradient "lever" term is undefined and dimensionally requires lever = L.**
Step 3 writes `pitch_gradient_springs ≈ [ΔW_x per g · (lever)] / K_pitch` with `ΔW_x per g = W·h/L`. The physically correct steady pitch is `θ = M_pitch / K_pitch` where the pitch moment per g is `M_pitch = W·h` (inertial force W·Ax at CG height h). For the doc expression to equal `W·h / K_pitch`, "lever" must equal L. The term is never defined, and step 3 is also missing the rad→deg conversion (K_pitch is in Nm/rad). Step 4's `anti_eff_required` inherits the same undefined lever.
*Correction:* drop "lever" and write directly
`pitch_gradient_springs = (W·h) / K_pitch · (180/π)  [deg/g]`
`anti_eff_required = 1 − (pitch_target_rad · K_pitch) / (W·h)`
(equivalently define lever ≡ L explicitly so (W·h/L)·L = W·h). This finding is raised independently by the vehicle-dynamics, kinematics-geometry, rates-dampers, and structures-fea reviewers.

**[MEDIUM] §8 — Pitch "anti" is lumped into one scalar though front anti-dive and rear anti-squat are independent.**
A single `anti_eff_required` cannot trim both braking pitch (front anti-dive, referenced to contact patch) and acceleration squat (rear anti-squat, referenced to wheel centre) — they act in different load cases, and §2 lists separate targets (~1.0–1.6 deg/g brake, ~1.5–2.3 deg/g accel).
*Correction:* split step 4 into a braking case (front anti-dive trims the brake-pitch shortfall using %brake_front and the front pitch share) and an acceleration case (rear anti-squat trims the accel-pitch shortfall), each tied to its own §2 target. Expose them as two calls, not one.

**[MEDIUM] §4 — CG-height-by-lift formula is correct, but h_axle semantics and rigid-suspension/tyre assumptions are unstated.**
Re-derived: with W = 10 kN, L = 2.5 m, h_axle = 0.3 m, H = 0.4 m, the formula `h = h_axle + (ΔW_rear·L)/(W·tan(asin(H/L)))` recovers true h = 0.500 exactly, so the equation is right. But it is only valid if h_axle is the **static wheel-centre height above ground**, the suspension is **locked solid** during the lift (or its deflection accounted for), and the **tyre radius change** under the tilted load is neglected.
*Correction:* state these three assumptions explicitly in §4 and in the measurement procedure; note the standard practice of subtracting wheel-centre height then adding loaded radius.

**[MEDIUM] §5/§9 — Units of W_s, W_s,axle, W_us must be WEIGHTS (N), not mass (kg).**
The roll-gradient dimensional check `[N]·[m]/[N·m/rad] = rad` only closes if W_s is a weight. §5 calls W_s "sprung weight" (good) but the mass schedule stores everything in kg. Mixing kg and N here is the single most common silent error in this class of code (a 9.81× error).
*Correction:* state explicitly that W_s, W_s,axle, W_us,axle are weights in N (= mass·g) and Ay is in g; force the kg→N conversion once at the spec boundary (branded units recommended).

**[LOW] §5/§8 — Longitudinal ΔW_x uses total CG height; pitch spring-deflection should use sprung mass.**
`ΔW_x = W·Ax·(h/L)` correctly uses total weight and total CG for net axle-load transfer (right for bias and link loads). But the same ΔW_x then feeds the §8 spring-pitch calc, where only the **sprung** mass deflects the springs — using total W slightly overstates spring pitch.
*Correction:* clarify the asymmetry; expose a `useSprungMass` flag for the pitch calc. For a low-unsprung-fraction car the difference is small.

**[LOW] §5 — "Mean track" total lateral transfer is exact only for equal F/R track.**
`ΔW_y,total = W·Ay·(h/t)` with t ≈ mean track is exact only when front and rear tracks are equal. The design equalises track at ~1570 mm (so it is currently exact), but §2.1 explicitly allows later asymmetric widening.
*Correction:* note that the mean-track total is valid only while F/R tracks are equal; if they diverge, sum the per-axle three-term expressions (which already carry t_axle individually). The tool should warn when trackFront ≠ trackRear.

**[LOW] §6 — "Static front % + ~5%" is an additive offset, not a relative increase.**
For the ~43% static-front layout, the baseline front roll-stiffness fraction is ~48% (43 + 5 percentage points), biasing TLLTD toward the front for mild understeer/stability. Direction and rationale are correct.
*Correction:* state "+5 percentage points" to avoid the reader interpreting it as a 5% relative increase.

### 2.2 Kinematics & Geometry (§7, §8, §12)

**[MEDIUM] §12 — Dynamic Ackermann cannot represent anti-Ackermann; it contradicts static Ackermann's sign convention.**
The prototype `ackermannDynamic` sets `dIn = max(|dR|,|dL|)`, `dOut = min(...)`, so it can only return a non-negative result. A geometry that steers the outer wheel more (anti-Ackermann — which `ackermannStatic` correctly reports as negative, e.g. the donor-locked DW front) is silently relabelled positive. Using absolute angles also discards the directional information needed to identify inner vs outer correctly.
*Correction:* identify inner/outer from the steer direction (not from which magnitude is larger) and compute signed `cot(δ_outer) − cot(δ_inner)` so negative (anti-Ackermann) is representable, matching `ackermannStatic`. Add a test on an anti-Ackermann geometry asserting both metrics agree on sign. Do **not** golden-lock the old positive value.

**[MEDIUM] §7 — Lateral roll-centre migration is defined but never computed.**
§7 defines RC migration as movement "vertically AND laterally through travel/roll" and flags large migration as a balance hazard. The prototype `rcFromIC` returns only the centreline-crossing height (z) and discards the RC's y; `sweep` records rcH but no RC y. Half the §7 definition is therefore unmodelled.
*Correction:* have `rcFromIC` (or a sibling) return the full RC point [y, z]; record both in `sweep` so the migration curve covers lateral as well as vertical. Track before the balance loop (§6) consumes RC height.

**[MEDIUM] §7 + §5/§6 — RC is computed only in symmetric bump, not in roll, where balance needs it.**
`rcFromIC` intersects one corner's contact-patch→IC line with the centreline — valid only when left and right ICs are mirror images (static / symmetric bump). The sweep drives both wheels through the **same** bump angle, so it never captures the asymmetric **roll** case (one wheel up, one down) where the true RC is the intersection of the two divergent lines. That in-roll RC is precisely what destabilises balance (§7) and feeds the geometric load-transfer term (§5, z_RC,axle).
*Correction:* add a roll sweep that solves left and right corners at opposite travels and intersects the two contact-patch→IC lines for the true off-centre RC and its lateral migration. At minimum, document that the reported RC/migration is the symmetric-bump value, not the in-roll RC the balance loop requires.

**[LOW] §8 — anti-dive/anti-squat ||1e-9 denominator guard yields huge spurious values instead of reporting infinite/undefined.**
When the IC is (near) directly above the reference point the x-denominator → 0 and anti is physically infinite/undefined. The `||1e-9` fallback converts this to a finite but enormous percentage that can silently feed the solver and pitch logic. (`sideIC` itself correctly returns null on its parallel-velocity case.)
*Correction:* return null (or flag "effectively vertical") when |x-denominator| is below a physical threshold, mirroring `sideIC`.

**[LOW] §12 — Dynamic Ackermann assumes perfect left/right mirror symmetry.**
Only one corner is modelled; the opposite wheel angle is obtained by negating/mirroring the same corner's solve. Exact only for a perfectly symmetric central-rack, mirrored-arm geometry; it captures intra-side nonlinearity but not any built-in left/right asymmetry.
*Correction:* document the mirror-symmetry assumption at the call site; model both corners explicitly if asymmetric arms/rack offset ever matter.

### 2.3 Rates & Dampers (§9, §9.1)

**[MEDIUM] §9 — Roll-gradient formula omits the sprung-mass-roll (jacking) feedback term.**
`roll_gradient = [W_s·(h_s − h_RA)/K_φ,total]·(180/π)` treats the roll moment arm as fixed. Rigorously, as the body rolls by φ the sprung CG translates laterally and adds a destabilising moment, giving
`roll_gradient = W_s·(h_s − h_RA) / [K_φ,total − W_s·(h_s − h_RA)] · (180/π)`.
The doc form is the linearised approximation valid only when K_φ,total ≫ W_s·(h_s − h_RA). For a ~750 kg car the correction is typically a few percent — a genuine missing term, not just a convention.
*Correction:* either use the exact denominator, or keep the simplified form but compute the ratio `W_s·(h_s − h_RA)/K_φ,total` and warn when it exceeds ~0.1 (where the error grows and, at ratio → 1, the car is near roll instability — a useful sanity flag).

**[MEDIUM] §9 — "Bar roll stiffness ~55–60% of total" is a derived consequence, not a free target, and over-determines the system.**
Once ride-frequency targets fix K_w (hence K_φ,spring = 0.5·K_w·t² per axle) and the roll-gradient target fixes K_φ,total, the ARB contribution is forced: `K_φ,ARB = K_φ,total − K_φ,spring`. Whether that lands at 55–60% is an **output to check**, not a knob. Moreover front/rear bar split and the per-axle aux fraction are coupled: you generally cannot independently satisfy front roll-gradient, rear roll-gradient, TLLTD, and a 55–60% fraction on both axles with only two bars unless ride rates also move.
*Correction:* reframe — ride frequency fixes spring roll stiffness; roll-gradient + TLLTD together determine the two required total axle roll stiffnesses (hence the two bar rates) uniquely. Present 55–60% as a sanity band ("if the bar must supply >~60%, springs are too soft / ride-freq target too low"). Flag the over-determination explicitly and report which target was relaxed (recommended: hold ride-freq, relax the 55–60% band).

**[MEDIUM] §9 — m_corner,sprung is required but the document never defines the sprung/unsprung split.**
Both `f = (1/2π)√(K_w/m_corner,sprung)` and `Cc = 2√(K_w·m_corner,sprung)` depend on the sprung corner mass. The mass schedule currently has no sprung/unsprung split, and §9 does not state how unsprung mass (wheel/tyre/upright/brake + a share of arms/spring/driveshaft) is allocated per corner. Using total corner mass overestimates sprung mass → low ride frequency and wrong damper target. **This is a hard prerequisite** (mass schedule must be split before the rates module can be built).
*Correction:* tag each mass-schedule item sprung/unsprung (split shared items — arms/spring/driveshaft — ~50/50 by convention, or expose a per-item sprung fraction); derive m_corner,sprung from it. Document the allocation convention.

**[MEDIUM] §9.1 — ζ being wheel- vs shaft-referenced is unstated; the damper rate could be off by IR².**
The chain computes Cc and C_w at the wheel, then `C_damper = C_w/IR²` at the shaft — internally consistent. But ζ bands (0.2–0.4 bump, etc.) are wheel/sprung-mass properties; a reader could wrongly apply ζ to C_damper directly, an IR² error.
*Correction:* add one sentence — "ζ, Cc and C_w are all wheel-referenced; only the final C_damper is shaft-referenced (divide by IR²)" — mirroring the spring side (K_w wheel-referenced, K_spring shaft-referenced).

**[LOW] §9 / §9.1 — IR must be the same definition everywhere, and spring vs damper IR may differ.**
`K_w = K_spring·IR²` is correct for IR = spring-displacement/wheel-travel. §9.1 says the damper uses "the same IR as the spring," which only holds if spring and damper share a mounting — often they do not.
*Correction:* make IR an explicit per-element input (springIR, damperIR), not a single shared scalar; derive C_damper inside the same function that sets K_spring so the two can never desync (the doc's "one calculation outputs both" enforced structurally).

### 2.4 Brakes & Aero (§10, §11)

**[MEDIUM] §10.2 — Caliper sizing conflates axle torque with wheel torque and omits the factor of 2 for disc faces.**
The chain reads `T_axle = F_brake,axle·R_tyre` then "caliper sized so μ_pad·clamp·R_eff ≥ T_wheel" — but T_wheel is never related to T_axle, and a disc has friction on **both** faces.
*Correction:* write it out —
`T_wheel = T_axle / 2` (two wheels per axle)
`developed brake torque = 2·μ_pad·F_clamp·R_eff`, with `R_eff = (R_o + R_i)/2` (mean pad radius) and `F_clamp = P_line·A_piston·n_piston` per side
`sizing condition: 2·μ_pad·F_clamp·R_eff ≥ T_wheel·SF`.
Keep R_tyre (loaded rolling radius, sets demand) distinct from R_eff (mean pad radius, sets capacity).

**[MEDIUM] §10.2 — Per-stop ΔT puts 100% of axle energy into one rotor and ignores the front/rear energy split.**
`E = ½·m·(v₁² − v₂²)` is the total vehicle KE change (correct), but `ΔT ≈ E_rotor/(m_rotor·c)` needs E_rotor for **one** rotor — never defined. Using total E with one rotor overstates the front ΔT by ~4×.
*Correction:* `E_rotor = E_total · bias_axle / 2` (two rotors per axle). For the repeat-stop case the doc rightly emphasises, add the steady-state heat balance: equilibrium when heat-in per lap = heat rejected (h·A·ΔT). The single-stop adiabatic rise is only the spike on top of a rising baseline and cannot size for fade alone. (c ≈ 460 J/kg·K is fine for steel; grey cast iron ≈ 460–540.)

**[MEDIUM] §10.2 — Donor-disc CHECK has no defined pass/fail metric.**
The donor 312 mm front / 286 mm rear discs are tagged CONSTRAINT "to check against torque and thermal demand," but no acceptance criteria are given (peak rotor temperature limit, per-stop ΔT ceiling, swept-area rule). "Likely adequate, verify" is not actionable for the tool.
*Correction:* add explicit thresholds — e.g. peak single-stop ΔT + ambient ≤ pad/rotor working temp (state assumed limit, ~600 °C cast iron), plus a repeat-stop equilibrium temp from the heat balance. Emit a `NO_REJECTION_DATA` flag rather than silently reporting "adequate" when rejection data is absent.

**[MEDIUM] §10.1 — Dynamic bias is evaluated at one design Ax; the bias-vs-decel locus is the real design object.**
`bias_front(Ax) = %front_static + Ax·(h/L)` is a line of slope h/L. A fixed split (or fixed bias-bar setting) matches the ideal only at one decel; at lower g the car over-biases rearward (rear locks early), at higher g over-biases front. This is the longitudinal analogue of the balance-vs-speed argument §11 rightly makes for aero, but §10.1 gives only a single point.
*Correction:* output `bias_front` as a function of Ax (line of slope h/L from %front_static), and show where a chosen fixed split crosses the ideal line and how much rear-lock margin exists at partial g.

**[MEDIUM] §11 — Aero ride-height sensitivity is named as an input but never given a model.**
The closing parameter set lists "ride-height sensitivity," and the text asserts F_z compresses the suspension at speed — but the closed-loop coupling (F_z lowers ride height → changes Cl·A and CoP → changes F_z) is unmodelled, with no `dClA/dh`, `d(%front_aero)/dh`, sign, or stall caveat. The "platform argument" for anti-dive (§8) cannot be quantified without it.
*Correction:* define ride-height sensitivity as linear coefficients `dClA/dΔh` and `d(%front_aero)/dΔh` about the design ride height; resolve the F_z↔Δh loop (linearise or fixed-point iterate). Add a caveat that real floors are non-linear / can stall — outside the linear band the number is unreliable.

**[MEDIUM] §10.1 — "Ideal bias = dynamic front load fraction" silently assumes equal front/rear tyre grip.**
`bias_front = W_f,dyn/W` is the simultaneous-lock optimum only when both axles share the same peak μ. The full condition is `bias_front/bias_rear = (μ_f·W_f,dyn)/(μ_r·W_r,dyn)`. On this mid-engine, rear-biased car with possibly staggered tyres, μ_f = μ_r is a real assumption.
*Correction:* state "ideal bias = W_f,dyn/W assuming equal front/rear tyre-road μ; with dissimilar tyres/loads the optimum shifts toward the higher-μ axle." Keep W_f,dyn/W as the starting estimate, flagged as a μ-equal idealisation.

**[LOW] §11 + §6 — Aero's effect on TLLTD is left implicit and risks double-counting.**
§11 says aero balance behaves "exactly as a stiffer front bar does." That is directionally right for steady-state understeer but mechanistically different: a stiffer front bar shifts the lateral-transfer split (Milliken elastic term) at fixed grip, whereas front downforce adds **vertical load** to the front axle (changing its grip ceiling via tyre load-sensitivity). Treating them as identical risks double-counting in the §5 decomposition.
*Correction:* state that aero enters `core/transfer` as an added vertical axle load (modifying each axle's grip via tyre load-sensitivity), distinct from the roll-stiffness elastic term — not as an equivalent ARB delta. Specify where in §5/§6 the aero F_z is injected.

**[LOW] §10.2 — Symbol drift across the torque/thermal lines.**
F_brake, F_brake,axle, T_axle, T_wheel, R_tyre and R_eff appear within a few lines with no place defining how F_brake,axle relates to bias or how T_axle → T_wheel.
*Correction:* add one definitions block: `F_brake,axle = bias_axle·m·Ax·g; T_axle = F_brake,axle·R_tyre; T_wheel = T_axle/2; caliper develops 2·μ_pad·F_clamp·R_eff ≥ T_wheel`. Distinguish R_tyre from R_eff once, prominently.

### 2.5 Structures & FEA (§14–§18)

**[HIGH] §15 / §18 — Square/rect torsion: §15 flags the Bredt/warping caveat, but §18's frame element silently uses a single GJ/L for all members.**
§15 correctly warns that square/rect torsion uses Bredt's thin-wall closed-tube constant (`J_eff = 4·A_m²·t / perimeter`) and is prone to warping, and §15 **recommends square/rect for longerons/crossmembers** (the primary load-carrying members). But §18's 12-DOF element specifies a single GJ/L per member with no statement of how J is computed. If the solver uses the polar moment (I_x + I_y) for square members it will substantially **over-estimate** their torsional stiffness — and K_T is the headline output the whole §17/§18 effort targets. This biases the K_T estimate high (non-conservative) for exactly the section the doc tells you to use.
*Correction:* in §18 state explicitly that the per-member torsion constant J in GJ/L must be the **St-Venant** constant — `J = 2I` (exact) for round, `J_eff = 4·A_m²·t / perimeter` (Bredt) for closed square/rect, **never** the polar moment for non-circular sections. Note even Bredt ignores warping restraint at welded nodes, so the beam-FEA K_T for a square-longeron frame is optimistic and must be confirmed in shell FEA (cross-reference the §18 "cannot do shell/lozenging" caveat).

**[MEDIUM] §18 — Frame-element bending stiffness shown only as "12EI/L³ etc." — the coupling/rotational terms are load-bearing and omitted.**
The 3D Euler-Bernoulli element has, per bending plane, four distinct magnitudes: `12EI/L³`, `6EI/L²`, `4EI/L`, `2EI/L`. The doc writes only "12EI/L³ etc." The 6EI/L² coupling and 4EI/L, 2EI/L rotational terms are exactly what capture node moment transfer — hence the welded-frame torsional/bending stiffness the section argues beams are needed for. An implementer taking the doc literally could under-build the element.
*Correction:* list the full per-plane block {12EI/L³, 6EI/L², 4EI/L, 2EI/L} plus EA/L axial and GJ/L torsion; cite a standard 12×12 frame element (Przemieniecki / any matrix structural analysis text); state the local→global transform via direction cosines for the two bending planes plus torsion/axial; and record the Euler-Bernoulli (shear neglected) assumption — acceptable for slender chassis tubes.

**[MEDIUM] §17 / §2 — K_T target band 3000–5000 Nm/deg is only loosely consistent with the "3–5× total roll stiffness" rule.**
For a ~750 kg car (sprung weight ~7000 N, sprung-CG-to-roll-axis arm ~0.25 m → roll moment ~1750 Nm/g), hitting a 1.0 deg/g roll gradient needs total roll stiffness ≈ 1750 Nm/deg, so 3–5× ≈ 5300–8800 Nm/deg — **above** the stated 3000–5000 band. The fixed band reconciles with the multiplier rule only at the soft (~1.5 deg/g) roll-gradient end.
*Correction:* make the K_T target **DERIVED** from the actual computed total roll stiffness (3–5×) rather than a fixed absolute band; present 3000–5000 as an illustrative order of magnitude only, and flag when the fixed band and the 3–5× rule disagree for the chosen roll gradient.

**[MEDIUM] §18 — Beam-FEA K_T omits shear panels, so the bays that dominate real torsional stiffness are unmodelled; the caveat is present but its quantitative weight is understated.**
§14 correctly states most road "spaceframes" are semi-spaceframes whose un-triangulatable bays (cockpit, footwell, engine bay) carry shear via stressed panels, and "a spaceframe analysed without its shear panels is misleading." §18 lists shear panels as out of scope. The risk: beam-only K_T can be wrong by a **large factor** (not a small correction), yet §18 presents it as a usable "estimate to design toward the §17 target."
*Correction:* state explicitly that beam-FEA K_T is valid for **relative comparison and soft-bay finding only**, and may differ from the panelled structure's true K_T by a large margin; the absolute §17 target must be certified in the panelled SolidWorks/shell FEA. Sharpen the wording from "estimate" to "relative-comparison-only for absolute K_T."

**[MEDIUM] §17 / §18 / §1 — Unit-mix latent risk: K_T and frame stiffness require SI metres while the component convention is mm.**
EA/L, 12EI/L³, GJ/L and the K_T couple T = F·t_front are extremely unit-sensitive (I in mm⁴ vs m⁴ is a 1e12 factor; L mm vs m is 1e3). A mixed assembly silently produces a plausible-looking K_T off by orders of magnitude.
*Correction:* mandate a single consistent unit system for the entire frame assembly (recommend SI: m, N, Pa), converting all mm geometry once at module entry; add a K_T order-of-magnitude assertion (expect 1e3–1e4 Nm/deg) as a guard. Pairs with the branded-unit-types recommendation.

**[LOW] §18 / §14 — "A pin-jointed truss cannot estimate torsional stiffness of a welded frame" is slightly overstated.**
A fully triangulated pin-jointed truss does have a finite elastic torsional stiffness (§14's ideal spaceframe is precisely a truss idealisation). The real reasons a truss is inadequate are: (1) partially-triangulated bays become kinematic mechanisms / singular in a pure pin model; (2) welded nodes transfer moments the truss discards.
*Correction:* reword to "a pin-jointed truss model goes singular wherever a bay is not fully triangulated (cockpit/footwell/engine-bay openings) and discards moment transfer at welded nodes — so it cannot reliably estimate the torsional stiffness of a real semi-spaceframe." Ties cleanly to the §14 shear-panel point.

**[LOW] §18 — Euler buckling end-fixity Kₑ.**
`P_cr = π²·E·I/(Kₑ·L)²` with Kₑ = 1 (pinned-pinned) is conservative for welded nodes (which are between pinned, Kₑ=1, and fixed, Kₑ=0.5).
*Correction:* record Kₑ = 1 as the chosen first-pass conservatism so a reader does not mistake the buckling SF for pessimism; note welded joints are partially fixed.

---

## 3. Prioritised HIGH-Severity Items (resolve before/while building)

1. **§15/§18 — Square-tube torsion constant (HIGH).** Define J in GJ/L as the St-Venant constant (round J = 2I exact; square/rect J_eff = Bredt 4·A_m²·t/perimeter), never the polar moment. This directly biases the headline K_T high for the recommended longeron sections. Add an assembly-level test: a single square-tube member in pure torsion must match `T·L/(G·J_Bredt)` and differ from `T·L/(G·I_polar)` by the known ratio. *(Owner: core/frame.)*

The remaining items below are MEDIUM but are the highest-leverage corrections to land alongside their modules, because each produces a wrong **magnitude** or wrong **sign** in a consumed output:

2. **§8 — Pitch-gradient lever + deg conversion + per-axle split.** Implement the corrected closed form `(W·h)/K_pitch·(180/π)` and separate braking (front anti-dive) vs acceleration (rear anti-squat) cases. *(core/transfer / core/metrics.)*
3. **§10.2 — Brake torque/caliper/thermal errors.** Add T_wheel = T_axle/2, the factor-of-2 disc faces, and per-rotor energy E·bias_axle/2; define donor-disc pass/fail thresholds. *(core/brakes.)*
4. **§9 — Sprung/unsprung mass split (hard prerequisite).** The mass schedule must tag sprung/unsprung before core/rates can compute ride frequency or damper rates at all. *(core/spec — must land before core/rates.)*
5. **§5/§9/§17/§18 — Unit discipline (N vs kg, mm vs m).** Force kg→N at the spec boundary and a single SI system in the frame assembly; brand units. The frame K_T and roll-gradient are the highest-consequence slip points. *(core/units, applied at every boundary.)*
6. **§12 — Dynamic Ackermann sign bug.** Fix inner/outer identification so anti-Ackermann reads negative, agreeing with static Ackermann. *(core/metrics — assert the corrected sign, do not lock the old value.)*
7. **§9 — Roll-gradient jacking term + ARB over-determination.** Use the exact denominator (or warn when the ratio > 0.1); treat the 55–60% bar fraction as a check, not a target, and report which constraint was relaxed. *(core/rates.)*

---

## 4. Noted Strengths

The document is built on a large body of **correctly verified physics**, confirmed by independent re-derivation across reviewers:

- **§5 — Milliken three-term lateral decomposition** sums to the total `W·Ay·h/t` to ~1% in a worked case (the residual is the standard linear roll-axis-interpolation artifact); per-axle division by t_axle, sprung/unsprung weighting, and the elastic term as the tunable knob are all correct and match RCVD. Sign convention (stiffer front bar → more front transfer → understeer) is right.
- **§8 — Anti-dive and anti-squat** verified to 100% at the limiting geometry; the contact-patch (front, outboard brakes) vs wheel-centre (rear, chassis-mounted diff via halfshafts) reference distinction is exactly right and frequently botched elsewhere. The prototype implements both reference points faithfully, including the opposite denominator sense (front IC rearward, rear IC forward).
- **§9 / §9.1 — Rate, ride-frequency, roll-stiffness and damping chain** all re-derive cleanly: `K_w = K_spring·IR²`, `K_φ,spring = 0.5·K_w·t²` (no double-count — the 0.5 covers both springs), `K_pitch = K_ride,f·a² + K_ride,r·c²`, `Cc = 2√(K_w·m)`, `C_damper = C_w/IR²`. Internally consistent with the §5 elastic term.
- **§11 — Aero load equations** (`F_z = ½ρv²·Cl·A`, `F_x = ½ρv²·Cd·A`) are correct; the no-CFD load-and-balance scoping and especially the **balance-vs-speed** argument (front-biased downforce = high-speed understeer the mechanical setup cannot see) are genuinely good design decisions.
- **§15 — Round-tube section properties** are exact, including `J = 2I` (the exact polar identity for axisymmetric sections); hollow-rect A and I_x are correct.
- **§17/§18 — Euler buckling, the K_T couple method (T = F·t_front, θ ≈ (δ_L + δ_R)/t_front), member stress/SF superposition, and the 1.5–3× quasi-static dynamic-amplification load-case method** all re-derive correctly; the single-wheel kerb strike is correctly singled out as a distinct governing case.
- **§7 — Kinematic statics** (KPI, caster, scrub, trail, the strut MacPherson perpendicular-upper-link rule, and the side-view IC by finite difference) are correct in sign and magnitude; e.g. DW KPI = atan2(60,340) = 10.0°, scrub = +23.5 mm, strut caster = 1.28° all reproduce by hand. These are excellent regression-test anchors.
- **§6 — The closed balance-loop framing** (geometry + mass + rates → TLLTD → balance, with a consistency-check flag) is a real structural strength, as is the **SOLVER/CHECKER-hangs-off-a-shared-centre** architecture.
- **Honest caveats throughout** are appropriate and should be kept: the ride-frequency method is a respected baseline to verify against an explicit travel budget; the flat-ride 10–20% rear offset is a wheelbase/speed convention, not a law; the beam solver cannot certify K_T absolutely (panels dominate at the cockpit opening). The document's intellectual honesty about its own simplifications is a notable quality.
