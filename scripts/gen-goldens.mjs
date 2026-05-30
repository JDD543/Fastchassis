// gen-goldens.mjs — FROZEN snapshot of the SuspensionGeometryMaker v0.9 prototype math.
//
// Purpose (PLAN.md §7, C9): produce INDEPENDENT golden values by executing the original
// prototype's pure functions, so the TypeScript port can be asserted against numbers that were
// NOT hand-transcribed. Run: `node scripts/gen-goldens.mjs` → prints JSON to stdout.
//
// This file is a verbatim copy of the prototype's numerical core (no React). Do not "improve"
// it — it exists to reproduce v0.9 behaviour exactly, including its known bugs (e.g. the
// ackermannDynamic sign issue), which the port's FIX-PENDING tests deliberately diverge from.

// ---- vec ----
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
  add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
  sc = (a, s) => [a[0] * s, a[1] * s, a[2] * s],
  dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
  cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
  norm = (a) => Math.hypot(a[0], a[1], a[2]),
  unit = (a) => {
    const n = norm(a) || 1;
    return sc(a, 1 / n);
  };
function rot(p, O, k, th) {
  const r = sub(p, O),
    c = Math.cos(th),
    s = Math.sin(th);
  return add(O, add(add(sc(r, c), sc(cross(k, r), s)), sc(k, dot(k, r) * (1 - c))));
}
function alignRot(p, O, u0, u) {
  let ax = cross(u0, u);
  const sn = norm(ax),
    cs = dot(u0, u);
  if (sn < 1e-9) return p;
  ax = sc(ax, 1 / sn);
  return rot(p, O, ax, Math.atan2(sn, cs));
}
function newton(f, x0) {
  let x = x0;
  for (let i = 0; i < 60; i++) {
    const F = f(x),
      dF = (f(x + 1e-4) - F) / 1e-4;
    if (Math.abs(dF) < 1e-12) break;
    let st = F / dF;
    st = Math.max(-0.3, Math.min(0.3, st));
    x -= st;
    if (Math.abs(F) < 1e-8) break;
  }
  return x;
}
function lineX(p1, p2, p3, p4) {
  const d1 = [p2[0] - p1[0], p2[1] - p1[1]],
    d2 = [p4[0] - p3[0], p4[1] - p3[1]],
    den = d1[0] * d2[1] - d1[1] * d2[0];
  if (Math.abs(den) < 1e-9) return null;
  const t = ((p3[0] - p1[0]) * d2[1] - (p3[1] - p1[1]) * d2[0]) / den;
  return [p1[0] + t * d1[0], p1[1] + t * d1[1]];
}
function rcFromIC(IC, WCy, hT) {
  if (!IC) return null;
  const cp = [WCy, 0],
    dd = [cp[0] - IC[0], cp[1] - IC[1]];
  if (Math.abs(dd[0]) < 1e-9) return null;
  return IC[1] + ((-hT - IC[0]) / dd[0]) * dd[1];
}

// ---- geometry constants ----
const ORDER = {
  strut: ["WC", "spinTip", "LBJ", "Cf", "Cr", "T", "Ro", "Ri"],
  dw: ["WC", "spinTip", "LBJ", "UBJ", "Lf", "Lr", "Uf", "Ur", "Ro", "Ri"],
};
const UPK = {
  strut: ["WC", "spinTip", "LBJ", "Ro"],
  dw: ["WC", "spinTip", "LBJ", "UBJ", "Ro"],
};
const STRUT = {
  front: { WC: [0, 0, 310], spinTip: [0, 1, 310], LBJ: [5, -40, 150], Cf: [120, -430, 165], Cr: [-180, -430, 175], T: [-10, -180, 820], Ro: [150, -70, 180], Ri: [150, -430, 180] },
  rear: { WC: [0, 0, 310], spinTip: [0, 1, 310], LBJ: [5, -40, 150], Cf: [120, -430, 165], Cr: [-180, -430, 175], T: [-10, -180, 820], Ro: [-150, -70, 180], Ri: [-150, -430, 180] },
};
const DW = {
  front: { WC: [0, 0, 310], spinTip: [0, 1, 310], LBJ: [0, -50, 150], UBJ: [0, -110, 490], Lf: [150, -410, 140], Lr: [-150, -410, 150], Uf: [150, -330, 470], Ur: [-150, -330, 470], Ro: [150, -80, 180], Ri: [150, -440, 180] },
  rear: { WC: [0, 0, 310], spinTip: [0, 1, 310], LBJ: [0, -50, 150], UBJ: [0, -110, 490], Lf: [150, -410, 140], Lr: [-150, -410, 150], Uf: [150, -330, 470], Ur: [-150, -330, 470], Ro: [-150, -80, 180], Ri: [-150, -440, 180] },
};
const VEH0 = { wheelbase: 2530, ftrack: 1570, rtrack: 1570, cogH: 300, frontPct: 44, brakeBiasF: 65 };
const steerAxis = (hp, type) => (type === "dw" ? sub(hp.UBJ, hp.LBJ) : sub(hp.T, hp.LBJ));
const topPt = (hp, type) => (type === "dw" ? hp.UBJ : hp.T);

// ---- kinematics ----
function buildStrut(hp, hT) {
  const LBJ0 = hp.LBJ.slice(),
    ax = unit(sub(hp.Cr, hp.Cf)),
    w = sub(hp.LBJ, hp.Cf),
    c = add(hp.Cf, sc(ax, dot(w, ax))),
    u0 = unit(sub(hp.T, LBJ0)),
    Lt = norm(sub(hp.Ro, hp.Ri));
  function solve(th, dR) {
    const LBJ = rot(LBJ0, c, ax, th),
      u = unit(sub(hp.T, LBJ)),
      tr = sub(LBJ, LBJ0),
      b = {};
    for (const k of UPK.strut) b[k] = add(alignRot(hp[k], LBJ0, u0, u), tr);
    const Ri = add(hp.Ri, [0, dR, 0]),
      phi = newton((p) => norm(sub(rot(b.Ro, LBJ, u, p), Ri)) - Lt, 0),
      P = { LBJ };
    for (const k of UPK.strut) P[k] = rot(b[k], LBJ, u, phi);
    const sp = unit(sub(P.spinTip, P.WC)),
      inner = [(hp.Cf[1] + hp.Cr[1]) / 2, (hp.Cf[2] + hp.Cr[2]) / 2];
    const uYZ = [u[1], u[2]],
      perp = [-uYZ[1], uYZ[0]],
      T = [hp.T[1], hp.T[2]];
    const IC = lineX([P.LBJ[1], P.LBJ[2]], inner, T, [T[0] + perp[0], T[1] + perp[1]]);
    return {
      P,
      travel: P.WC[2] - hp.WC[2],
      camber: (-Math.atan2(sp[2], sp[1]) * 180) / Math.PI,
      toe: (Math.atan2(sp[0], sp[1]) * 180) / Math.PI,
      halftrack: P.WC[1] - hp.WC[1],
      rcH: rcFromIC(IC, P.WC[1], hT),
      steer: (phi * 180) / Math.PI,
    };
  }
  return { solve };
}
function buildDW(hp, hT) {
  const aL = unit(sub(hp.Lr, hp.Lf)),
    cL = add(hp.Lf, sc(aL, dot(sub(hp.LBJ, hp.Lf), aL)));
  const aU = unit(sub(hp.Ur, hp.Uf)),
    cU = add(hp.Uf, sc(aU, dot(sub(hp.UBJ, hp.Uf), aU)));
  const dUL = norm(sub(hp.UBJ, hp.LBJ)),
    n0 = unit(sub(hp.UBJ, hp.LBJ)),
    Lt = norm(sub(hp.Ro, hp.Ri));
  function solve(thL, dR) {
    const LBJ = rot(hp.LBJ, cL, aL, thL);
    const thU = newton((t) => norm(sub(rot(hp.UBJ, cU, aU, t), LBJ)) - dUL, thL),
      UBJ = rot(hp.UBJ, cU, aU, thU),
      np = unit(sub(UBJ, LBJ));
    const base = (X) => add(alignRot(X, hp.LBJ, n0, np), sub(LBJ, hp.LBJ));
    const Ri = add(hp.Ri, [0, dR, 0]),
      RoB = base(hp.Ro),
      phi = newton((p) => norm(sub(rot(RoB, LBJ, np, p), Ri)) - Lt, 0),
      P = {};
    for (const k of UPK.dw) P[k] = rot(base(hp[k]), LBJ, np, phi);
    const sp = unit(sub(P.spinTip, P.WC));
    const lowIn = [(hp.Lf[1] + hp.Lr[1]) / 2, (hp.Lf[2] + hp.Lr[2]) / 2],
      upIn = [(hp.Uf[1] + hp.Ur[1]) / 2, (hp.Uf[2] + hp.Ur[2]) / 2];
    const IC = lineX([P.LBJ[1], P.LBJ[2]], lowIn, [P.UBJ[1], P.UBJ[2]], upIn);
    return {
      P,
      travel: P.WC[2] - hp.WC[2],
      camber: (-Math.atan2(sp[2], sp[1]) * 180) / Math.PI,
      toe: (Math.atan2(sp[0], sp[1]) * 180) / Math.PI,
      halftrack: P.WC[1] - hp.WC[1],
      rcH: rcFromIC(IC, P.WC[1], hT),
      steer: (phi * 180) / Math.PI,
    };
  }
  return { solve };
}
const makeSolver = (hp, type, hT) => (type === "dw" ? buildDW(hp, hT) : buildStrut(hp, hT));

function staticMetrics(hp, type) {
  const axis = steerAxis(hp, type),
    kpi = (Math.atan2(-axis[1], axis[2]) * 180) / Math.PI,
    caster = (Math.atan2(-axis[0], axis[2]) * 180) / Math.PI;
  const t = (0 - hp.LBJ[2]) / axis[2],
    gy = hp.LBJ[1] + t * axis[1],
    gx = hp.LBJ[0] + t * axis[0],
    sp = unit(sub(hp.spinTip, hp.WC));
  return {
    kpi,
    caster,
    scrub: hp.WC[1] - gy,
    trail: gx - hp.WC[0],
    camber: (-Math.atan2(sp[2], sp[1]) * 180) / Math.PI,
    toe: (Math.atan2(sp[0], sp[1]) * 180) / Math.PI,
  };
}
function sweep(hp, type, hT) {
  const { solve } = makeSolver(hp, type, hT),
    rows = [];
  for (let th = -0.22; th <= 0.221; th += 0.01) {
    const r = solve(th, 0);
    if (r.travel > -65 && r.travel < 65)
      rows.push({
        travel: +r.travel.toFixed(1),
        camber: +r.camber.toFixed(3),
        toe: +r.toe.toFixed(3),
        rcH: r.rcH == null ? null : +r.rcH.toFixed(1),
        halftrack: +r.halftrack.toFixed(2),
      });
  }
  rows.sort((a, b) => a.travel - b.travel);
  const near = rows.filter((r) => Math.abs(r.travel) < 20);
  let bs = null;
  if (near.length > 2) {
    const a = near[0],
      b = near[near.length - 1];
    bs = (b.toe - a.toe) / (b.travel - a.travel);
  }
  return { rows, bsGrad: bs };
}
function sideIC(hp, type) {
  const { solve } = makeSolver(hp, type),
    e = 0.02,
    a = solve(e, 0).P,
    b = solve(-e, 0).P;
  const vW = [a.WC[0] - b.WC[0], a.WC[2] - b.WC[2]],
    vL = [a.LBJ[0] - b.LBJ[0], a.LBJ[2] - b.LBJ[2]],
    WC = [hp.WC[0], hp.WC[2]],
    LB = [hp.LBJ[0], hp.LBJ[2]];
  const pW = [-vW[1], vW[0]],
    pL = [-vL[1], vL[0]],
    den = pW[0] * -pL[1] - pW[1] * -pL[0];
  if (Math.abs(den) < 1e-6) return null;
  const t = ((LB[0] - WC[0]) * -pL[1] - (LB[1] - WC[1]) * -pL[0]) / den;
  return [WC[0] + t * pW[0], WC[1] + t * pW[1]];
}
function antiDive(hp, type, L, h, Kbf) {
  const IC = sideIC(hp, type);
  if (!IC) return null;
  return (IC[1] / ((hp.WC[0] - IC[0]) || 1e-9)) * (L / h) * Kbf * 100;
}
function antiSquat(hp, type, L, h) {
  const IC = sideIC(hp, type);
  if (!IC) return null;
  return ((IC[1] - hp.WC[2]) / ((IC[0] - hp.WC[0]) || 1e-9)) * (L / h) * 100;
}
function ackermannStatic(hp, type, L, hf) {
  const LBJ = hp.LBJ,
    Ro = hp.Ro,
    top = topPt(hp, type),
    tz = (Ro[2] - LBJ[2]) / ((top[2] - LBJ[2]) || 1e-9);
  const Kv = [L + LBJ[0] + tz * (top[0] - LBJ[0]), hf + LBJ[1] + tz * (top[1] - LBJ[1])],
    Rov = [L + Ro[0], hf + Ro[1]],
    dir = [Rov[0] - Kv[0], Rov[1] - Kv[1]];
  let Y0 = null,
    pct = null,
    Xconv = null;
  if (Math.abs(dir[0]) > 1e-9) {
    const s = (0 - Kv[0]) / dir[0];
    Y0 = Kv[1] + s * dir[1];
    pct = (1 - Y0 / (Kv[1] || 1e-9)) * 100;
  }
  if (Math.abs(dir[1]) > 1e-9) {
    const t = -Kv[1] / dir[1];
    Xconv = Kv[0] + t * dir[0];
  }
  return { Kv, Rov, dir, Y0, pct, Xconv };
}
function ackermannDynamic(dR, dL, L, track) {
  const aR = (Math.abs(dR) * Math.PI) / 180,
    aL = (Math.abs(dL) * Math.PI) / 180;
  if (Math.max(aR, aL) < (1.5 * Math.PI) / 180) return null;
  const dIn = Math.max(aR, aL),
    dOut = Math.min(aR, aL);
  return ((1 / Math.tan(dOut) - 1 / Math.tan(dIn)) / (track / L)) * 100;
}
function metricsAll(hp, type, c) {
  const st = staticMetrics(hp, type),
    S = makeSolver(hp, type, c.hT),
    sp = S.solve(0.04, 0),
    sm = S.solve(-0.04, 0),
    dt = sp.travel - sm.travel || 1;
  return {
    camber: st.camber,
    toe: st.toe,
    caster: st.caster,
    kpi: st.kpi,
    scrub: st.scrub,
    rcH: S.solve(0, 0).rcH,
    camberGain: ((sp.camber - sm.camber) / dt) * 10,
    bumpSteer: ((sp.toe - sm.toe) / dt) * 10,
    ack: ackermannStatic(hp, type, c.wheelbase, c.track / 2).pct,
    antiDive: antiDive(hp, type, c.wheelbase, c.cogH, c.brakeBiasF / 100),
    antiSquat: antiSquat(hp, type, c.wheelbase, c.cogH),
  };
}

// ---- io ----
const swEquations = (F, R) => {
  const L = ["' Suspension hardpoints (mm). Equations > Link to external file.", "' Suspension Geometry Maker v0.9", ""];
  const emit = (p, c) =>
    ORDER[c.type].forEach((k) => {
      const v = c.hp[k];
      ["x", "y", "z"].forEach((a, i) => L.push(`"${p}_${k}_${a}"= ${v[i]}`));
    });
  L.push(`' FRONT (${F.type})`);
  emit("FL", F);
  L.push("", `' REAR (${R.type})`);
  emit("RL", R);
  return L.join("\n");
};
const xyzPoints = (c) => ORDER[c.type].map((k) => c.hp[k].join("\t")).join("\n");

// ---- emit goldens at the canonical ctx (prototype VEH0) ----
const ctxFor = (corner) => ({
  hT: (corner === "front" ? VEH0.ftrack : VEH0.rtrack) / 2,
  wheelbase: VEH0.wheelbase,
  track: corner === "front" ? VEH0.ftrack : VEH0.rtrack,
  cogH: VEH0.cogH,
  brakeBiasF: VEH0.brakeBiasF,
});

const out = { ctx: VEH0, configs: {} };
for (const type of ["strut", "dw"]) {
  for (const corner of ["front", "rear"]) {
    const hp = (type === "dw" ? DW : STRUT)[corner];
    const c = ctxFor(corner);
    const swp = sweep(hp, type, c.hT);
    out.configs[`${type}.${corner}`] = {
      static: staticMetrics(hp, type),
      metricsAll: metricsAll(hp, type, c),
      sideIC: sideIC(hp, type),
      sweep: { bsGrad: swp.bsGrad, rowCount: swp.rows.length, rows: swp.rows },
      ackStatic: (() => {
        const a = ackermannStatic(hp, type, c.wheelbase, c.track / 2);
        return { pct: a.pct, Y0: a.Y0, Xconv: a.Xconv };
      })(),
    };
  }
}
// io snapshots use a strut/strut project (the prototype default)
out.io = {
  swEquations: swEquations({ type: "strut", hp: STRUT.front }, { type: "strut", hp: STRUT.rear }),
  xyzStrutFront: xyzPoints({ type: "strut", hp: STRUT.front }),
};

process.stdout.write(JSON.stringify(out, null, 2));
