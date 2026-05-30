// ui/tabs/SolverTab — pick reachable metric targets, run the LM solver, review/undo the result.

import { useMemo, useState } from "react";
import { ORDER, type Corner, type PointKey } from "../../core/geometry.ts";
import { clone } from "../../core/vec.ts";
import { metricsAll } from "../../core/metrics.ts";
import { lmSolve, reachable, TARGETS, type FreeCoord, type MetricKey, type SolveResult } from "../../core/solver.ts";
import { SectionTitle } from "../components.tsx";
import { ACCENT, btn, GREEN, GRID, inp, PANEL } from "../../styles/theme.ts";
import { useSpec } from "../SpecContext.tsx";

interface TgtState {
  on: boolean;
  val: number | null;
}

export function SolverTab({ corner }: { corner: Corner }) {
  const { data, setData, ctxFor } = useSpec();
  const C = data[corner];
  const type = C.type;
  const locks = C.locks;
  const hp = C.hp;
  const ctx = ctxFor(corner);

  const [tgt, setTgt] = useState<Record<string, TgtState>>({});
  const [sres, setSres] = useState<(SolveResult & { n?: number; m?: number }) | null>(null);
  const [snap, setSnap] = useState<typeof hp | null>(null);

  const live = useMemo(() => {
    try {
      return metricsAll(hp, type, ctx) as unknown as Record<string, number | null>;
    } catch {
      return null;
    }
  }, [hp, type, ctx]);

  const freeKeys = ORDER[type].filter((k) => !locks[k]);
  const lockedKeys = ORDER[type].filter((k) => locks[k]);
  const setT = (key: string, patch: Partial<TgtState>) => setTgt((s) => ({ ...s, [key]: { ...(s[key] ?? { on: false, val: null }), ...patch } }));
  const initVal = (key: MetricKey): number => {
    const c = live ? live[key] : null;
    return c == null ? 0 : +c.toFixed(2);
  };

  const runSolve = () => {
    const free: FreeCoord[] = [];
    ORDER[type].forEach((k) => {
      if (!locks[k]) for (const i of [0, 1, 2] as const) free.push({ k: k as PointKey, i });
    });
    const targets = TARGETS.filter((t) => tgt[t.key]?.on && reachable(t.key, type, locks)).map((t) => ({ key: t.key, value: +(tgt[t.key]!.val ?? 0) }));
    if (!targets.length) {
      setSres({ error: "Enable at least one reachable target with a value." });
      return;
    }
    if (!free.length) {
      setSres({ error: "Unlock at least one point for the solver to move." });
      return;
    }
    const res = lmSolve(hp, type, ctx, free, targets);
    if (res.error) {
      setSres(res);
      return;
    }
    setSnap(clone(hp));
    setData((d) => ({ ...d, [corner]: { ...d[corner], hp: res.hp! } }));
    setSres({ ...res, n: free.length, m: targets.length });
  };
  const undoSolve = () => {
    if (!snap) return;
    setData((d) => ({ ...d, [corner]: { ...d[corner], hp: snap } }));
    setSnap(null);
    setSres(null);
  };

  return (
    <div style={{ padding: 12, maxWidth: 780 }}>
      <SectionTitle>
        TARGET SOLVER — {corner} corner ({type === "dw" ? "double wishbone" : "strut"})
      </SectionTitle>
      <div style={{ fontSize: 10, color: "#7a7b82", lineHeight: 1.6, marginBottom: 10 }}>
        Moves <b style={{ color: ACCENT }}>free</b> points (damped least-squares) to hit enabled targets, never touching <b style={{ color: "#cfd0d6" }}>locked</b> points. Free:{" "}
        {freeKeys.join(", ") || "none"} ({freeKeys.length * 3} coords). Locked: {lockedKeys.join(", ") || "none"}. Adjust locks in EDITOR.
      </div>
      <div style={{ display: "flex", flexDirection: "column", gap: 5 }}>
        {TARGETS.map((t) => {
          const reach = reachable(t.key, type, locks);
          const cur = live ? live[t.key] : null;
          const st = tgt[t.key] ?? { on: false, val: null };
          return (
            <div key={t.key} style={{ display: "flex", alignItems: "center", gap: 8, background: PANEL, border: `1px solid ${st.on && reach ? ACCENT : GRID}`, borderRadius: 6, padding: "7px 9px", opacity: reach ? 1 : 0.5 }}>
              <input
                type="checkbox"
                checked={!!st.on}
                disabled={!reach}
                onChange={(e) => setT(t.key, { on: e.target.checked, val: st.val == null ? initVal(t.key) : st.val })}
                style={{ accentColor: ACCENT, width: 18, height: 18, flexShrink: 0 }}
              />
              <div style={{ flex: 1, minWidth: 0 }}>
                <div style={{ fontSize: 12, fontWeight: 700 }}>
                  {t.label} <span style={{ fontSize: 9, color: "#7a7b82" }}>{t.unit}</span>
                </div>
                <div style={{ fontSize: 9, color: "#7a7b82" }}>
                  now {cur == null ? "—" : cur.toFixed(2)}
                  {reach ? "" : " · fixed by locked points"}
                </div>
              </div>
              <input
                type="number"
                inputMode="numeric"
                disabled={!reach || !st.on}
                value={st.val == null ? "" : st.val}
                placeholder={String(initVal(t.key))}
                onChange={(e) => setT(t.key, { val: e.target.value === "" ? null : parseFloat(e.target.value) })}
                style={{ ...inp, width: 84, fontSize: 16, padding: "6px 6px", opacity: !reach || !st.on ? 0.4 : 1, flexShrink: 0 }}
              />
            </div>
          );
        })}
      </div>
      <div style={{ display: "flex", gap: 8, marginTop: 12 }}>
        <button onClick={runSolve} style={{ ...btn, background: ACCENT, color: "#0d0e11", border: `1px solid ${ACCENT}`, flex: 1, padding: "11px", fontSize: 13 }}>
          SOLVE
        </button>
        <button onClick={undoSolve} disabled={!snap} style={{ ...btn, opacity: snap ? 1 : 0.4, padding: "11px 16px" }}>
          UNDO
        </button>
      </div>
      {sres &&
        (sres.error ? (
          <div style={{ marginTop: 12, background: "#241a1a", border: "1px solid #f06868", borderRadius: 6, padding: 10, fontSize: 11, color: "#f0a0a0" }}>{sres.error}</div>
        ) : (
          <div style={{ marginTop: 12 }}>
            <div style={{ display: "flex", justifyContent: "space-between", alignItems: "baseline", marginBottom: 6, flexWrap: "wrap", gap: 6 }}>
              <SectionTitle style={{ marginBottom: 0 }}>RESULT</SectionTitle>
              <span style={{ fontSize: 10, color: "#7a7b82" }}>
                rms {sres.rms?.toFixed(2)} tol · {sres.m} targets / {sres.n} free coords
              </span>
            </div>
            <div style={{ display: "flex", flexDirection: "column", gap: 4 }}>
              {sres.report?.map((r) => {
                const T = TARGETS.find((x) => x.key === r.key)!;
                return (
                  <div key={r.key} style={{ display: "flex", justifyContent: "space-between", alignItems: "center", background: PANEL, borderRadius: 4, padding: "6px 9px", fontSize: 11 }}>
                    <span style={{ color: "#9a9ba2" }}>{T.label}</span>
                    <span>
                      <span style={{ color: "#7a7b82" }}>
                        target {r.target}
                        {T.unit} →{" "}
                      </span>
                      <span style={{ color: r.within ? GREEN : "#f06868", fontWeight: 700 }}>
                        {r.got == null ? "—" : r.got.toFixed(2)}
                        {T.unit} {r.within ? "OK" : "miss"}
                      </span>
                    </span>
                  </div>
                );
              })}
            </div>
          </div>
        ))}
    </div>
  );
}
