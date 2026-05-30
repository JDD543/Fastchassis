// ui/App — shell: tab router + corner selector, wrapped in the shared SpecProvider.

import { useState } from "react";
import type { Corner } from "../core/geometry.ts";
import { ACCENT, BG, GRID, tabBig, tabBtn } from "../styles/theme.ts";
import { SpecProvider, useSpec } from "./SpecContext.tsx";
import { EditorTab } from "./tabs/EditorTab.tsx";
import { DiagramsTab } from "./tabs/DiagramsTab.tsx";
import { SolverTab } from "./tabs/SolverTab.tsx";
import { AnalysisTab } from "./tabs/AnalysisTab.tsx";

type Tab = "editor" | "diagrams" | "solver" | "analysis";

function Shell() {
  const { data } = useSpec();
  const [tab, setTab] = useState<Tab>("editor");
  const [corner, setCorner] = useState<Corner>("front");

  return (
    <div
      style={{
        background: BG,
        minHeight: "100vh",
        color: "#e7e7ea",
        fontFamily: "'JetBrains Mono',ui-monospace,monospace",
        WebkitTextSizeAdjust: "100%",
        overflowX: "hidden",
      }}
    >
      <style>{`@import url('https://fonts.googleapis.com/css2?family=Archivo:wght@600;800&family=JetBrains+Mono:wght@400;500;700&display=swap');
        *{box-sizing:border-box} input{font-family:'JetBrains Mono',monospace} input[type=number]::-webkit-inner-spin-button{opacity:.4}
        ::-webkit-scrollbar{height:8px;width:8px}::-webkit-scrollbar-thumb{background:#33343a;border-radius:4px}`}</style>
      <div style={{ maxWidth: 1120, margin: "0 auto" }}>
        <div style={{ borderBottom: `1px solid ${GRID}`, padding: 12, display: "flex", flexDirection: "column", gap: 8 }}>
          <div style={{ fontFamily: "'Archivo',sans-serif", fontWeight: 800, fontSize: 17, letterSpacing: "-0.02em" }}>
            SUSPENSION GEOMETRY MAKER <span style={{ color: ACCENT }}>v0.9</span>
          </div>
          <div style={{ display: "flex", gap: 6 }}>
            {([["editor", "EDITOR"], ["diagrams", "DIAGRAMS"], ["solver", "SOLVER"], ["analysis", "ANALYSIS"]] as [Tab, string][]).map(([t, l]) => (
              <button key={t} onClick={() => setTab(t)} style={{ ...tabBig(tab === t), flex: 1 }}>
                {l}
              </button>
            ))}
          </div>
          <div style={{ display: "flex", gap: 6 }}>
            {(["front", "rear"] as Corner[]).map((c) => (
              <button key={c} onClick={() => setCorner(c)} style={{ ...tabBtn(corner === c), flex: 1 }}>
                {c.toUpperCase()} · {data[c].type === "dw" ? "DW" : "STRUT"}
              </button>
            ))}
          </div>
        </div>

        {tab === "editor" ? (
          <EditorTab corner={corner} />
        ) : tab === "diagrams" ? (
          <DiagramsTab />
        ) : tab === "solver" ? (
          <SolverTab corner={corner} />
        ) : (
          <AnalysisTab />
        )}
      </div>
    </div>
  );
}

export default function App() {
  return (
    <SpecProvider>
      <Shell />
    </SpecProvider>
  );
}
