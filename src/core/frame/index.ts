// core/frame — 3D beam/frame FEA (§17/§18). ONE module boundary: downstream imports ONLY from
// here, never the individual sub-files (preserves the §21 core/frame module identity).
//
// Validates targets (K_T, member stress, buckling) for the SolidWorks shell/panel/weld FEA to
// MEET. Beam-only K_T is relative-comparison + soft-bay-finding; absolute certification is FEA's.
//
// Still to layer on (noted): loadcases.ts (§18 quasi-static cases — trails transfer/brakes) and a
// Web Worker boundary (src/workers/frame.worker.ts) to keep the dense solve off the main thread.

export * from "./section.ts";
export * from "./element.ts";
export * from "./assemble.ts";
export * from "./checks.ts";
