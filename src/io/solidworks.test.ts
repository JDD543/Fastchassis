import { describe, it, expect } from "vitest";
import { swEquations, xyzPoints, serializeProject, parseProject, type ProjectState } from "./solidworks.ts";
import { STRUT } from "../core/geometry.ts";
import goldensJson from "../core/__fixtures__/goldens.json";

const G = goldensJson as unknown as { io: { swEquations: string; xyzStrutFront: string } };

describe("io/solidworks — FIDELITY snapshot (byte-exact vs prototype)", () => {
  it("swEquations reproduces the v0.9 format exactly", () => {
    const out = swEquations({ type: "strut", hp: STRUT.front }, { type: "strut", hp: STRUT.rear });
    expect(out).toBe(G.io.swEquations);
  });

  it("xyzPoints reproduces the v0.9 tab-separated format", () => {
    expect(xyzPoints({ type: "strut", hp: STRUT.front })).toBe(G.io.xyzStrutFront);
  });
});

describe("io/solidworks — project round-trip & error surfacing", () => {
  const state: ProjectState = {
    data: { front: { type: "strut", hp: STRUT.front, locks: {} }, rear: { type: "strut", hp: STRUT.rear, locks: {} } },
    veh: { wheelbase: 2530 },
    version: 1,
  };

  it("serialize → parse round-trips deep-equal", () => {
    const r = parseProject(serializeProject(state));
    expect(r.ok).toBe(true);
    if (r.ok) expect(r.state).toEqual(state);
  });

  it("malformed JSON reports a reason (no silent swallow)", () => {
    const r = parseProject("{ not json");
    expect(r.ok).toBe(false);
    if (!r.ok) expect(r.error).toMatch(/not valid JSON/);
  });

  it("valid JSON missing data is rejected with a reason", () => {
    const r = parseProject('{"veh":{}}');
    expect(r.ok).toBe(false);
    if (!r.ok) expect(r.error).toMatch(/data/);
  });
});
