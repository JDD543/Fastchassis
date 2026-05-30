import { describe, it, expect } from "vitest";
import { downforce, drag, aeroAxleLoad, resolveRideHeight, travelCheck, balanceVsSpeed, type AeroInput } from "./aero.ts";

const p: AeroInput = { clA: 1.0, cdA: 0.8, pctFrontAero: 0.4 };

describe("aero — load equations (CORRECT tier)", () => {
  it("downforce = ½ρv²·ClA; doubling v quadruples it", () => {
    expect(downforce(p, 50)).toBeCloseTo(1500, 6); // 0.5·1.2·2500·1
    expect(downforce(p, 100)).toBeCloseTo(4 * 1500, 6);
  });
  it("drag = ½ρv²·CdA", () => {
    expect(drag(p, 50)).toBeCloseTo(1200, 6); // 0.5·1.2·2500·0.8
  });
  it("axle split by aero balance", () => {
    const a = aeroAxleLoad(p, 50);
    expect(a.frontN).toBeCloseTo(600, 6);
    expect(a.rearN).toBeCloseTo(900, 6);
    expect(a.totalN).toBeCloseTo(1500, 6);
  });
});

describe("aero — ride-height resolution", () => {
  it("no sensitivity → single pass, Δh = Fz/k, ClA unchanged", () => {
    const r = resolveRideHeight(p, 50, 100000); // k = 100 kN/m
    expect(r.clAEffective).toBeCloseTo(1.0, 9);
    expect(r.deltaHM).toBeCloseTo(1500 / 100000, 9); // 0.015 m
    expect(r.iterations).toBeLessThanOrEqual(2);
  });
  it("positive sensitivity → fixed point converges with more downforce", () => {
    const r = resolveRideHeight({ ...p, dClA_dh: 5 }, 50, 100000);
    expect(r.clAEffective).toBeGreaterThan(1.0);
    expect(r.iterations).toBeLessThan(50);
  });
});

describe("aero — travel & flags", () => {
  it("flags travel-budget exceeded at top speed", () => {
    const flags = travelCheck(p, { vTop: 80, springRateNpm: 60000, availableTravelM: 0.03 });
    expect(flags.some((f) => f.code === "TRAVEL_BUDGET_EXCEEDED")).toBe(true);
  });
  it("flags requested-but-absent ride-height sensitivity", () => {
    const flags = travelCheck(p, { vTop: 40, springRateNpm: 200000, availableTravelM: 0.1, expectSensitivity: true });
    expect(flags.some((f) => f.code === "NO_RIDE_HEIGHT_SENSITIVITY")).toBe(true);
  });
});

describe("aero — balance vs speed", () => {
  it("produces a monotonic-in-speed downforce curve", () => {
    const rows = balanceVsSpeed(p, 0, 60, 6);
    expect(rows.length).toBe(7);
    expect(rows[6]!.downforceN).toBeGreaterThan(rows[1]!.downforceN);
    expect(rows[6]!.frontN + rows[6]!.rearN).toBeCloseTo(rows[6]!.downforceN, 6);
  });
});
