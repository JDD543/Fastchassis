import { describe, it, expect } from "vitest";
import { PT, ORDER, UPK, LINKS, DLOCK, STRUT, DW, steerAxis, get, type CornerType } from "./geometry.ts";

const TYPES: CornerType[] = ["strut", "dw"];

describe("geometry — structural integrity (CORRECT tier)", () => {
  it("every ORDER key has PT metadata", () => {
    for (const t of TYPES) for (const k of ORDER[t]) expect(PT[k]).toBeDefined();
  });

  it("every LINKS endpoint and UPK member is a real point of that type", () => {
    for (const t of TYPES) {
      const set = STRUT.front && t === "strut" ? STRUT.front : DW.front;
      for (const [a, b] of LINKS[t]) {
        expect(set[a]).toBeDefined();
        expect(set[b]).toBeDefined();
      }
      for (const k of UPK[t]) expect(set[k]).toBeDefined();
    }
  });

  it("donor-lock presets (§12): DW locks the donor upright, strut locks nothing", () => {
    expect(DLOCK.strut).toEqual({});
    expect(DLOCK.dw).toEqual({ WC: 1, spinTip: 1, LBJ: 1, Ro: 1 });
  });

  it("golden default coordinates", () => {
    expect(STRUT.front.LBJ).toEqual([5, -40, 150]);
    expect(DW.front.UBJ).toEqual([0, -110, 490]);
    expect(DW.front.LBJ).toEqual([0, -50, 150]);
    expect(STRUT.rear.Ro).toEqual([-150, -70, 180]);
  });

  it("steerAxis(DW.front) = UBJ − LBJ = [0,-60,340]", () => {
    expect(steerAxis(DW.front, "dw")).toEqual([0, -60, 340]);
  });

  it("get() throws on a missing point", () => {
    expect(() => get(STRUT.front, "UBJ")).toThrow(/missing/);
  });
});
