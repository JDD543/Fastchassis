// core/units — branded scalar unit types + boundary converters.
//
// THE canonical brand scheme (PLAN.md C3). Defined once; everything imports from here.
// Brands are erased at runtime (zero cost). They guard function *boundaries* against the
// highest-consequence bug class in this codebase: silent mm/m, deg/rad, kg/N mixing.
//
// Brands do NOT survive arithmetic (a Mm + Mm is `number`), so re-brand at boundaries and
// keep hot-loop math (vec.ts) on plain `number` triples. `raw()` unwraps at the math edge.

export type Brand<T, B extends string> = T & { readonly __brand: B };

// --- length ---
export type Mm = Brand<number, "mm">;
export type M = Brand<number, "m">;
export type Mm2 = Brand<number, "mm2">;
export type Mm3 = Brand<number, "mm3">;
export type Mm4 = Brand<number, "mm4">;

// --- angle ---
export type Deg = Brand<number, "deg">;
export type Rad = Brand<number, "rad">;

// --- mass / force / stiffness ---
export type Kg = Brand<number, "kg">;
export type N = Brand<number, "N">;
export type Nm = Brand<number, "Nm">;
export type NmPerRad = Brand<number, "Nm/rad">;
export type NmPerDeg = Brand<number, "Nm/deg">;
export type NPerM = Brand<number, "N/m">;
export type NsPerM = Brand<number, "Ns/m">;

// --- misc ---
export type Hz = Brand<number, "Hz">;
export type G = Brand<number, "g">; // acceleration in units of gravity
export type Mps = Brand<number, "m/s">;
export type Frac = Brand<number, "frac">; // 0..1
export type Pct = Brand<number, "pct">; // 0..100
export type KgM2 = Brand<number, "kg.m2">;
export type Pa = Brand<number, "Pa">;

/** Standard gravity (m/s²) — the one place g lives. */
export const GRAVITY = 9.80665;

// --- constructors (assert a unit onto a raw number at a boundary) ---
const brand =
  <T extends number>() =>
  (n: number): T =>
    n as T;

export const mm = brand<Mm>();
export const m = brand<M>();
export const mm2 = brand<Mm2>();
export const mm3 = brand<Mm3>();
export const mm4 = brand<Mm4>();
export const deg = brand<Deg>();
export const rad = brand<Rad>();
export const kg = brand<Kg>();
export const newtons = brand<N>();
export const nm = brand<Nm>();
export const nmPerRad = brand<NmPerRad>();
export const nmPerDeg = brand<NmPerDeg>();
export const nPerM = brand<NPerM>();
export const nsPerM = brand<NsPerM>();
export const hz = brand<Hz>();
export const gAccel = brand<G>();
export const mps = brand<Mps>();
export const frac = brand<Frac>();
export const pct = brand<Pct>();
export const kgM2 = brand<KgM2>();
export const pa = brand<Pa>();

// --- converters ---
export const mmToM = (x: Mm): M => (x / 1000) as unknown as M;
export const mToMm = (x: M): Mm => (x * 1000) as unknown as Mm;
export const degToRad = (x: Deg): Rad => ((x * Math.PI) / 180) as unknown as Rad;
export const radToDeg = (x: Rad): Deg => ((x * 180) / Math.PI) as unknown as Deg;
export const nmPerRadToDeg = (x: NmPerRad): NmPerDeg =>
  ((x * Math.PI) / 180) as unknown as NmPerDeg;

/** The ONLY kg→N bridge: weight = mass · g. */
export const weight = (mass: Kg): N => (mass * GRAVITY) as unknown as N;

/** Unwrap a branded scalar to a plain number at the math boundary. */
export const raw = <T extends number>(x: T): number => x as number;
