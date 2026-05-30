// core/frame/section — tube section properties + material library (§15/§16).
//
// HIGH-SEVERITY FIX (design review): the torsion constant J in GJ/L must be the ST-VENANT
// constant — J = 2I (exact) for round, J_eff = 4·A_m²·t/perimeter (Bredt) for closed square/rect —
// NEVER the polar moment I_p = Iy+Iz for non-circular sections, which over-estimates square
// torsional stiffness and biases K_T high. SI throughout (m, m², m⁴, Pa).

export type MaterialId = "T45" | "DOM" | "4130" | "mild";
export interface Material {
  id: MaterialId;
  E_Pa: number;
  G_Pa: number;
  yield_Pa: number;
  rho_kgm3: number;
}
export const MATERIALS: Record<MaterialId, Material> = {
  // E ~205 GPa steel; G ≈ E/2.6; yields are nominal.
  T45: { id: "T45", E_Pa: 205e9, G_Pa: 80e9, yield_Pa: 620e6, rho_kgm3: 7850 },
  DOM: { id: "DOM", E_Pa: 205e9, G_Pa: 80e9, yield_Pa: 360e6, rho_kgm3: 7850 },
  "4130": { id: "4130", E_Pa: 205e9, G_Pa: 80e9, yield_Pa: 585e6, rho_kgm3: 7850 },
  mild: { id: "mild", E_Pa: 200e9, G_Pa: 77e9, yield_Pa: 250e6, rho_kgm3: 7850 },
};

export interface SectionProps {
  A_m2: number;
  Iy_m4: number; // bending about local y
  Iz_m4: number; // bending about local z
  J_m4: number; // St-Venant torsion constant
  Zmin_m3: number; // min section modulus (for stress)
  warningWarping: boolean; // true for closed non-circular (Bredt ignores warping restraint)
}

/** Round tube: A=(π/4)(D²−d²), I=(π/64)(D⁴−d⁴), J=2I (exact polar identity for axisymmetric). */
export function roundSection(OD_m: number, wall_m: number): SectionProps {
  const D = OD_m;
  const d = OD_m - 2 * wall_m;
  const A = (Math.PI / 4) * (D * D - d * d);
  const I = (Math.PI / 64) * (D ** 4 - d ** 4);
  const J = 2 * I;
  return { A_m2: A, Iy_m4: I, Iz_m4: I, J_m4: J, Zmin_m3: I / (D / 2), warningWarping: false };
}

/**
 * Hollow rectangle B×H, uniform wall t. I about each axis from the parallel hollow; torsion is the
 * Bredt thin-wall closed constant J = 4·A_m²·t / perimeter (mid-wall) — NOT the polar moment.
 */
export function rectSection(B_m: number, H_m: number, wall_m: number): SectionProps {
  const b = B_m - 2 * wall_m;
  const h = H_m - 2 * wall_m;
  const A = B_m * H_m - b * h;
  const Iz = (B_m * H_m ** 3 - b * h ** 3) / 12; // about z (bending in the H direction)
  const Iy = (H_m * B_m ** 3 - h * b ** 3) / 12; // about y
  const Am = (B_m - wall_m) * (H_m - wall_m); // mid-wall enclosed area
  const perim = 2 * ((B_m - wall_m) + (H_m - wall_m)); // mid-wall perimeter
  const J = (4 * Am * Am * wall_m) / perim; // Bredt St-Venant constant
  const cMax = Math.max(B_m, H_m) / 2;
  return { A_m2: A, Iy_m4: Iy, Iz_m4: Iz, J_m4: J, Zmin_m3: Math.min(Iy, Iz) / cMax, warningWarping: true };
}

/** Polar second moment (for the regression test that J_Bredt ≠ I_p for non-circular sections). */
export const polarMoment = (s: SectionProps): number => s.Iy_m4 + s.Iz_m4;
