/**
 * Independent reference mathematics for the Phase 3 validation tests.
 *
 * Nothing here imports from src/: every matrix is built from elementary rotations and translations,
 * so a defect in src/kinematics/Transformation.ts cannot be reproduced by the reference.
 * Conventions (stated in the brief and in src/kinematics/DHParameters.ts):
 *   standard DH  ^{i-1}T_i = Rz(θ_i) Tz(d_i) Tx(a_i) Rx(α_i),  θ_i = q_i + offset_i   (Spong, Hutchinson & Vidyasagar;
 *   Siciliano et al.: DH convention). Craig's modified DH is ^{i-1}T_i = Rx(α_{i-1}) Tx(a_{i-1}) Rz(θ_i) Tz(d_i)
 *   (Craig, link-frame convention) and is used here only to show that the implementation is NOT the modified form.
 */
export type M = number[][];

export function mm(A: M, B: M): M {
  return A.map((row) => B[0].map((_, j) => row.reduce((s, v, k) => s + v * B[k][j], 0)));
}
export const tr = (A: M): M => A[0].map((_, j) => A.map((row) => row[j]));
export const eye = (n: number): M => Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? 1 : 0)));

export const RX = (t: number): M => [[1, 0, 0, 0], [0, Math.cos(t), -Math.sin(t), 0], [0, Math.sin(t), Math.cos(t), 0], [0, 0, 0, 1]];
export const RY = (t: number): M => [[Math.cos(t), 0, Math.sin(t), 0], [0, 1, 0, 0], [-Math.sin(t), 0, Math.cos(t), 0], [0, 0, 0, 1]];
export const RZ = (t: number): M => [[Math.cos(t), -Math.sin(t), 0, 0], [Math.sin(t), Math.cos(t), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
export const TX = (x: number): M => [[1, 0, 0, x], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
export const TZ = (z: number): M => [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, z], [0, 0, 0, 1]];

export interface Row { thetaOffset: number; d: number; a: number; alpha: number }

export const dhStandard = (r: Row, q: number): M => [RZ(q + r.thetaOffset), TZ(r.d), TX(r.a), RX(r.alpha)].reduce(mm);
export const dhModified = (prev: Row, r: Row, q: number): M => [RX(prev.alpha), TX(prev.a), RZ(q + r.thetaOffset), TZ(r.d)].reduce(mm);

/** ^0T_i for i = 0..n by explicit products of elementary transforms. */
export function framesRef(dh: readonly Row[], q: readonly number[]): M[] {
  const frames: M[] = [eye(4)];
  dh.forEach((r, i) => frames.push(mm(frames[i], dhStandard(r, q[i]))));
  return frames;
}

export const pos = (T: M): number[] => [T[0][3], T[1][3], T[2][3]];
export const rot = (T: M): M => T.slice(0, 3).map((row) => row.slice(0, 3));
export const col = (T: M, c: number): number[] => [T[0][c], T[1][c], T[2][c]];
export const sub = (a: number[], b: number[]) => a.map((v, i) => v - b[i]);
export const norm = (a: number[]) => Math.hypot(...a);
export const cross = (a: number[], b: number[]) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const maxAbs = (A: M, B: M) => Math.max(...A.flatMap((row, i) => row.map((v, j) => Math.abs(v - B[i][j]))));

/** Rotation angle of R ∈ SO(3), robust at 0 and π: atan2(‖vee(R − Rᵀ)‖/2·2, tr R − 1). */
export function rotationAngle(R: M): number {
  const s = Math.hypot(R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]) / 2;
  const c = (R[0][0] + R[1][1] + R[2][2] - 1) / 2;
  return Math.atan2(s, c);
}

/** Rodrigues' formula: R = I + sinθ K + (1 − cosθ) K², K = skew(axis) (Siciliano et al., angle–axis representation). */
export function rodrigues(w: number[]): M {
  const t = norm(w);
  if (t === 0) return eye(3);
  const [x, y, z] = w.map((v) => v / t);
  const K = [[0, -z, y], [z, 0, -x], [-y, x, 0]];
  const K2 = mm(K, K);
  return eye(3).map((row, i) => row.map((v, j) => v + Math.sin(t) * K[i][j] + (1 - Math.cos(t)) * K2[i][j]));
}

/**
 * Pose error between target and achieved: T_err = T_target⁻¹ · T_achieved (brief §6). Returns the
 * translation norm (m) and rotation angle (rad); both are frame-invariant metrics.
 */
export function poseError(Ttarget: M, Tachieved: M): { position: number; angle: number } {
  const Rt = rot(Ttarget);
  const inv = [...tr(Rt).map((row, i) => [...row, -row.reduce((s, v, k) => s + v * Ttarget[k][3], 0)]), [0, 0, 0, 1]];
  const E = mm(inv, Tachieved);
  return { position: norm(pos(E)), angle: rotationAngle(rot(E)) };
}

/**
 * Hand-derived wrist-centre position for this robot family (a1, d1, a2, d4; α1 = 90°, α3 = 90°,
 * a3 = d3 = d2 = 0, offset2 = 90°). With θ2 = q2 + 90°, φ = θ2 + θ3, radial r̂ = (cos q1, sin q1, 0):
 *   o1 = a1 r̂ + d1 ẑ,  o2 = o1 + a2 (cos θ2 r̂ + sin θ2 ẑ),  z3 = sin φ r̂ − cos φ ẑ,  o4 = o2 + d4 z3.
 * Derived from x1 = r̂, y1 = ẑ (α1 = 90°) and z3 = R1 Rz(φ) Rx(90°) ẑ. It does not use matrix chains.
 */
export function wristCentreClosedForm(p: { a1: number; d1: number; a2: number; d4: number; off2: number; off3: number }, q: readonly number[]): number[] {
  const r = [Math.cos(q[0]), Math.sin(q[0]), 0];
  const up = [0, 0, 1];
  const t2 = q[1] + p.off2, phi = t2 + q[2] + p.off3;
  const comb = (u: number, v: number) => r.map((ri, k) => u * ri + v * up[k]);
  const o1 = comb(p.a1, p.d1);
  const o2 = o1.map((v, k) => v + p.a2 * comb(Math.cos(t2), Math.sin(t2))[k]);
  return o2.map((v, k) => v + p.d4 * comb(Math.sin(phi), -Math.cos(phi))[k]);
}

/** Deterministic PRNG (Park–Miller style LCG; independent of src/math). */
export function lcg(seed: number): () => number {
  let s = seed % 2147483647;
  if (s <= 0) s += 2147483646;
  return () => (s = (s * 16807) % 2147483647) / 2147483647;
}
