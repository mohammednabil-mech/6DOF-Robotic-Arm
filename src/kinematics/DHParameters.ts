import { Mat4, dhTransform } from './Transformation';

/**
 * Standard (distal) Denavit–Hartenberg convention — used everywhere in this project.
 *
 *   ^{i-1}T_i = Rz(θ_i) · Tz(d_i) · Tx(a_i) · Rx(α_i)
 *
 *   | cosθ  −sinθ·cosα   sinθ·sinα   a·cosθ |
 *   | sinθ   cosθ·cosα  −cosθ·sinα   a·sinθ |
 *   |  0        sinα         cosα        d   |
 *   |  0         0            0          1   |
 *
 * Joint i rotates about z_{i-1}. θ_i = q_i + thetaOffset_i  (q_i = joint variable).
 * Frame 0 is the base frame, frame 6 is the tool (TCP) frame.
 * The modified (proximal / Craig) convention is NOT used or mixed in.
 */
export interface DHRow {
  name: string;
  /** Constant added to the joint variable: θ = q + thetaOffset (rad). */
  thetaOffset: number;
  /** Link offset along z_{i-1} (m). */
  d: number;
  /** Link length along x_i (m). */
  a: number;
  /** Link twist about x_i (rad). */
  alpha: number;
}

export type DHField = 'thetaOffset' | 'd' | 'a' | 'alpha';

export const DH_CONVENTION_TEXT =
  'Standard (distal) Denavit–Hartenberg: ^{i−1}T_i = Rz(θ_i) Tz(d_i) Tx(a_i) Rx(α_i), with θ_i = q_i + offset_i. Joint i rotates about z_{i−1}.';

export const DH_MATRIX_FORMULA = [
  '⎡ cos θᵢ   −sin θᵢ cos αᵢ   sin θᵢ sin αᵢ   aᵢ cos θᵢ ⎤',
  '⎢ sin θᵢ    cos θᵢ cos αᵢ  −cos θᵢ sin αᵢ   aᵢ sin θᵢ ⎥',
  '⎢   0            sin αᵢ          cos αᵢ          dᵢ       ⎥',
  '⎣   0              0               0             1       ⎦',
].join('\n');

export function dhMatrix(row: DHRow, q: number): Mat4 {
  return dhTransform(q + row.thetaOffset, row.d, row.a, row.alpha);
}

export const cloneDH = (dh: readonly DHRow[]): DHRow[] => dh.map((r) => ({ ...r }));

/** Returns a list of human-readable problems (empty = valid). */
export function validateDH(dh: readonly DHRow[]): string[] {
  const problems: string[] = [];
  if (dh.length !== 6) problems.push(`Expected 6 DH rows, found ${dh.length}.`);
  dh.forEach((r, i) => {
    for (const f of ['thetaOffset', 'd', 'a', 'alpha'] as const) {
      if (!Number.isFinite(r[f])) problems.push(`Joint ${i + 1}: ${f} is not a finite number.`);
    }
  });
  return problems;
}
