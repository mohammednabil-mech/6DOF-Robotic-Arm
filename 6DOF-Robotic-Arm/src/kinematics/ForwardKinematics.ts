import { DHRow, dhMatrix } from './DHParameters';
import { Mat4, RPY, Vec3, cross3, column, identity4, mul4, position, rotationOf, rotationToRPY, sub3 } from './Transformation';

export interface FKResult {
  /** A_i = ^{i-1}T_i for i = 1..n (index 0 holds A_1). */
  linkTransforms: Mat4[];
  /** ^0T_i for i = 0..n (index 0 = identity, index n = end-effector). */
  frames: Mat4[];
  endEffector: Mat4;
  position: Vec3;
  rpy: RPY;
}

export function forwardKinematics(dh: readonly DHRow[], q: readonly number[]): FKResult {
  const n = dh.length;
  const frames: Mat4[] = [identity4()];
  const linkTransforms: Mat4[] = [];
  for (let i = 0; i < n; i++) {
    const A = dhMatrix(dh[i], q[i]);
    linkTransforms.push(A);
    frames.push(mul4(frames[i], A));
  }
  const T = frames[n];
  return { linkTransforms, frames, endEffector: T, position: position(T), rpy: rotationToRPY(rotationOf(T)) };
}

/**
 * Geometric Jacobian (6×n) for revolute joints, expressed in the base frame:
 *   rows 0–2: linear velocity   J_v,i = z_{i-1} × (p_e − p_{i-1})
 *   rows 3–5: angular velocity  J_w,i = z_{i-1}
 */
export function geometricJacobian(fk: FKResult): number[][] {
  const n = fk.frames.length - 1;
  const pe = fk.position;
  const J: number[][] = Array.from({ length: 6 }, () => new Array<number>(n).fill(0));
  for (let i = 0; i < n; i++) {
    const z = column(fk.frames[i], 2);
    const o = position(fk.frames[i]);
    const v = cross3(z, sub3(pe, o));
    for (let r = 0; r < 3; r++) {
      J[r][i] = v[r];
      J[r + 3][i] = z[r];
    }
  }
  return J;
}
