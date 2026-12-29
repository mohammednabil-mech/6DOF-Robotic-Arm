import { Mat3 } from './Transformation';

export type Quaternion = [number, number, number, number];

function assertQuaternion(q: readonly number[]): void {
  if (q.length !== 4 || q.some((value) => !Number.isFinite(value))) {
    throw new RangeError('Quaternion must contain four finite values.');
  }
}

function assertRotation(R: readonly (readonly number[])[]): void {
  if (R.length !== 3 || R.some((row) => row.length !== 3 || row.some((value) => !Number.isFinite(value)))) {
    throw new RangeError('Rotation matrix must be finite and 3×3.');
  }
}

export function normalizeQuaternion(q: readonly number[]): Quaternion {
  assertQuaternion(q);
  const magnitude = Math.hypot(...q);
  if (magnitude <= Number.EPSILON) throw new RangeError('A zero quaternion has no rotation.');
  return [q[0] / magnitude, q[1] / magnitude, q[2] / magnitude, q[3] / magnitude];
}

export function quaternionDot(a: readonly number[], b: readonly number[]): number {
  assertQuaternion(a);
  assertQuaternion(b);
  return a.reduce((sum, value, index) => sum + value * b[index], 0);
}

/** Negating both quaternion signs preserves the rotation and selects the shorter interpolation arc. */
export function shortestPathQuaternion(from: readonly number[], to: readonly number[]): [Quaternion, Quaternion] {
  const a = normalizeQuaternion(from);
  const b = normalizeQuaternion(to);
  return quaternionDot(a, b) < 0
    ? [a, [-b[0], -b[1], -b[2], -b[3]]]
    : [a, b];
}

export function rotationMatrixToQuaternion(R: readonly (readonly number[])[]): Quaternion {
  assertRotation(R);
  const trace = R[0][0] + R[1][1] + R[2][2];
  let x: number, y: number, z: number, w: number;
  if (trace > 0) {
    const s = 2 * Math.sqrt(trace + 1);
    w = s / 4;
    x = (R[2][1] - R[1][2]) / s;
    y = (R[0][2] - R[2][0]) / s;
    z = (R[1][0] - R[0][1]) / s;
  } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
    const s = 2 * Math.sqrt(Math.max(0, 1 + R[0][0] - R[1][1] - R[2][2]));
    x = s / 4;
    y = (R[0][1] + R[1][0]) / s;
    z = (R[0][2] + R[2][0]) / s;
    w = (R[2][1] - R[1][2]) / s;
  } else if (R[1][1] > R[2][2]) {
    const s = 2 * Math.sqrt(Math.max(0, 1 + R[1][1] - R[0][0] - R[2][2]));
    x = (R[0][1] + R[1][0]) / s;
    y = s / 4;
    z = (R[1][2] + R[2][1]) / s;
    w = (R[0][2] - R[2][0]) / s;
  } else {
    const s = 2 * Math.sqrt(Math.max(0, 1 + R[2][2] - R[0][0] - R[1][1]));
    x = (R[0][2] + R[2][0]) / s;
    y = (R[1][2] + R[2][1]) / s;
    z = s / 4;
    w = (R[1][0] - R[0][1]) / s;
  }
  if (![x, y, z, w].every(Number.isFinite)) throw new RangeError('Rotation matrix does not define a finite rotation.');
  return normalizeQuaternion([x, y, z, w]);
}

export function quaternionToRotationMatrix(q: readonly number[]): Mat3 {
  const [x, y, z, w] = normalizeQuaternion(q);
  const xx = x * x, yy = y * y, zz = z * z;
  const xy = x * y, xz = x * z, yz = y * z;
  const wx = w * x, wy = w * y, wz = w * z;
  return [
    [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
    [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
    [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
  ];
}

/** Spherical interpolation with normalized inputs and the shortest quaternion path. */
export function slerp(from: readonly number[], to: readonly number[], amount: number): Quaternion {
  if (!Number.isFinite(amount)) throw new RangeError('Interpolation amount must be finite.');
  const [a, b] = shortestPathQuaternion(from, to);
  const t = Math.max(0, Math.min(1, amount));
  const cosine = Math.max(-1, Math.min(1, quaternionDot(a, b)));
  if (cosine > 0.9995) {
    return normalizeQuaternion(a.map((value, index) => value + t * (b[index] - value)));
  }
  const angle = Math.acos(cosine);
  const sine = Math.sin(angle);
  const scaleA = Math.sin((1 - t) * angle) / sine;
  const scaleB = Math.sin(t * angle) / sine;
  return normalizeQuaternion(a.map((value, index) => scaleA * value + scaleB * b[index]));
}
