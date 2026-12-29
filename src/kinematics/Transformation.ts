/**
 * Vector / rotation / homogeneous-transform utilities.
 * Matrices are row-major number[][]. Angles are radians unless stated.
 * RPY convention: R = Rz(yaw) · Ry(pitch) · Rx(roll)  (fixed-axis X-Y-Z, a.k.a. ZYX Euler).
 */
export type Vec3 = [number, number, number];
export type Mat3 = number[][];
export type Mat4 = number[][];
export interface RPY { roll: number; pitch: number; yaw: number }

export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;
export const toRad = (deg: number): number => deg * DEG2RAD;
export const toDeg = (rad: number): number => rad * RAD2DEG;

export const identity3 = (): Mat3 => [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
export const identity4 = (): Mat4 => [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];

export const add3 = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub3 = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale3 = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot3 = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross3 = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const norm3 = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);

export function mul4(a: Mat4, b: Mat4): Mat4 {
  const r: Mat4 = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]];
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j < 4; j++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += a[i][k] * b[k][j];
      r[i][j] = s;
    }
  }
  return r;
}

export function mul3(a: Mat3, b: Mat3): Mat3 {
  const r: Mat3 = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      let s = 0;
      for (let k = 0; k < 3; k++) s += a[i][k] * b[k][j];
      r[i][j] = s;
    }
  }
  return r;
}

export const transpose3 = (a: Mat3): Mat3 => [
  [a[0][0], a[1][0], a[2][0]],
  [a[0][1], a[1][1], a[2][1]],
  [a[0][2], a[1][2], a[2][2]],
];

export function rotX(a: number): Mat4 {
  const c = Math.cos(a), s = Math.sin(a);
  return [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]];
}
export function rotY(a: number): Mat4 {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]];
}
export function rotZ(a: number): Mat4 {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
}
export function translate(x: number, y: number, z: number): Mat4 {
  return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]];
}

/**
 * Standard (distal) Denavit–Hartenberg link transform:
 *   A = Rz(θ) · Tz(d) · Tx(a) · Rx(α)
 * written out in closed form.
 */
export function dhTransform(theta: number, d: number, a: number, alpha: number): Mat4 {
  const ct = Math.cos(theta), st = Math.sin(theta);
  const ca = Math.cos(alpha), sa = Math.sin(alpha);
  return [
    [ct, -st * ca, st * sa, a * ct],
    [st, ct * ca, -ct * sa, a * st],
    [0, sa, ca, d],
    [0, 0, 0, 1],
  ];
}

export const position = (T: Mat4): Vec3 => [T[0][3], T[1][3], T[2][3]];
export const rotationOf = (T: Mat4): Mat3 => [
  [T[0][0], T[0][1], T[0][2]],
  [T[1][0], T[1][1], T[1][2]],
  [T[2][0], T[2][1], T[2][2]],
];
export const column = (T: Mat4, c: number): Vec3 => [T[0][c], T[1][c], T[2][c]];

export function rpyToRotation(rpy: RPY): Mat3 {
  const cr = Math.cos(rpy.roll), sr = Math.sin(rpy.roll);
  const cp = Math.cos(rpy.pitch), sp = Math.sin(rpy.pitch);
  const cy = Math.cos(rpy.yaw), sy = Math.sin(rpy.yaw);
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

/**
 * Inverse of rpyToRotation (fixed-axis X-Y-Z / ZYX Euler angles as presented in Craig, Introduction to Robotics, spatial-descriptions chapter).
 * yaw = atan2(r10, r00); then, from Rz(−yaw)·R = Ry(pitch)·Rx(roll),
 *   pitch = atan2(−r20, cos(yaw)·r00 + sin(yaw)·r10),
 *   roll  = atan2(sin(yaw)·r02 − cos(yaw)·r12, cos(yaw)·r11 − sin(yaw)·r01).
 * Pitch uses atan2 (not asin), and roll is taken relative to the computed yaw, so R is reproduced to
 * round-off at every pitch, including near ±90°. At exact gimbal lock (r00 = r10 = 0) yaw = 0.
 */
export function rotationToRPY(R: Mat3): RPY {
  const yaw = R[1][0] === 0 && R[0][0] === 0 ? 0 : Math.atan2(R[1][0], R[0][0]);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  return {
    roll: Math.atan2(sy * R[0][2] - cy * R[1][2], cy * R[1][1] - sy * R[0][1]),
    pitch: Math.atan2(-R[2][0], cy * R[0][0] + sy * R[1][0]),
    yaw,
  };
}

export function poseToMatrix(p: Vec3, rpy: RPY): Mat4 {
  const R = rpyToRotation(rpy);
  return [
    [R[0][0], R[0][1], R[0][2], p[0]],
    [R[1][0], R[1][1], R[1][2], p[1]],
    [R[2][0], R[2][1], R[2][2], p[2]],
    [0, 0, 0, 1],
  ];
}

/** Inverse of a rigid transform [R p; 0 1]. */
export function invertRigid(T: Mat4): Mat4 {
  const R = rotationOf(T);
  const Rt = transpose3(R);
  const p = position(T);
  const tp: Vec3 = [
    -(Rt[0][0] * p[0] + Rt[0][1] * p[1] + Rt[0][2] * p[2]),
    -(Rt[1][0] * p[0] + Rt[1][1] * p[1] + Rt[1][2] * p[2]),
    -(Rt[2][0] * p[0] + Rt[2][1] * p[1] + Rt[2][2] * p[2]),
  ];
  return [
    [Rt[0][0], Rt[0][1], Rt[0][2], tp[0]],
    [Rt[1][0], Rt[1][1], Rt[1][2], tp[1]],
    [Rt[2][0], Rt[2][1], Rt[2][2], tp[2]],
    [0, 0, 0, 1],
  ];
}

/**
 * Rotation vector (axis · angle, angle in [0, π]) of a rotation matrix (log map of SO(3)).
 * The angle is always atan2(sin θ, cos θ) with sin θ = ‖vee(R − Rᵀ)‖/2, which is accurate over [0, π].
 * Near θ = π the skew part vanishes, so the axis comes from the symmetric part
 * (R + Rᵀ)/2 = cos θ·I + (1 − cos θ)·n nᵀ, with its sign taken from the skew part when that is nonzero.
 */
export function rotationVectorFromMatrix(R: Mat3): Vec3 {
  const s: Vec3 = [(R[2][1] - R[1][2]) / 2, (R[0][2] - R[2][0]) / 2, (R[1][0] - R[0][1]) / 2];
  const sinT = norm3(s);
  const cosT = (R[0][0] + R[1][1] + R[2][2] - 1) / 2;
  const theta = Math.atan2(sinT, cosT);
  if (cosT >= 0 || sinT > 1e-3) {
    // sin θ/θ is well conditioned here (θ ≤ π/2, or sin θ > 1e-3).
    return sinT === 0 ? [0, 0, 0] : scale3(s, theta / sinT);
  }
  const d = [R[0][0], R[1][1], R[2][2]];
  const k = d.indexOf(Math.max(...d));
  const oneMinusCos = 1 - cosT;
  const nk = Math.sqrt(Math.max(0, (R[k][k] - cosT) / oneMinusCos));
  const n: Vec3 = [0, 0, 0];
  n[k] = nk;
  for (let i = 0; i < 3; i++) if (i !== k) n[i] = (R[i][k] + R[k][i]) / (2 * oneMinusCos * nk);
  const len = norm3(n) || 1;
  const sign = dot3(n, s) < 0 ? -1 : 1;
  return scale3(n, (sign * theta) / len);
}

/** Orientation error as a rotation vector in the world frame: Rtarget = exp(e^) · Rcurrent. */
export function rotationError(Rtarget: Mat3, Rcurrent: Mat3): Vec3 {
  return rotationVectorFromMatrix(mul3(Rtarget, transpose3(Rcurrent)));
}

/** Wrap an angle to [−π, π) (π maps to −π). */
export function wrapPi(a: number): number {
  const t = ((a + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
  return t - Math.PI;
}
