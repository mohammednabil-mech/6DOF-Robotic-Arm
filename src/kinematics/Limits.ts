/** Joint-limit helpers. Limits are in radians. */
export interface JointLimit { min: number; max: number }

export const clampAngle = (v: number, l: JointLimit): number => Math.min(l.max, Math.max(l.min, v));

export const clampAngles = (q: readonly number[], limits: readonly JointLimit[]): number[] =>
  q.map((v, i) => clampAngle(v, limits[i]));

/** Indices of joints that are outside their limits by more than tol. */
export const violations = (q: readonly number[], limits: readonly JointLimit[], tol = 1e-9): number[] =>
  q.flatMap((v, i) => (v < limits[i].min - tol || v > limits[i].max + tol ? [i] : []));

/** Indices of joints sitting on (within tol of) a limit. */
export const atLimit = (q: readonly number[], limits: readonly JointLimit[], tol = 1e-6): number[] =>
  q.flatMap((v, i) => (Math.abs(v - limits[i].min) <= tol || Math.abs(v - limits[i].max) <= tol ? [i] : []));

export const centerOf = (limits: readonly JointLimit[]): number[] => limits.map((l) => (l.min + l.max) / 2);
