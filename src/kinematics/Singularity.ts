import { determinant, jacobiEigenSymmetric, mulberry32 } from '../math/LinearAlgebra';
import { DHRow } from './DHParameters';
import { FKResult, forwardKinematics, geometricJacobian } from './ForwardKinematics';
import { JointLimit } from './Limits';
import { Vec3, column, norm3, position, sub3 } from './Transformation';
import { SingularitySettings, SingularityThresholds, DEFAULT_SINGULARITY_SETTINGS } from './SingularitySettings';
import { maxReach } from './InverseKinematics';

export type SingularityLevel = 'ok' | 'warning' | 'near' | 'singular';
export type SingularityType = 'wrist' | 'elbow-extended' | 'elbow-folded' | 'shoulder' | 'generic';
export type JacobianPart = 'linear' | 'angular';

export interface SingularityAnalysis {
  J: number[][];
  Jv: number[][];
  Jw: number[][];
  linearSingularValues: number[];
  angularSingularValues: number[];
  fullSingularValues: number[];
  manipulability: number;
  isotropy: number;
  conditionNumber: number;
  muFull: number;
  determinant: number;
  level: SingularityLevel;
  isSphericalWrist: boolean;
  wristAngle: number | null;
  elbowAngle: number | null;
  shoulderDistance: number | null;
  types: SingularityType[];
  weakestJointVector: number[];
  dominantJoints: number[];
}

export interface VelocityEllipsoid {
  center: Vec3;
  /** Three orthonormal directions in base coordinates. */
  axes: Vec3[];
  /** Singular values in descending order. */
  radii: number[];
}

export interface PathAnalysis {
  minMu: number;
  indexOfMin: number;
  /** Bin counts across muFull in [0, 1], low to high. */
  histogram: number[];
}

export interface DemoPose {
  id: 'wrist' | 'elbow-extended' | 'elbow-folded' | 'shoulder';
  label: string;
  type: SingularityType;
  q: number[];
  achievable: boolean;
  withinLimits: boolean;
  residual: number;
  reason: string | null;
}

interface GeometryMeasures {
  wristAngle: number;
  elbowAngle: number | null;
  shoulderDistance: number;
}

const TWO_PI = 2 * Math.PI;
const DEFAULT_STRUCTURE_SAMPLES = 8;
const DEMO_ANGLE_SAMPLES = 720;
const DEMO_SHOULDER_GRID = 120;
const DEMO_SHOULDER_REFINEMENTS = 48;

function dot(a: readonly number[], b: readonly number[]): number {
  return a.reduce((sum, value, i) => sum + value * b[i], 0);
}

function multiplyTranspose(A: readonly (readonly number[])[]): number[][] {
  const rows = A.length, columns = A[0]?.length ?? 0;
  return Array.from({ length: columns }, (_, r) =>
    Array.from({ length: columns }, (_, c) =>
      A.reduce((sum, row) => sum + row[r] * row[c], 0)));
}

function multiply(A: readonly (readonly number[])[], B: readonly (readonly number[])[]): number[][] {
  return A.map((row) => B[0].map((_, c) => row.reduce((sum, value, k) => sum + value * B[k][c], 0)));
}

function gramRows(matrix: readonly (readonly number[])[]): number[][] {
  return multiply(matrix, matrix[0].map((_, c) => matrix.map((row) => row[c])));
}

function singularValues(matrix: readonly (readonly number[])[]): number[] {
  return jacobiEigenSymmetric(gramRows(matrix)).values.map((value) => Math.sqrt(Math.max(0, value)));
}

function angleBetween(a: Vec3, b: Vec3): number | null {
  const denominator = norm3(a) * norm3(b);
  if (denominator <= Number.EPSILON) return null;
  return Math.acos(Math.max(-1, Math.min(1, dot(a, b) / denominator)));
}

function lineDistance(point: Vec3, origin: Vec3, direction: Vec3): number {
  const offset = sub3(point, origin);
  const projection = dot(offset, direction);
  return norm3([offset[0] - projection * direction[0], offset[1] - projection * direction[1], offset[2] - projection * direction[2]]);
}

function geometryMeasures(fk: FKResult): GeometryMeasures | null {
  if (fk.frames.length < 6) return null;
  const z3 = column(fk.frames[3], 2);
  const z5 = column(fk.frames[5], 2);
  const wristDot = Math.max(-1, Math.min(1, dot(z3, z5)));
  const wristAngle = Math.acos(wristDot);
  const o1 = position(fk.frames[1]);
  const o2 = position(fk.frames[2]);
  const o4 = position(fk.frames[4]);
  const elbowAngle = angleBetween(sub3(o1, o2), sub3(o4, o2));
  return {
    wristAngle,
    elbowAngle,
    shoulderDistance: Math.hypot(o4[0], o4[1]),
  };
}

function isStructureAt(dh: readonly DHRow[], q: readonly number[], tolerance: number): boolean {
  const fk = forwardKinematics(dh, q);
  if (fk.frames.length !== 7) return false;
  const o2 = position(fk.frames[2]), o3 = position(fk.frames[3]);
  const o4 = position(fk.frames[4]), o5 = position(fk.frames[5]);
  const z3 = column(fk.frames[3], 2);
  const scale = Math.max(1, maxReach(dh));
  return norm3(sub3(o2, o3)) <= tolerance * scale &&
    norm3(sub3(o4, o5)) <= tolerance * scale &&
    lineDistance(o4, o3, z3) <= tolerance * scale;
}

/** Numerically checks the elbow/spherical-wrist frame-origin and axis conditions over varied poses. */
export function isSphericalWrist(dh: readonly DHRow[], tolerance = DEFAULT_SINGULARITY_SETTINGS.structureTolerance): boolean {
  if (dh.length !== 6 || !Number.isFinite(tolerance) || tolerance <= 0) return false;
  const random = mulberry32(0x51a9);
  for (let sample = 0; sample < DEFAULT_STRUCTURE_SAMPLES; sample++) {
    const q = dh.map(() => (random() * 2 - 1) * Math.PI);
    if (!isStructureAt(dh, q, tolerance)) return false;
  }
  return true;
}

function mergeSettings(settings?: SingularitySettings): SingularitySettings {
  if (!settings) return DEFAULT_SINGULARITY_SETTINGS;
  return settings;
}

function validateThresholds(thresholds: SingularityThresholds): void {
  const ordered = (singular: number, near: number, warning: number) =>
    Number.isFinite(singular) && Number.isFinite(near) && Number.isFinite(warning) &&
    singular > 0 && singular <= near && near <= warning;
  if (!ordered(thresholds.singularMuFull, thresholds.nearMuFull, thresholds.warningMuFull) ||
      !ordered(thresholds.singularWristAngle, thresholds.nearWristAngle, thresholds.warningWristAngle) ||
      !ordered(thresholds.singularElbowAngle, thresholds.nearElbowAngle, thresholds.warningElbowAngle) ||
      !ordered(thresholds.singularShoulderDistance, thresholds.nearShoulderDistance, thresholds.warningShoulderDistance)) {
    throw new RangeError('Singularity thresholds must be positive and ordered singular ≤ near ≤ warning.');
  }
}

function levelFor(value: number, singular: number, near: number, warning: number): SingularityLevel {
  if (value <= singular) return 'singular';
  if (value <= near) return 'near';
  if (value <= warning) return 'warning';
  return 'ok';
}

function severity(level: SingularityLevel): number {
  return level === 'singular' ? 3 : level === 'near' ? 2 : level === 'warning' ? 1 : 0;
}

function worseLevel(a: SingularityLevel, b: SingularityLevel): SingularityLevel {
  return severity(a) >= severity(b) ? a : b;
}

function columnVector(A: readonly (readonly number[])[], columnIndex: number): number[] {
  return A.map((row) => row[columnIndex]);
}

function normalizeDominant(vector: readonly number[]): number[] {
  const max = Math.max(...vector.map(Math.abs), 0);
  if (max === 0) return [];
  return vector.flatMap((value, i) => Math.abs(value) >= max * 0.35 ? [i] : []);
}

/** Computes separate linear/angular metrics and a dimensionless scaled full-Jacobian index. */
export function analyzeSingularity(
  dh: readonly DHRow[],
  q: readonly number[],
  configured?: SingularitySettings,
): SingularityAnalysis {
  const settings = mergeSettings(configured);
  validateThresholds(settings.thresholds);
  if (dh.length !== 6 || q.length !== 6 || q.some((value) => !Number.isFinite(value))) {
    throw new RangeError('Singularity analysis requires six finite joint angles and six DH rows.');
  }
  const characteristicLength = settings.characteristicLength ?? maxReach(dh) / 2;
  if (!Number.isFinite(characteristicLength) || characteristicLength <= 0) {
    throw new RangeError('Singularity characteristic length must be positive and finite.');
  }

  const fk = forwardKinematics(dh, q);
  const J = geometricJacobian(fk);
  const Jv = J.slice(0, 3).map((row) => [...row]);
  const Jw = J.slice(3).map((row) => [...row]);
  const linearValues = singularValues(Jv);
  const angularValues = singularValues(Jw);
  const scaledJ = J.map((row, i) => i < 3 ? row.map((value) => value / characteristicLength) : [...row]);
  const full = singularValues(scaledJ);
  const linearMax = linearValues[0] ?? 0, linearMin = linearValues[linearValues.length - 1] ?? 0;
  const fullMax = full[0] ?? 0, fullMin = full[full.length - 1] ?? 0;
  const JtJ = multiplyTranspose(scaledJ);
  const weakestEigen = jacobiEigenSymmetric(JtJ);
  const weakestJointVector = columnVector(weakestEigen.vectors, weakestEigen.vectors.length - 1);
  const determinantValue = Math.abs(determinant(J));
  const spherical = isSphericalWrist(dh, settings.structureTolerance);
  const measures = spherical ? geometryMeasures(fk) : null;

  let level = levelFor(fullMax > 0 ? fullMin / fullMax : 0,
    settings.thresholds.singularMuFull, settings.thresholds.nearMuFull, settings.thresholds.warningMuFull);
  const types: SingularityType[] = [];
  if (measures) {
    const wristDeviation = Math.min(measures.wristAngle, Math.PI - measures.wristAngle);
    const wristLevel = levelFor(wristDeviation, settings.thresholds.singularWristAngle,
      settings.thresholds.nearWristAngle, settings.thresholds.warningWristAngle);
    level = worseLevel(level, wristLevel);
    if (wristLevel !== 'ok') types.push('wrist');
    if (measures.elbowAngle !== null) {
      const extendedDeviation = Math.PI - measures.elbowAngle;
      const foldedDeviation = measures.elbowAngle;
      const extended = extendedDeviation <= foldedDeviation;
      const deviation = extended ? extendedDeviation : foldedDeviation;
      const elbowLevel = levelFor(deviation, settings.thresholds.singularElbowAngle,
        settings.thresholds.nearElbowAngle, settings.thresholds.warningElbowAngle);
      level = worseLevel(level, elbowLevel);
      if (elbowLevel !== 'ok') types.push(extended ? 'elbow-extended' : 'elbow-folded');
    }
    const shoulderLevel = levelFor(measures.shoulderDistance, settings.thresholds.singularShoulderDistance,
      settings.thresholds.nearShoulderDistance, settings.thresholds.warningShoulderDistance);
    level = worseLevel(level, shoulderLevel);
    if (shoulderLevel !== 'ok') types.push('shoulder');
  }

  const muFull = fullMax > 0 ? fullMin / fullMax : 0;
  const dominantJoints = normalizeDominant(weakestJointVector);
  if (!spherical && level !== 'ok') types.push('generic');

  return {
    J, Jv, Jw,
    linearSingularValues: linearValues,
    angularSingularValues: angularValues,
    fullSingularValues: full,
    manipulability: linearValues.reduce((product, value) => product * value, 1),
    isotropy: linearMax > 0 ? linearMin / linearMax : 0,
    conditionNumber: linearMin > Number.EPSILON * Math.max(1, linearMax) ? linearMax / linearMin : Infinity,
    muFull,
    determinant: determinantValue,
    level,
    isSphericalWrist: spherical,
    wristAngle: measures?.wristAngle ?? null,
    elbowAngle: measures?.elbowAngle ?? null,
    shoulderDistance: measures?.shoulderDistance ?? null,
    types,
    weakestJointVector,
    dominantJoints,
  };
}

/** Returns the velocity ellipsoid for the linear or angular rows of a 6×n geometric Jacobian. */
export function velocityEllipsoid(
  J: readonly (readonly number[])[],
  part: JacobianPart,
  center: Vec3 = [0, 0, 0],
): VelocityEllipsoid {
  if (J.length !== 6 || J.some((row) => row.length === 0 || row.length !== J[0].length || row.some((value) => !Number.isFinite(value)))) {
    throw new RangeError('Velocity ellipsoid requires a finite 6×n Jacobian.');
  }
  const rows = J.slice(part === 'linear' ? 0 : 3, part === 'linear' ? 3 : 6);
  const eig = jacobiEigenSymmetric(gramRows(rows));
  return {
    center: [...center],
    axes: Array.from({ length: 3 }, (_, c) => [eig.vectors[0][c], eig.vectors[1][c], eig.vectors[2][c]]),
    radii: eig.values.map((value) => Math.sqrt(Math.max(0, value))),
  };
}

/** Worst-direction joint-speed norm for pure translation, not for combined pose motion. */
export function speedAmplification(Jv: readonly (readonly number[])[], linearSpeed: number): number {
  if (!Number.isFinite(linearSpeed) || linearSpeed < 0) throw new RangeError('Linear speed must be finite and nonnegative.');
  if (Jv.length !== 3 || Jv.some((row) => row.length === 0 || row.length !== Jv[0].length)) {
    throw new RangeError('Speed amplification requires a 3×n linear Jacobian.');
  }
  if (Jv.some((row) => row.some((value) => !Number.isFinite(value)))) {
    throw new TypeError('Linear Jacobian must contain only finite numbers.');
  }
  if (linearSpeed === 0) return 0;
  const sigmaMin = singularValues(Jv).at(-1) ?? 0;
  return sigmaMin > 0 ? linearSpeed / sigmaMin : Infinity;
}

export function analyzePath(
  dh: readonly DHRow[],
  qs: readonly (readonly number[])[],
  settings?: SingularitySettings,
): PathAnalysis {
  if (qs.length === 0) throw new RangeError('Path analysis requires at least one joint vector.');
  const bins = settings?.histogramBins ?? DEFAULT_SINGULARITY_SETTINGS.histogramBins;
  if (!Number.isInteger(bins) || bins < 1) throw new RangeError('Histogram bin count must be a positive integer.');
  const values = qs.map((q) => analyzeSingularity(dh, q, settings).muFull);
  const minMu = Math.min(...values);
  const indexOfMin = values.indexOf(minMu);
  const histogram = new Array<number>(bins).fill(0);
  values.forEach((value) => histogram[Math.min(bins - 1, Math.floor(Math.max(0, Math.min(1, value)) * bins))]++);
  return { minMu, indexOfMin, histogram };
}

function geometryForQ(dh: readonly DHRow[], q: readonly number[]): GeometryMeasures | null {
  return geometryMeasures(forwardKinematics(dh, q));
}

function wrapIntoLimits(angle: number, limit: JointLimit): number | null {
  const first = Math.ceil((limit.min - angle) / TWO_PI);
  const last = Math.floor((limit.max - angle) / TWO_PI);
  if (first > last) return null;
  const center = (limit.min + limit.max) / 2;
  const turns = Math.round((center - angle) / TWO_PI);
  const selected = Math.max(first, Math.min(last, turns));
  return angle + selected * TWO_PI;
}

function bestPeriodicAngle(base: number[], joint: number, objective: (q: number[]) => number): { angle: number; residual: number } {
  const step = TWO_PI / DEMO_ANGLE_SAMPLES;
  let bestAngle = base[joint];
  let bestResidual = objective([...base]);
  for (let sample = 0; sample < DEMO_ANGLE_SAMPLES; sample++) {
    const angle = -Math.PI + sample * step;
    const q = [...base]; q[joint] = angle;
    const residual = objective(q);
    if (residual < bestResidual - 1e-12) { bestAngle = angle; bestResidual = residual; }
  }
  let left = bestAngle - step, right = bestAngle + step;
  const ratio = (Math.sqrt(5) - 1) / 2;
  let x1 = right - ratio * (right - left), x2 = left + ratio * (right - left);
  const value = (angle: number) => {
    const q = [...base]; q[joint] = angle;
    return objective(q);
  };
  let y1 = value(x1), y2 = value(x2);
  for (let iteration = 0; iteration < 48; iteration++) {
    if (y1 < y2) {
      right = x2; x2 = x1; y2 = y1;
      x1 = right - ratio * (right - left); y1 = value(x1);
    } else {
      left = x1; x1 = x2; y1 = y2;
      x2 = left + ratio * (right - left); y2 = value(x2);
    }
  }
  const angle = y1 < y2 ? x1 : x2;
  return { angle, residual: Math.min(y1, y2) };
}

function wristCenterXY(dh: readonly DHRow[], q: readonly number[]): [number, number] {
  const p = position(forwardKinematics(dh, q).frames[4]);
  return [p[0], p[1]];
}

function findShoulderPose(dh: readonly DHRow[], base: number[]): { q: number[]; residual: number } {
  const sampleAngles = Array.from({ length: DEMO_SHOULDER_GRID + 1 }, (_, i) =>
    -Math.PI + (TWO_PI * i) / DEMO_SHOULDER_GRID);
  const searchBase = [...base];
  searchBase[0] = -dh[0].thetaOffset;
  let bestQ = [...base], bestResidual = Infinity;
  for (const q3 of sampleAngles.slice(0, -1)) {
    let previousQ2 = sampleAngles[0];
    let previousQ = [...searchBase]; previousQ[1] = previousQ2; previousQ[2] = q3;
    let previousX = wristCenterXY(dh, previousQ)[0];
    if (Math.abs(previousX) < bestResidual) {
      bestResidual = Math.abs(previousX);
      bestQ = previousQ;
    }
    for (const q2 of sampleAngles.slice(1)) {
      const currentQ = [...searchBase]; currentQ[1] = q2; currentQ[2] = q3;
      const currentX = wristCenterXY(dh, currentQ)[0];
      if (Math.abs(currentX) < bestResidual) {
        bestResidual = Math.abs(currentX);
        bestQ = currentQ;
      }
      if (previousX * currentX <= 0) {
        let low = previousQ2, high = q2, lowX = previousX;
        for (let iteration = 0; iteration < DEMO_SHOULDER_REFINEMENTS; iteration++) {
          const middle = (low + high) / 2;
          const middleQ = [...searchBase]; middleQ[1] = middle; middleQ[2] = q3;
          const middleX = wristCenterXY(dh, middleQ)[0];
          if (Math.abs(middleX) < bestResidual) {
            bestResidual = Math.abs(middleX);
            bestQ = middleQ;
          }
          if (lowX * middleX <= 0) high = middle;
          else { low = middle; lowX = middleX; }
        }
      }
      previousQ2 = q2;
      previousX = currentX;
    }
  }
  const [x, y] = wristCenterXY(dh, bestQ);
  return { q: bestQ, residual: Math.hypot(x, y) };
}

function makeDemo(
  id: DemoPose['id'],
  label: string,
  type: SingularityType,
  q: number[],
  residual: number,
  targetTolerance: number,
  limits: readonly JointLimit[],
): DemoPose {
  let withinLimits = true;
  const candidate = q.map((angle, i) => {
    const wrapped = wrapIntoLimits(angle, limits[i]);
    if (wrapped === null) { withinLimits = false; return angle; }
    return wrapped;
  });
  let reason: string | null = null;
  if (!withinLimits) reason = 'The derived pose exceeds one or more configured joint limits.';
  else if (residual > targetTolerance) reason = 'The configured DH geometry did not reach this singular pose.';
  return { id, label, type, q: candidate, achievable: residual <= targetTolerance, withinLimits, residual, reason };
}

/** Derives singular demo configurations from the DH geometry; out-of-limit poses are reported, never clamped. */
export function demoPoses(
  dh: readonly DHRow[],
  limits: readonly JointLimit[],
  settings: SingularitySettings = DEFAULT_SINGULARITY_SETTINGS,
): DemoPose[] {
  if (dh.length !== 6 || limits.length !== 6) throw new RangeError('Singularity demos require six DH rows and six joint limits.');
  if (limits.some((limit) => !Number.isFinite(limit.min) || !Number.isFinite(limit.max) || limit.min >= limit.max)) {
    throw new RangeError('Singularity demos require finite, ordered joint limits.');
  }
  const base = limits.map((limit) => (limit.min + limit.max) / 2);
  if (!isSphericalWrist(dh, settings.structureTolerance)) {
    return [
      ['wrist', 'Wrist singularity', 'wrist'],
      ['elbow-extended', 'Elbow fully extended', 'elbow-extended'],
      ['elbow-folded', 'Elbow fully folded', 'elbow-folded'],
      ['shoulder', 'Shoulder singularity', 'shoulder'],
    ].map(([id, label, type]) => ({
      id: id as DemoPose['id'],
      label,
      type: type as SingularityType,
      q: [...base],
      achievable: false,
      withinLimits: true,
      residual: Infinity,
      reason: 'The DH table does not have the spherical-wrist elbow structure required for these demo poses.',
    }));
  }
  const thresholds = settings.thresholds;
  const wrist = bestPeriodicAngle(base, 4, (q) => {
    const angle = geometryForQ(dh, q)?.wristAngle;
    return angle === undefined ? Infinity : Math.min(angle, Math.PI - angle);
  });
  const extended = bestPeriodicAngle(base, 2, (q) => {
    const angle = geometryForQ(dh, q)?.elbowAngle;
    return angle === null || angle === undefined ? Infinity : Math.PI - angle;
  });
  const folded = bestPeriodicAngle(base, 2, (q) => geometryForQ(dh, q)?.elbowAngle ?? Infinity);
  const shoulder = findShoulderPose(dh, base);
  const wristQ = [...base]; wristQ[4] = wrist.angle;
  const extendedQ = [...base]; extendedQ[2] = extended.angle;
  const foldedQ = [...base]; foldedQ[2] = folded.angle;
  return [
    makeDemo('wrist', 'Wrist singularity', 'wrist', wristQ,
      wrist.residual, thresholds.singularWristAngle, limits),
    makeDemo('elbow-extended', 'Elbow fully extended', 'elbow-extended', extendedQ,
      extended.residual, thresholds.singularElbowAngle, limits),
    makeDemo('elbow-folded', 'Elbow fully folded', 'elbow-folded', foldedQ,
      folded.residual, thresholds.singularElbowAngle, limits),
    makeDemo('shoulder', 'Shoulder singularity', 'shoulder', shoulder.q,
      shoulder.residual, thresholds.singularShoulderDistance, limits),
  ];
}
