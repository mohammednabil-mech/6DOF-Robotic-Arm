import { DHRow } from './DHParameters';
import { forwardKinematics } from './ForwardKinematics';
import { JointLimit } from './Limits';
import { Mat3, Mat4, Vec3, column, mul3, norm3, position, rotationOf, rotationVectorFromMatrix, transpose3, wrapPi } from './Transformation';

const STRUCTURE_TOLERANCE = 1e-9;
const REACH_TOLERANCE = 1e-12;
const SINGULARITY_TOLERANCE = 1e-10;
const DUPLICATE_TOLERANCE = 1e-8;

export type BaseConfiguration = 'front' | 'back';
export type ElbowConfiguration = 'up' | 'down';
export type WristConfiguration = 'normal' | 'flipped';
export type ApproachKind = 'down' | 'forward' | 'toward-target' | readonly [number, number, number];

export interface AnalyticConfiguration {
  base: BaseConfiguration;
  elbow: ElbowConfiguration;
  wrist: WristConfiguration;
}

export interface AnalyticIKSolution {
  q: number[];
  config: AnalyticConfiguration;
  withinLimits: boolean;
  positionError: number;
  orientationError: number;
}

export interface AnalyticBaseStep {
  base: BaseConfiguration;
  theta1: number;
  q1: number;
  r: number;
  u: number;
  v: number;
  D: number;
  cosGamma: number;
  gamma: number | null;
}

export interface AnalyticPlanarStep extends AnalyticBaseStep {
  elbow: ElbowConfiguration;
  theta2: number;
  theta3: number;
  q2: number;
  q3: number;
}

export interface AnalyticWristStep extends AnalyticPlanarStep {
  wrist: WristConfiguration;
  R03: Mat3;
  R36: Mat3;
  theta4: number;
  theta5: number;
  theta6: number;
  q4: number;
  q5: number;
  q6: number;
}

export interface AnalyticIKSteps {
  wristCentre: Vec3 | null;
  radius: number | null;
  base: AnalyticBaseStep[];
  planar: AnalyticPlanarStep[];
  wrist: AnalyticWristStep[];
}

export interface AnalyticIKResult {
  solutions: AnalyticIKSolution[];
  steps: AnalyticIKSteps;
  singularities: string[];
  errors: string[];
}

export function hasSphericalWristElbowStructure(dh: readonly DHRow[]): { ok: boolean; reason: string } {
  if (dh.length !== 6) return { ok: false, reason: `Expected 6 DH rows; received ${dh.length}.` };
  if (dh.some((row) => ![row.thetaOffset, row.d, row.a, row.alpha].every(Number.isFinite))) {
    return { ok: false, reason: 'All DH values must be finite.' };
  }

  const checks: Array<[number, number, string]> = [
    [dh[0].alpha, Math.PI / 2, 'alpha1 must be +90 degrees'],
    [dh[1].d, 0, 'd2 must be zero'],
    [dh[1].alpha, 0, 'alpha2 must be zero'],
    [dh[2].d, 0, 'd3 must be zero'],
    [dh[2].a, 0, 'a3 must be zero'],
    [dh[2].alpha, Math.PI / 2, 'alpha3 must be +90 degrees'],
    [dh[3].a, 0, 'a4 must be zero'],
    [dh[3].alpha, -Math.PI / 2, 'alpha4 must be -90 degrees'],
    [dh[4].d, 0, 'd5 must be zero'],
    [dh[4].a, 0, 'a5 must be zero'],
    [dh[4].alpha, Math.PI / 2, 'alpha5 must be +90 degrees'],
    [dh[5].a, 0, 'a6 must be zero'],
    [dh[5].alpha, 0, 'alpha6 must be zero'],
  ];
  for (const [actual, expected, message] of checks) {
    if (Math.abs(wrapPi(actual - expected)) > STRUCTURE_TOLERANCE) return { ok: false, reason: `Analytic IK disabled: ${message}.` };
  }
  if (Math.abs(dh[1].a) <= STRUCTURE_TOLERANCE) return { ok: false, reason: 'Analytic IK requires a nonzero shoulder link a2.' };
  if (Math.abs(dh[3].d) <= STRUCTURE_TOLERANCE) return { ok: false, reason: 'Analytic IK requires a nonzero forearm offset d4.' };
  if (Math.abs(dh[5].d) <= STRUCTURE_TOLERANCE) return { ok: false, reason: 'Analytic IK requires a nonzero tool offset d6.' };
  return { ok: true, reason: 'Supported standard-DH elbow and spherical-wrist structure.' };
}

function dot(a: Vec3, b: Vec3): number { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}
function scale(a: Vec3, s: number): Vec3 { return [a[0] * s, a[1] * s, a[2] * s]; }
function normalize(a: Vec3): Vec3 | null {
  const length = norm3(a);
  return length > 0 && Number.isFinite(length) ? scale(a, 1 / length) : null;
}

/** Builds a right-handed orientation whose local z axis is the selected approach direction. */
export function approachToRotation(kind: ApproachKind, targetPosition: Vec3, rollAboutApproach = 0): Mat3 {
  if (!Number.isFinite(rollAboutApproach)) throw new Error('Approach roll must be finite.');
  let approach: Vec3;
  if (kind === 'down') approach = [0, 0, -1];
  else if (kind === 'forward') approach = [1, 0, 0];
  else if (kind === 'toward-target') approach = targetPosition;
  else approach = [kind[0], kind[1], kind[2]];

  const z = normalize(approach);
  if (!z) throw new Error('Approach direction must be a nonzero finite vector.');
  const preferred: Vec3 = Math.abs(z[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const parallel = scale(z, dot(preferred, z));
  const x = normalize([preferred[0] - parallel[0], preferred[1] - parallel[1], preferred[2] - parallel[2]]);
  if (!x) throw new Error('Could not construct an approach frame.');
  const y = cross(z, x);
  const c = Math.cos(rollAboutApproach), s = Math.sin(rollAboutApproach);
  const xr = [c * x[0] + s * y[0], c * x[1] + s * y[1], c * x[2] + s * y[2]];
  const yr = [-s * x[0] + c * y[0], -s * x[1] + c * y[1], -s * x[2] + c * y[2]];
  return [[xr[0], yr[0], z[0]], [xr[1], yr[1], z[1]], [xr[2], yr[2], z[2]]];
}

function finiteTransform(T: Mat4): boolean {
  return T.length === 4 && T.every((row) => row.length === 4 && row.every(Number.isFinite));
}

function angleWithinLimits(angle: number, limit: JointLimit): boolean {
  const candidate = wrapPi(angle);
  const firstEquivalent = Math.ceil((limit.min - candidate) / (2 * Math.PI));
  const equivalent = candidate + firstEquivalent * 2 * Math.PI;
  return equivalent <= limit.max + DUPLICATE_TOLERANCE;
}

function withinLimits(q: readonly number[], limits: readonly JointLimit[]): boolean {
  return q.every((angle, i) => angleWithinLimits(angle, limits[i]));
}

function sameConfiguration(a: readonly number[], b: readonly number[]): boolean {
  return a.length === b.length && a.every((value, i) => Math.abs(wrapPi(value - b[i])) < DUPLICATE_TOLERANCE);
}

function emptySteps(): AnalyticIKSteps {
  return { wristCentre: null, radius: null, base: [], planar: [], wrist: [] };
}

/**
 * Closed-form inverse kinematics for the supported standard-DH elbow / spherical-wrist layout.
 * The elbow triangle is solved in the base-radial/vertical plane, then the wrist uses a Z-Y-Z
 * decomposition implied by alpha4=-90 and alpha5=+90 degrees.
 */
export function analyticIK(dh: readonly DHRow[], limits: readonly JointLimit[], Ttarget: Mat4): AnalyticIKResult {
  const result: AnalyticIKResult = { solutions: [], steps: emptySteps(), singularities: [], errors: [] };
  const structure = hasSphericalWristElbowStructure(dh);
  if (!structure.ok) {
    result.errors.push(structure.reason);
    return result;
  }
  if (limits.length !== 6 || !limits.every((limit) => Number.isFinite(limit.min) && Number.isFinite(limit.max) && limit.min <= limit.max)) {
    result.errors.push('Analytic IK requires six finite, ordered joint limits.');
    return result;
  }
  if (!finiteTransform(Ttarget)) {
    result.errors.push('Target transform must be a finite 4×4 matrix.');
    return result;
  }

  const targetPosition = position(Ttarget);
  const targetRotation = rotationOf(Ttarget);
  const toolAxis = column(Ttarget, 2);
  const wristCentre: Vec3 = [
    targetPosition[0] - dh[5].d * toolAxis[0],
    targetPosition[1] - dh[5].d * toolAxis[1],
    targetPosition[2] - dh[5].d * toolAxis[2],
  ];
  const radius = Math.hypot(wristCentre[0], wristCentre[1]);
  result.steps.wristCentre = wristCentre;
  result.steps.radius = radius;

  if (radius < SINGULARITY_TOLERANCE) result.singularities.push('Base-axis singularity: wrist centre lies on the J1 axis.');
  const baseBranches: Array<{ base: BaseConfiguration; theta1: number; r: number }> = radius < SINGULARITY_TOLERANCE
    ? [{ base: 'front', theta1: 0, r: 0 }]
    : [
      { base: 'front', theta1: Math.atan2(wristCentre[1], wristCentre[0]), r: radius },
      { base: 'back', theta1: wrapPi(Math.atan2(wristCentre[1], wristCentre[0]) + Math.PI), r: -radius },
    ];

  const a2 = dh[1].a, d4 = dh[3].d;
  const targetRotation3x3 = targetRotation;
  for (const baseBranch of baseBranches) {
    const u = baseBranch.r - dh[0].a;
    const v = wristCentre[2] - dh[0].d;
    const D = Math.hypot(u, v);
    const cosGammaRaw = (D * D - a2 * a2 - d4 * d4) / (2 * a2 * d4);
    const baseStep: AnalyticBaseStep = {
      base: baseBranch.base,
      theta1: baseBranch.theta1,
      q1: wrapPi(baseBranch.theta1 - dh[0].thetaOffset),
      r: baseBranch.r,
      u,
      v,
      D,
      cosGamma: cosGammaRaw,
      gamma: null,
    };
    result.steps.base.push(baseStep);
    if (cosGammaRaw < -1 - REACH_TOLERANCE || cosGammaRaw > 1 + REACH_TOLERANCE) continue;

    const cosGamma = Math.max(-1, Math.min(1, cosGammaRaw));
    const gamma = Math.acos(cosGamma);
    baseStep.cosGamma = cosGamma;
    baseStep.gamma = gamma;
    if (Math.abs(Math.sin(gamma)) < SINGULARITY_TOLERANCE) {
      result.singularities.push(`Elbow singularity (${baseBranch.base} base): the planar links are fully extended or folded.`);
    }

    for (const sign of [-1, 1] as const) {
      const delta = sign * gamma;
      const theta2 = Math.atan2(v, u) - Math.atan2(d4 * Math.sin(delta), a2 + d4 * Math.cos(delta));
      const theta3 = delta + Math.PI / 2;
      const planarStep: AnalyticPlanarStep = {
        ...baseStep,
        elbow: sign > 0 ? 'up' : 'down',
        theta2,
        theta3,
        q2: wrapPi(theta2 - dh[1].thetaOffset),
        q3: wrapPi(theta3 - dh[2].thetaOffset),
      };
      result.steps.planar.push(planarStep);

      const armQ = [planarStep.q1, planarStep.q2, planarStep.q3, 0, 0, 0];
      const R03 = rotationOf(forwardKinematics(dh, armQ).frames[3]);
      const R36 = mul3(transpose3(R03), targetRotation3x3);
      const cosTheta5 = Math.max(-1, Math.min(1, R36[2][2]));
      const sinTheta5 = Math.hypot(R36[0][2], R36[1][2]);
      const theta5Magnitude = Math.atan2(sinTheta5, cosTheta5);
      const singularWrist = sinTheta5 < SINGULARITY_TOLERANCE;
      if (singularWrist) result.singularities.push('Wrist singularity: q5 is approximately 0 or 180 degrees.');
      const wristBranches: Array<{ wrist: WristConfiguration; theta4: number; theta5: number; theta6: number }> = [];
      if (singularWrist) {
        if (cosTheta5 >= 0) {
          wristBranches.push({
            wrist: 'normal',
            theta4: 0,
            theta5: 0,
            theta6: Math.atan2(R36[1][0], R36[0][0]),
          });
        } else {
          wristBranches.push({
            wrist: 'normal',
            theta4: 0,
            theta5: Math.PI,
            theta6: Math.atan2(R36[0][1], -R36[0][0]),
          });
        }
      } else {
        for (const signWrist of [1, -1] as const) {
          const theta5 = signWrist * theta5Magnitude;
          const s5 = Math.sin(theta5);
          wristBranches.push({
            wrist: signWrist > 0 ? 'normal' : 'flipped',
            theta4: Math.atan2(R36[1][2] / s5, R36[0][2] / s5),
            theta5,
            theta6: Math.atan2(R36[2][1] / s5, -R36[2][0] / s5),
          });
        }
      }

      for (const wristBranch of wristBranches) {
        const q = [
          planarStep.q1,
          planarStep.q2,
          planarStep.q3,
          wrapPi(wristBranch.theta4 - dh[3].thetaOffset),
          wrapPi(wristBranch.theta5 - dh[4].thetaOffset),
          wrapPi(wristBranch.theta6 - dh[5].thetaOffset),
        ];
        const fk = forwardKinematics(dh, q);
        const positionError = norm3([
          fk.position[0] - targetPosition[0],
          fk.position[1] - targetPosition[1],
          fk.position[2] - targetPosition[2],
        ]);
        const orientationDelta = mul3(targetRotation3x3, transpose3(rotationOf(fk.endEffector)));
        const orientationError = norm3(rotationVectorFromMatrix(orientationDelta));
        const wristStep: AnalyticWristStep = {
          ...planarStep,
          wrist: wristBranch.wrist,
          R03,
          R36,
          theta4: wristBranch.theta4,
          theta5: wristBranch.theta5,
          theta6: wristBranch.theta6,
          q4: q[3],
          q5: q[4],
          q6: q[5],
        };
        result.steps.wrist.push(wristStep);
        if (Number.isFinite(positionError) && Number.isFinite(orientationError) &&
          !result.solutions.some((solution) => sameConfiguration(solution.q, q))) {
          result.solutions.push({
            q,
            config: { base: baseBranch.base, elbow: planarStep.elbow, wrist: wristBranch.wrist },
            withinLimits: withinLimits(q, limits),
            positionError,
            orientationError,
          });
        }
      }
    }
  }

  result.solutions.sort((a, b) => Number(b.withinLimits) - Number(a.withinLimits) || a.positionError - b.positionError);
  if (!result.solutions.length && !result.errors.length) {
    result.errors.push('Target wrist centre is outside the two-link planar reach.');
  }
  if (result.solutions.length > 8) result.solutions.length = 8;
  return result;
}

