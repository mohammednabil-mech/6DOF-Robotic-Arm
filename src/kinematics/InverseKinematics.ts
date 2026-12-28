import { DHRow } from './DHParameters';
import { forwardKinematics, geometricJacobian } from './ForwardKinematics';
import { JointLimit, atLimit, centerOf, clampAngles } from './Limits';
import { solveLinear, mulberry32 } from '../math/LinearAlgebra';
import { RPY, Vec3, norm3, position, rotationError, rotationOf, rpyToRotation, toDeg } from './Transformation';

export type IKMode = 'position' | 'pose';

export interface IKTarget {
  position: Vec3;
  /** Ignored in position-only mode. */
  rpy: RPY;
}

export interface IKOptions {
  mode: IKMode;
  /** Position tolerance (m). */
  positionTolerance: number;
  /** Orientation tolerance (rad, norm of the rotation-vector error). */
  orientationTolerance: number;
  maxIterations: number;
  /** Number of additional random seeds (besides the current pose, centre-of-limits and extras). */
  randomSeeds: number;
  /** Initial damping λ of the damped least-squares step. */
  damping: number;
  /** Weight (m/rad) applied to orientation error inside the solver step. */
  orientationWeight: number;
  /** Maximum joint step norm per iteration (rad). */
  maxStep: number;
  randomSeed: number;
  /** Two solutions closer than this (rad, Euclidean) are considered identical. */
  uniqueThreshold: number;
  /** Additional deterministic seeds (e.g. home pose). */
  extraSeeds: number[][];
}

export const defaultIKOptions = (): IKOptions => ({
  mode: 'pose',
  positionTolerance: 1e-4,
  orientationTolerance: 1e-3,
  maxIterations: 200,
  randomSeeds: 16,
  damping: 0.05,
  orientationWeight: 0.5,
  maxStep: 0.6,
  randomSeed: 12345,
  uniqueThreshold: 0.02,
  extraSeeds: [],
});

export interface IKSolution {
  q: number[];
  converged: boolean;
  iterations: number;
  /** Euclidean position error (m). */
  positionError: number;
  /** Rotation-vector norm of orientation error (rad); 0 in position-only mode. */
  orientationError: number;
  seedIndex: number;
  /** Joints sitting on a limit. */
  atLimits: number[];
}

export interface IKResult {
  status: 'converged' | 'failed' | 'unreachable';
  /** Converged, de-duplicated solutions sorted by distance from the initial pose. */
  solutions: IKSolution[];
  /** Best converged solution, or best-effort attempt when status !== 'converged' (may be null if unreachable). */
  best: IKSolution | null;
  message: string;
  seedsTried: number;
  maxReach: number;
  targetDistance: number;
  elapsedMs: number;
}

/**
 * Rigorous upper bound on the distance between the base origin and the tool origin:
 * every frame origin moves by √(a²+d²) at most relative to its predecessor.
 */
export const maxReach = (dh: readonly DHRow[]): number => dh.reduce((s, r) => s + Math.hypot(r.a, r.d), 0);

interface Err { e: number[]; pos: number; ori: number }

function poseError(dh: readonly DHRow[], q: readonly number[], tp: Vec3, tR: number[][], mode: IKMode): Err {
  const fk = forwardKinematics(dh, q);
  const p = position(fk.endEffector);
  const ep: Vec3 = [tp[0] - p[0], tp[1] - p[1], tp[2] - p[2]];
  const eo: Vec3 = mode === 'pose' ? rotationError(tR, rotationOf(fk.endEffector)) : [0, 0, 0];
  return { e: [...ep, ...eo], pos: norm3(ep), ori: norm3(eo) };
}

/**
 * Numerical damped-least-squares (Levenberg–Marquardt style) IK with joint-limit clamping and
 * multiple initial seeds. It does NOT guarantee to find every solution and a failure does not prove
 * a target is unreachable (except when the target is beyond the rigorous maximum reach).
 */
export function solveIK(
  dh: readonly DHRow[],
  limits: readonly JointLimit[],
  target: IKTarget,
  initialQ: readonly number[],
  partial: Partial<IKOptions> = {},
): IKResult {
  const t0 = performance.now();
  const o: IKOptions = { ...defaultIKOptions(), ...partial };
  const n = dh.length;
  const reach = maxReach(dh);
  const dist = norm3(target.position);

  if (!target.position.every(Number.isFinite) || (o.mode === 'pose' && !Object.values(target.rpy).every(Number.isFinite))) {
    return {
      status: 'failed', solutions: [], best: null, message: 'Target contains non-numeric values.',
      seedsTried: 0, maxReach: reach, targetDistance: dist, elapsedMs: 0,
    };
  }
  if (dist > reach + 1e-9) {
    return {
      status: 'unreachable', solutions: [], best: null,
      message: `Unreachable: target is ${dist.toFixed(3)} m from the base, beyond the maximum possible reach of ${reach.toFixed(3)} m.`,
      seedsTried: 0, maxReach: reach, targetDistance: dist, elapsedMs: performance.now() - t0,
    };
  }

  const tR = rpyToRotation(target.rpy);
  const w = o.orientationWeight;
  const m = o.mode === 'pose' ? 6 : 3;
  const cost = (er: Err): number => Math.hypot(er.pos, w * er.ori);
  const isConv = (er: Err): boolean => er.pos <= o.positionTolerance && (o.mode === 'position' || er.ori <= o.orientationTolerance);

  const runSeed = (q0: readonly number[], seedIndex: number): IKSolution => {
    let q = clampAngles(q0, limits);
    let err = poseError(dh, q, target.position, tR, o.mode);
    let lambda = o.damping;
    let rejects = 0;
    let it = 0;
    for (; it < o.maxIterations; it++) {
      if (isConv(err)) break;
      const Jf = geometricJacobian(forwardKinematics(dh, q));
      const J: number[][] = [];
      const e: number[] = [];
      for (let r = 0; r < m; r++) {
        const wr = r < 3 ? 1 : w;
        J.push(Jf[r].map((v) => v * wr));
        e.push(err.e[r] * wr);
      }
      const A: number[][] = Array.from({ length: m }, (_, i) =>
        Array.from({ length: m }, (_, j) => {
          let s = 0;
          for (let k = 0; k < n; k++) s += J[i][k] * J[j][k];
          return i === j ? s + lambda * lambda : s;
        }),
      );
      const y = solveLinear(A, e);
      let accepted = false;
      if (y) {
        const dq = new Array<number>(n).fill(0);
        for (let k = 0; k < n; k++) for (let i = 0; i < m; i++) dq[k] += J[i][k] * y[i];
        const dn = Math.hypot(...dq);
        const s = dn > o.maxStep ? o.maxStep / dn : 1;
        const qn = clampAngles(q.map((v, k) => v + dq[k] * s), limits);
        const en = poseError(dh, qn, target.position, tR, o.mode);
        if (cost(en) < cost(err) - 1e-15) {
          q = qn; err = en; accepted = true;
        }
      }
      if (accepted) { lambda = Math.max(lambda * 0.5, 1e-4); rejects = 0; }
      else {
        lambda = Math.min(lambda * 3, 1);
        if (++rejects >= 15) break;
      }
    }
    return {
      q, converged: isConv(err), iterations: it,
      positionError: err.pos, orientationError: err.ori, seedIndex, atLimits: atLimit(q, limits),
    };
  };

  const seeds: number[][] = [initialQ.slice(), centerOf(limits), ...o.extraSeeds];
  const rand = mulberry32(o.randomSeed);
  for (let s = 0; s < o.randomSeeds; s++) seeds.push(limits.map((l) => l.min + rand() * (l.max - l.min)));

  const attempts = seeds.map((s, i) => runSeed(s, i));
  const converged = attempts.filter((a) => a.converged);
  const unique: IKSolution[] = [];
  for (const s of converged) {
    if (!unique.some((u) => Math.hypot(...u.q.map((v, k) => v - s.q[k])) < o.uniqueThreshold)) unique.push(s);
  }
  const d0 = (s: IKSolution): number => Math.hypot(...s.q.map((v, k) => v - initialQ[k]));
  unique.sort((a, b) => d0(a) - d0(b));

  const elapsedMs = performance.now() - t0;
  if (unique.length > 0) {
    const b = unique[0];
    return {
      status: 'converged', solutions: unique, best: b, seedsTried: seeds.length, maxReach: reach, targetDistance: dist, elapsedMs,
      message: `Converged: ${unique.length} distinct solution${unique.length > 1 ? 's' : ''} from ${seeds.length} seeds ` +
        `(best: ${(b.positionError * 1000).toFixed(4)} mm, ${toDeg(b.orientationError).toFixed(4)}°).`,
    };
  }
  const bestEffort = attempts.reduce((a, b) => (cost({ e: [], pos: a.positionError, ori: a.orientationError }) <=
    cost({ e: [], pos: b.positionError, ori: b.orientationError }) ? a : b));
  return {
    status: 'failed', solutions: [], best: bestEffort, seedsTried: seeds.length, maxReach: reach, targetDistance: dist, elapsedMs,
    message: `Not converged after ${seeds.length} seeds. Best attempt leaves ${(bestEffort.positionError * 1000).toFixed(2)} mm / ` +
      `${toDeg(bestEffort.orientationError).toFixed(2)}° error. The target may be unreachable, blocked by joint limits or near a singularity — ` +
      'this does not prove it is unreachable.',
  };
}
