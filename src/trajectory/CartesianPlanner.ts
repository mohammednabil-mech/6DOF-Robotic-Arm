import { RobotConfig } from '../core/RobotConfig';
import { CollisionBody, CollisionHit, CollisionObstacle, collides, collisionBodies, firstCollisionOnJointSegment, getObstacles } from '../core/Collision';
import { IKSolution, IKTarget, solveIK } from '../kinematics/InverseKinematics';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { rotationToRPY, norm3, sub3 } from '../kinematics/Transformation';
import { analyzeSingularity, SingularityLevel } from '../kinematics/Singularity';
import { CartesianMotionSettings } from './CartesianSettings';
import { MotionPlan, planMove } from './MotionProfile';
import { CartesianPath, CartesianPose } from './CartesianPath';
import { ScalarProfile } from './ScalarProfile';
import { TimedJointPath } from './TimedJointPath';

export type CartesianPlanStatus = 'planning' | 'ok' | 'unreachable' | 'discontinuous' | 'collision' | 'limits' | 'cancelled';

export interface CartesianPlanSample {
  index: number;
  s: number;
  pose: CartesianPose;
  q: number[];
  positionError: number;
  orientationError: number;
  jointJump: number;
  mu: number;
  singularityLevel: SingularityLevel;
  collision: boolean;
}

export interface CartesianQualityReport {
  maxIkPositionError: number;
  maxIkOrientationError: number;
  maxPathDeviation: number;
  maxJointJump: number;
  minMu: number;
  indexOfMinMu: number;
  totalDuration: number | null;
  slowed: boolean | null;
  slowdownFactor: number | null;
}

export interface CartesianRetiming {
  times: number[];
  segmentDurations: number[];
  slowdownFactor: number;
  profiles?: MotionPlan[];
}

export function maxJointJumpBetween(a: readonly number[], b: readonly number[]): number {
  if (a.length === 0 || a.length !== b.length ||
      [...a, ...b].some((value) => !Number.isFinite(value))) {
    throw new RangeError('Joint jump requires equal, nonempty finite vectors.');
  }
  return Math.max(...a.map((value, index) => Math.abs(b[index] - value)));
}

/**
 * Time-parameterises solved Cartesian samples for playback along the piecewise-linear joint path
 * that was collision-checked between consecutive samples.
 *
 * Without acceleration limits, each segment keeps the arc-length profile time unless a joint would
 * exceed its velocity limit, in which case only that segment is lengthened.
 *
 * With acceleration limits, the knot times follow ONE continuous arc-length trapezoid
 * (`profile`, the commanded Cartesian speed and acceleration), uniformly scaled by a single factor
 * k ≥ 1 so that, at sample resolution, every joint satisfies
 *   |Δq / Δt| ≤ q̇max                      (constant joint velocity on each segment), and
 *   |Δv / ((Δt₋ + Δt₊) / 2)| ≤ q̈max         (velocity change at each knot, including start and stop).
 * Uniform scaling divides velocities by k and accelerations by k², so the TCP arc-length speed and
 * acceleration stay at or below the commanded values. Accelerations are finite differences at the
 * sample spacing, not a continuous bound; the joint path is not smoothed, so it stays exactly the
 * collision-checked geometry.
 */
export function retimeCartesianSamples(
  samples: readonly Pick<CartesianPlanSample, 's' | 'q'>[],
  profile: ScalarProfile,
  maxVelocity: readonly number[],
  maxAcceleration?: readonly number[],
): CartesianRetiming {
  if (samples.length < 2 || maxVelocity.length === 0 ||
      maxVelocity.some((value) => !Number.isFinite(value) || value <= 0)) {
    throw new RangeError('Retiming requires at least two samples and positive finite joint velocity limits.');
  }
  const jointCount = samples[0].q.length;
  if (!jointCount || maxVelocity.length !== jointCount ||
      (maxAcceleration && (maxAcceleration.length !== jointCount || maxAcceleration.some((value) => !Number.isFinite(value) || value <= 0))) ||
      samples.some((sample, index) =>
        sample.q.length !== jointCount ||
        sample.q.some((value) => !Number.isFinite(value)) ||
        !Number.isFinite(sample.s) ||
        (index > 0 && sample.s <= samples[index - 1].s))) {
    throw new RangeError('Retiming samples and joint limits must be valid finite vectors.');
  }
  if (!maxAcceleration) {
    const times = [0];
    const segmentDurations: number[] = [];
    for (let i = 1; i < samples.length; i++) {
      const previous = samples[i - 1], current = samples[i];
      const profileDuration = profile.timeAtDistance(current.s) - profile.timeAtDistance(previous.s);
      const jointDuration = Math.max(...current.q.map((value, joint) =>
        Math.abs(value - previous.q[joint]) / maxVelocity[joint]));
      const duration = Math.max(profileDuration, jointDuration);
      segmentDurations.push(duration);
      times.push(times[times.length - 1] + duration);
    }
    return { times, segmentDurations, slowdownFactor: times[times.length - 1] / profile.duration };
  }

  const startTime = profile.timeAtDistance(samples[0].s);
  const tau = samples.map((sample) => profile.timeAtDistance(sample.s) - startTime);
  const dtau = tau.slice(1).map((value, i) => value - tau[i]);
  if (dtau.some((value) => !(value > 0))) throw new RangeError('Retiming produced a non-increasing sample time.');
  // Segment joint velocities at unit time scale; v[0] and v[n] are the rest states.
  const velocities = dtau.map((duration, i) => samples[i + 1].q.map((value, joint) => (value - samples[i].q[joint]) / duration));
  const rest = new Array<number>(jointCount).fill(0);
  let velocityRatio = 0, accelerationRatio = 0;
  velocities.forEach((v) => v.forEach((value, joint) => {
    velocityRatio = Math.max(velocityRatio, Math.abs(value) / maxVelocity[joint]);
  }));
  for (let knot = 0; knot <= velocities.length; knot++) {
    const before = knot === 0 ? rest : velocities[knot - 1];
    const after = knot === velocities.length ? rest : velocities[knot];
    const span = ((knot === 0 ? 0 : dtau[knot - 1]) + (knot === velocities.length ? 0 : dtau[knot])) / 2;
    for (let joint = 0; joint < jointCount; joint++) {
      accelerationRatio = Math.max(accelerationRatio, Math.abs(after[joint] - before[joint]) / span / maxAcceleration[joint]);
    }
  }
  const scale = Math.max(1, velocityRatio, Math.sqrt(accelerationRatio));
  const times = tau.map((value) => value * scale);
  times[0] = 0;
  return {
    times,
    segmentDurations: dtau.map((value) => value * scale),
    slowdownFactor: times[times.length - 1] / profile.duration,
  };
}
export interface CartesianPlannerOptions {
  settings?: CartesianMotionSettings;
  collisionEnabled?: boolean;
  /** Collision world to plan against (default: configured fixtures only). */
  obstacles?: readonly CollisionObstacle[];
  /** Robot bodies at q, e.g. with the current gripper opening and a held payload (default: 70 % open, no payload). */
  bodiesAt?: (q: readonly number[]) => CollisionBody[];
}

function jointDistance(a: readonly number[], b: readonly number[]): number {
  return Math.hypot(...a.map((value, index) => b[index] - value));
}

function solutionCandidates(result: ReturnType<typeof solveIK>): IKSolution[] {
  const candidates = [...result.solutions];
  if (result.best?.converged && !candidates.some((solution) => solution.seedIndex === result.best?.seedIndex)) {
    candidates.push(result.best);
  }
  return candidates;
}

function extraSeeds(previous: readonly number[], settings: CartesianMotionSettings): number[][] {
  return Array.from({ length: settings.maxExtraSeeds }, (_, index) => {
    const seed = [...previous];
    const joint = index % seed.length;
    const direction = index % 2 === 0 ? 1 : -1;
    seed[joint] += direction * settings.maxJointJump * 0.5;
    return seed;
  });
}

function validateSettings(settings: CartesianMotionSettings): void {
  const positive = [
    settings.maxSpeed, settings.maxAccel, settings.spacing, settings.maxJointJump,
    settings.positionTolerance, settings.orientationTolerance,
    settings.startJointTolerance, settings.defaultCircleRadius,
  ];
  if (positive.some((value) => !Number.isFinite(value) || value <= 0) ||
      !Number.isInteger(settings.maxIterations) || settings.maxIterations < 1 ||
      !Number.isInteger(settings.maxExtraSeeds) || settings.maxExtraSeeds < 0 ||
      !Number.isInteger(settings.pointsPerFrame) || settings.pointsPerFrame < 1 ||
      !Number.isFinite(settings.leadInThreshold) || settings.leadInThreshold < 0) {
    throw new RangeError('Cartesian planning settings must be finite and positive, with valid integer counts.');
  }
}

export class CartesianPlanner {
  readonly scalarProfile: ScalarProfile;
  readonly totalSamples: number;
  readonly samples: CartesianPlanSample[] = [];
  readonly comparisonPath: Array<[number, number, number]> = [];
  status: CartesianPlanStatus = 'planning';
  failureIndex: number | null = null;
  failurePoint: [number, number, number] | null = null;
  failureMessage: string | null = null;
  quality: CartesianQualityReport | null = null;
  retiming: CartesianRetiming | null = null;
  private readonly settings: CartesianMotionSettings;
  private readonly startQ: number[];
  private readonly obstacles: readonly CollisionObstacle[];
  private readonly bodiesAt: (q: readonly number[]) => CollisionBody[];
  private readonly collisionEnabled: boolean;
  /** Contacts that made planning fail with status 'collision'. */
  collisionHits: CollisionHit[] = [];
  private processedCount = 0;
  private readonly distances: number[];

  constructor(
    private readonly config: RobotConfig,
    readonly path: CartesianPath,
    startQ: readonly number[],
    options: CartesianPlannerOptions = {},
  ) {
    this.settings = options.settings ?? config.cartesian;
    validateSettings(this.settings);
    if (startQ.length !== config.dh.length || startQ.some((value) => !Number.isFinite(value))) {
      throw new RangeError('Cartesian planning needs a finite start configuration for every joint.');
    }
    this.startQ = [...startQ];
    this.scalarProfile = new ScalarProfile(path.totalLength, this.settings.maxSpeed, this.settings.maxAccel);
    this.totalSamples = Math.max(1, Math.ceil(path.totalLength / this.settings.spacing)) + 1;
    this.distances = Array.from({ length: this.totalSamples }, (_, index) =>
      path.totalLength * index / (this.totalSamples - 1));
    this.obstacles = options.obstacles ?? getObstacles(config);
    this.bodiesAt = options.bodiesAt ?? ((q) => collisionBodies(config, q));
    this.collisionEnabled = options.collisionEnabled ?? true;
  }

  get progress(): number {
    return this.totalSamples > 0 ? this.processedCount / this.totalSamples : 0;
  }

  get processedSamples(): number {
    return this.processedCount;
  }

  get totalLength(): number {
    return this.path.totalLength;
  }

  get pointsPerFrame(): number {
    return this.settings.pointsPerFrame;
  }

  get hasSingularityWarning(): boolean {
    return this.samples.some((sample) => sample.singularityLevel !== 'ok');
  }

  get timedPath(): TimedJointPath | null {
    if (this.status !== 'ok' || !this.retiming) return null;
    return new TimedJointPath(this.retiming.times, this.samples.map((sample) => sample.q), this.retiming.profiles);
  }

  cancel(): void {
    if (this.status !== 'planning') return;
    this.status = 'cancelled';
    this.failureMessage = 'Cartesian planning cancelled; the live simulation was not changed.';
    this.updatePartialQuality(false);
  }

  /** Processes at most `count` samples; callers can schedule successive chunks per animation frame. */
  step(count: number): CartesianPlanStatus {
    if (!Number.isInteger(count) || count < 1) throw new RangeError('Planner step count must be a positive integer.');
    if (this.status !== 'planning') return this.status;
    const end = Math.min(this.totalSamples, this.processedCount + count);
    while (this.processedCount < end && this.status === 'planning') {
      this.processSample(this.processedCount);
      this.processedCount++;
    }
    if (this.status === 'planning' && this.processedCount >= this.totalSamples) this.finish();
    return this.status;
  }

  private processSample(index: number): void {
    const s = this.distances[index];
    const pose = this.path.poseAt(s);
    const target: IKTarget = { position: [...pose.position], rpy: rotationToRPY(pose.rotation) };
    const previous = index === 0 ? this.startQ : this.samples[index - 1]?.q;
    if (!previous) {
      this.fail('discontinuous', index, pose.position, 'No previous joint solution is available for a continuous warm start.');
      return;
    }
    const mode = this.path.orientationMode === 'free' ? 'position' : 'pose';
    const solve = (extra: number[][]) => solveIK(this.config.dh, this.config.limits, target, previous, {
      mode,
      randomSeeds: 0,
      maxIterations: this.settings.maxIterations,
      positionTolerance: this.settings.positionTolerance,
      orientationTolerance: this.settings.orientationTolerance,
      extraSeeds: extra,
    });

    let result = solve([]);
    if (result.status === 'unreachable') {
      this.fail('unreachable', index, pose.position,
        `Beyond the rigorous reach bound (${result.targetDistance.toFixed(3)} m > ${result.maxReach.toFixed(3)} m).`);
      return;
    }
    let candidates = solutionCandidates(result);
    let allowed = candidates.filter((candidate) =>
      maxJointJumpBetween(previous, candidate.q) <= this.settings.maxJointJump + 1e-10);
    if (!allowed.length && this.settings.maxExtraSeeds > 0) {
      result = solve(extraSeeds(previous, this.settings));
      if (result.status === 'unreachable') {
        this.fail('unreachable', index, pose.position,
          `Beyond the rigorous reach bound (${result.targetDistance.toFixed(3)} m > ${result.maxReach.toFixed(3)} m).`);
        return;
      }
      candidates = [...candidates, ...solutionCandidates(result)];
      allowed = candidates.filter((candidate) =>
        maxJointJumpBetween(previous, candidate.q) <= this.settings.maxJointJump + 1e-10);
    }
    if (!allowed.length) {
      if (candidates.length) {
        this.fail('discontinuous', index, pose.position,
          `IK converged only on solutions exceeding the ${(this.settings.maxJointJump * 180 / Math.PI).toFixed(1)}° per-sample joint-jump limit.`);
      } else if (result.best?.atLimits.length) {
        this.fail('limits', index, pose.position, `IK failed at configured joint limits (${result.best.atLimits.map((joint) => `J${joint + 1}`).join(', ')}).`);
      } else {
        this.fail('unreachable', index, pose.position, 'IK failed; this does not prove the target is unreachable.');
      }
      return;
    }
    allowed.sort((a, b) => jointDistance(previous, a.q) - jointDistance(previous, b.q));
    const solution = allowed[0];
    const jump = index === 0 ? 0 : maxJointJumpBetween(previous, solution.q);
    if (jump > this.settings.maxJointJump + 1e-10) {
      this.fail('discontinuous', index, pose.position,
        `Joint jump ${(jump * 180 / Math.PI).toFixed(2)}° exceeds the configured sample limit.`);
      return;
    }
    // The first sample is checked statically; every later one by the joint-space straight segment from
    // the previous sample (playback interpolates between samples). Conservative advancement checks
    // both segment endpoints, so a separate static check of the sample would repeat work.
    let hits: CollisionHit[] = [];
    if (this.collisionEnabled) {
      hits = index === 0
        ? collides(this.bodiesAt(solution.q), this.obstacles, undefined, this.config).hits
        : firstCollisionOnJointSegment(this.config, previous, solution.q, this.obstacles, this.bodiesAt)?.hits ?? [];
    }
    const collision = hits.length > 0;
    const analysis = analyzeSingularity(this.config.dh, solution.q, this.config.singularity);
    const sample: CartesianPlanSample = {
      index,
      s,
      pose,
      q: [...solution.q],
      positionError: solution.positionError,
      orientationError: mode === 'position' ? 0 : solution.orientationError,
      jointJump: jump,
      mu: analysis.muFull,
      singularityLevel: analysis.level,
      collision,
    };
    this.samples.push(sample);
    if (collision) {
      this.collisionHits = hits.map((hit) => ({ ...hit, predicted: true }));
      const first = hits[0];
      this.fail('collision', index, pose.position,
        `The planned path collides: ${first.component ?? `J${first.jointIndex}`} vs ${first.obstacle}.`);
    }
  }

  private fail(status: Exclude<CartesianPlanStatus, 'planning' | 'ok' | 'cancelled'>, index: number, point: readonly number[], message: string): void {
    this.status = status;
    this.failureIndex = index;
    this.failurePoint = [point[0], point[1], point[2]];
    this.failureMessage = message;
    this.updatePartialQuality(false);
  }

  private finish(): void {
    this.status = 'ok';
    this.retiming = retimeCartesianSamples(
      this.samples, this.scalarProfile, this.config.dynamics.maxVelocity, this.config.dynamics.maxAcceleration);
    this.updatePartialQuality(true);
    const first = this.samples[0].q;
    const last = this.samples[this.samples.length - 1].q;
    this.samples.forEach((sample, index) => {
      const amount = index / (this.samples.length - 1);
      const q = first.map((value, joint) => value + amount * (last[joint] - value));
      this.comparisonPath.push(forwardKinematics(this.config.dh, q).position);
    });
  }

  private updatePartialQuality(complete: boolean): void {
    if (!this.samples.length) return;
    const minMuSample = this.samples.reduce((best, sample) => sample.mu < best.mu ? sample : best);
    let maxPathDeviation = 0;
    for (let index = 0; index + 1 < this.samples.length; index++) {
      const a = this.samples[index], b = this.samples[index + 1];
      const midpointQ = a.q.map((value, joint) => (value + b.q[joint]) / 2);
      const actual = forwardKinematics(this.config.dh, midpointQ).position;
      const ideal = this.path.positionAt((a.s + b.s) / 2);
      maxPathDeviation = Math.max(maxPathDeviation, norm3(sub3(actual, ideal)));
    }
    const timing = complete ? this.retiming : null;
    this.quality = {
      maxIkPositionError: Math.max(...this.samples.map((sample) => sample.positionError)),
      maxIkOrientationError: Math.max(...this.samples.map((sample) => sample.orientationError)),
      maxPathDeviation,
      maxJointJump: Math.max(...this.samples.map((sample) => sample.jointJump)),
      minMu: minMuSample.mu,
      indexOfMinMu: minMuSample.index,
      totalDuration: timing ? timing.times[timing.times.length - 1] : null,
      slowed: timing ? timing.slowdownFactor > 1 + 1e-6 : null,
      slowdownFactor: timing?.slowdownFactor ?? null,
    };
  }
}
