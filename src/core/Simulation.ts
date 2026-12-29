import { Robot } from './Robot';
import { Emitter } from './Emitter';
import { EnvironmentConfig, RobotConfig, createDefaultConfig, cloneConfig, validateEnvironmentConfig } from './RobotConfig';
import { CollisionHit, CollisionObstacle, collides, collisionBodies, collisionQuery, firstCollisionOnJointSegment, getObstacles, stopAtContact, toHits } from './Collision';
import { ExtraAllowance, checkGripperSweep } from '../collision/CollisionChecker';
import type { AttachedPayload } from '../collision/RobotGeometry';
import { DHField } from '../kinematics/DHParameters';
import { FKResult, geometricJacobian } from '../kinematics/ForwardKinematics';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { IKOptions, IKResult, IKSolution, IKTarget, defaultIKOptions, solveIK } from '../kinematics/InverseKinematics';
import { WorkspaceSamples, checkAgainstWorkspace, sampleWorkspace } from '../kinematics/WorkspaceSampler';
import { TrajectoryPlanner } from '../trajectory/TrajectoryPlanner';
import { Vec3, toDeg } from '../kinematics/Transformation';
import { mulberry32 } from '../math/LinearAlgebra';
import { clampAngles } from '../kinematics/Limits';
import { presetPositions } from './TargetValidation';
import { ManipulationController } from './ManipulationController';
import { MotionDynamics, MotionPlan, MotionSample, planMove, stepServo, validateMotionDynamics } from '../trajectory/MotionProfile';
import { SingularityAnalysis, SingularityLevel, analyzeSingularity } from '../kinematics/Singularity';
import { CartesianPath } from '../trajectory/CartesianPath';
import { CartesianPlanner } from '../trajectory/CartesianPlanner';
import { CartesianMotionSettings } from '../trajectory/CartesianSettings';
import { TimedJointPath } from '../trajectory/TimedJointPath';

export interface StatusInfo { label: string; level: 'ok' | 'busy' | 'warn' | 'error' }
export interface LogEntry { time: number; level: 'info' | 'warn' | 'error'; message: string }
export type CollisionMode = 'stop' | 'warn' | 'off';
export interface SimIKSolution extends IKSolution { singularityLevel?: SingularityLevel }
export interface SimIKResult extends Omit<IKResult, 'solutions' | 'best'> {
  solutions: SimIKSolution[];
  best: SimIKSolution | null;
  collisionRejected: number;
}
export type MotionMode = 'realistic' | 'instant';

export type ScriptedMotionState = 'running' | 'paused' | 'completed' | 'blocked' | 'cancelled';

/**
 * A timed joint path executed by the simulation for an automated task (pick and place). Every step is
 * swept-collision checked against the live world whatever the UI collision mode is, because the task's
 * plan was validated under those checks; a blocked step leaves the robot at the last free configuration.
 */
export interface ScriptedMotion {
  readonly label: string;
  readonly path: TimedJointPath;
  state: ScriptedMotionState;
  time: number;
  blocked: { q: number[]; hits: CollisionHit[]; message: string } | null;
}

export interface GripperMoveResult {
  ok: boolean;
  /** Opening actually reached (%); equals the request when ok. */
  openingPercent: number;
  hits: CollisionHit[];
}
export interface MotionState {
  mode: MotionMode;
  speedOverride: number;
  commanded: number[];
  velocity: number[];
  acceleration: number[];
}
export interface MotionTelemetry extends MotionSample { time: number; tcpSpeed: number }

export interface SimEvents {
  joints: number[];
  gripper: number;
  config: RobotConfig;
  ik: SimIKResult | null;
  target: IKTarget;
  trajectory: null;
  workspace: WorkspaceSamples | null;
  status: StatusInfo;
  log: LogEntry;
  collision: CollisionHit[];
  motion: MotionState;
  motionSample: MotionTelemetry;
  cartesian: CartesianPlanner | null;
}

export interface WorkspaceCheck { inside: boolean; nearest: number; voxel: number }

export function filterIKCollisions(result: IKResult, isFree: (q: readonly number[]) => boolean): SimIKResult {
  if (result.status !== 'converged') return { ...result, collisionRejected: 0 };
  const solutions = result.solutions.filter((solution) => isFree(solution.q));
  const collisionRejected = result.solutions.length - solutions.length;
  if (collisionRejected === 0) return { ...result, collisionRejected: 0 };
  if (solutions.length === 0) {
    return {
      ...result,
      status: 'failed',
      solutions: [],
      best: null,
      collisionRejected,
      message: `No valid solution: all ${collisionRejected} converged solutions collide with obstacles`,
    };
  }
  return {
    ...result,
    solutions,
    best: solutions[0],
    collisionRejected,
    message: `${solutions.length} valid IK solution${solutions.length === 1 ? '' : 's'}; ${collisionRejected} colliding solution${collisionRejected === 1 ? '' : 's'} removed.`,
  };
}

/** Central application state: robot, IK, trajectory, workspace. No rendering code lives here. */
export class Simulation extends Emitter<SimEvents> {
  readonly robot: Robot;
  readonly planner: TrajectoryPlanner;
  ikOptions: IKOptions = defaultIKOptions();
  ikResult: SimIKResult | null = null;
  ikTarget: IKTarget;
  workspace: WorkspaceSamples | null = null;
  status: StatusInfo = { label: 'Ready', level: 'ok' };
  readonly logs: LogEntry[] = [];
  private glide: { from: number[]; to: number[]; t: number; dur: number; profile: MotionPlan | null } | null = null;
  private _motionMode: MotionMode = 'realistic';
  private commanded: number[];
  private servoVelocity: number[];
  private servoAcceleration: number[];
  private servoAccumulator = 0;
  private motionTime = 0;
  private motionTelemetryElapsed = 0;
  private motionTelemetryWasActive = false;
  private gripperOpening = 70;
  private collisionMap: CollisionObstacle[];
  private _collisionMode: CollisionMode = 'stop';
  private activeCollisionKey: string | null = null;
  private cachedSingularity: SingularityAnalysis | null = null;
  private currentCartesianPlan: CartesianPlanner | null = null;
  private cartesianPlayback: TimedJointPath | null = null;
  private scripted: ScriptedMotion | null = null;
  /** Manipulation (pick-and-place) controller and object state. */
  readonly manipulation: ManipulationController;
  private attachedObjectMeshUpdate: ((tcp: Vec3) => void) | null = null;

  constructor(config: RobotConfig = createDefaultConfig()) {
    super();
    this.robot = new Robot(config);
    this.collisionMap = getObstacles(this.robot.config);
    this.commanded = this.robot.q.slice();
    this.servoVelocity = this.robot.q.map(() => 0);
    this.servoAcceleration = this.robot.q.map(() => 0);
    this.planner = new TrajectoryPlanner(
      () => this.robot.limits,
      () => ({ dynamics: this.robot.config.dynamics, speed: this.robot.config.speedOverride }),
    );
    this.planner.onChange = () => this.emit('trajectory', null);
    this.manipulation = new ManipulationController(this);
    this.refreshManipulationCollisionMap();
    // The controller calls refreshManipulationObjects() whenever an object is attached, detached or moved.
    const fk = this.robot.fk();
    const defaultPosition = presetPositions(this.robot.config).find((preset) => preset.id === 'front')?.position ?? fk.position;
    this.ikTarget = { position: [...defaultPosition], rpy: { ...fk.rpy } };
  }

  get q(): number[] { return this.robot.q; }
  get fk(): FKResult { return this.robot.fk(); }
  get singularity(): SingularityAnalysis {
    if (!this.cachedSingularity) {
      this.cachedSingularity = analyzeSingularity(this.robot.dh, this.robot.q, this.robot.config.singularity);
    }
    return this.cachedSingularity;
  }
  get cartesianPlan(): CartesianPlanner | null { return this.currentCartesianPlan; }
  get cartesianPlaybackState(): TimedJointPath | null { return this.cartesianPlayback; }
  get config(): RobotConfig { return this.robot.config; }
  get gripper(): number { return this.gripperOpening; }
  get collisionMode(): CollisionMode { return this._collisionMode; }
  get motionMode(): MotionMode { return this._motionMode; }
  get commandedJoints(): number[] { return this.commanded.slice(); }
  get motionState(): MotionState {
    return {
      mode: this._motionMode,
      speedOverride: this.robot.config.speedOverride,
      commanded: this.commanded.slice(),
      velocity: this.servoVelocity.slice(),
      acceleration: this.servoAcceleration.slice(),
    };
  }

  // ---- logging / status -------------------------------------------------
  log(level: LogEntry['level'], message: string): void {
    const entry = { time: Date.now(), level, message };
    this.logs.push(entry);
    if (this.logs.length > 200) this.logs.shift();
    this.emit('log', entry);
  }
  setStatus(label: string, level: StatusInfo['level'] = 'ok'): void {
    this.status = { label, level };
    this.emit('status', this.status);
  }

  setCollisionMode(mode: CollisionMode): void {
    this._collisionMode = mode;
    if (mode === 'off') this.updateCollisionState([]);
    else this.updateCollisionState(collides(this.collisionBodiesAt(this.robot.q), this.collisionObstaclesAt(this.robot.q)).hits);
  }

  setMotionMode(mode: MotionMode): void {
    if (this._motionMode === mode) return;
    this._motionMode = mode;
    this.glide = null;
    this.planner.pause();
    this.cartesianPlayback?.pause();
    this.commanded = this.robot.q.slice();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.servoAccumulator = 0;
    this.emit('motion', this.motionState);
    this.setStatus('Ready', 'ok');
  }

  setSpeedOverride(value: number): string | null {
    if (!Number.isFinite(value) || value < 0.1 || value > 1) return 'Speed override must be between 0.1 and 1.0.';
    this.robot.config.speedOverride = value;
    this.emit('motion', this.motionState);
    return null;
  }

  setMotionDynamics(dynamics: MotionDynamics): string | null {
    const error = validateMotionDynamics(dynamics, this.robot.q.length);
    if (error) return error;
    this.robot.config.dynamics = {
      maxVelocity: [...dynamics.maxVelocity],
      maxAcceleration: [...dynamics.maxAcceleration],
      ...(dynamics.maxJerk ? { maxJerk: [...dynamics.maxJerk] } : {}),
    };
    this.discardCartesianPlan();
    this.emit('motion', this.motionState);
    return null;
  }

  private discardCartesianPlan(): void {
    this.cartesianPlayback?.pause();
    this.cartesianPlayback = null;
    this.currentCartesianPlan = null;
    this.emit('cartesian', null);
  }

  private emitMotion(): void {
    this.emit('motion', this.motionState);
  }

  private emitMotionTelemetry(): void {
    const qd = this.servoVelocity.slice();
    const jacobian = geometricJacobian(this.robot.fk());
    const linearVelocity = [0, 0, 0].map((row) =>
      qd.reduce((sum, velocity, joint) => sum + jacobian[row][joint] * velocity, 0));
    this.emit('motionSample', {
      time: this.motionTime,
      q: this.robot.q.slice(),
      qd,
      qdd: this.servoAcceleration.slice(),
      tcpSpeed: Math.hypot(...linearVelocity),
    });
    this.emitMotion();
  }

  private isMotionActive(): boolean {
    return this.glide !== null || this.planner.state === 'playing' || this.cartesianPlayback?.state === 'playing' ||
      this.scripted?.state === 'running' ||
      this.servoVelocity.some((velocity) => Math.abs(velocity) > 1e-8) ||
      this.commanded.some((angle, joint) => Math.abs(angle - this.robot.q[joint]) > 1e-8);
  }

  private updateMotionTelemetry(dt: number): void {
    this.motionTime += dt;
    if (!this.isMotionActive()) {
      if (this.motionTelemetryWasActive) this.emitMotionTelemetry();
      this.motionTelemetryWasActive = false;
      this.motionTelemetryElapsed = 0;
      return;
    }

    this.motionTelemetryWasActive = true;
    this.motionTelemetryElapsed += dt;
    if (this.motionTelemetryElapsed < 0.1) return;
    this.motionTelemetryElapsed = 0;
    this.emitMotionTelemetry();
  }

  /** Distance-only check (no report): used by the bisection that finds the last free configuration. */
  private isCollisionFree(q: readonly number[]): boolean {
    const bodies = this.collisionBodiesAt(q);
    const query = collisionQuery(this.robot.config, bodies, this.collisionMap);
    const engine = bodies.map((body) => body.body!);
    const distances = query.distances(engine);
    for (let k = 0; k < distances.length; k++) if (query.violates(k, distances[k], engine)) return false;
    return true;
  }

  /** The held object as a robot body rigidly fixed to the TCP (null when nothing is held). */
  attachedPayload(): AttachedPayload | null {
    const id = this.manipulation?.getAttachedObjectId() ?? null;
    if (!id) return null;
    const object = this.manipulation.getObject(id);
    if (!object?.graspTransform) return null;
    return { objectId: id, objectInTcp: object.graspTransform, shape: object.shape, size: object.size };
  }

  private collisionBodiesAt(q: readonly number[]) {
    return collisionBodies(this.robot.config, q, this.gripperOpening, this.attachedPayload());
  }

  /** Static collision world; the held object is part of the robot, not an obstacle. */
  private collisionObstaclesAt(_q?: readonly number[]): CollisionObstacle[] {
    return this.collisionMap;
  }

  /** Full static check at q against the current world (bodies, environment, objects, self). */
  checkCollisionAt(q: readonly number[] = this.robot.q) {
    return collides(this.collisionBodiesAt(q), this.collisionMap, undefined, this.robot.config);
  }

  /** Current collision world (fixtures, unheld objects, floor). */
  get collisionWorld(): readonly CollisionObstacle[] { return this.collisionMap; }

  private updateCollisionState(hits: CollisionHit[]): void {
    this.emit('collision', hits);
    if (hits.length === 0) {
      this.activeCollisionKey = null;
      if (this.status.label.startsWith('Collision')) this.setStatus('Ready', 'ok');
      return;
    }
    const key = hits.map((hit) => `${hit.jointIndex}:${hit.obstacle}`).sort().join('|');
    if (key !== this.activeCollisionKey) {
      const first = hits[0];
      const component = first.component ? ` ${first.component}` : '';
      this.log(this._collisionMode === 'warn' ? 'warn' : 'error', `Collision: J${first.jointIndex}${component} vs ${first.obstacle}.`);
      this.activeCollisionKey = key;
    }
    const first = hits[0];
    const component = first.component ? ` ${first.component}` : '';
    this.setStatus(`${this._collisionMode === 'warn' ? 'Collision warning' : 'Collision'}: J${first.jointIndex}${component} vs ${first.obstacle}`,
      this._collisionMode === 'warn' ? 'warn' : 'error');
  }

  // ---- joints -----------------------------------------------------------
  private applyAngles(q: readonly number[]): number[] {
    const desired = clampAngles(q, this.robot.limits);
    const hit = q.flatMap((angle, i) => (Math.abs(angle - desired[i]) > 1e-12 ? [i] : []));
    if (this._collisionMode !== 'off') {
      // Conservative-advancement check of the straight joint move (covers both endpoints). Contacts the
      // robot is already in do not block it, so it can always back out; they are re-reported below.
      const swept = firstCollisionOnJointSegment(
        this.robot.config, this.robot.q, desired, this.collisionMap, (q) => this.collisionBodiesAt(q),
      );
      const startContacts = this.activeCollisionKey !== null;
      const endHits = swept ? [] : startContacts ? this.checkCollisionAt(desired).hits : [];
      // Stop mode halts before the contact, so its hits are predicted; Warn mode moves into them.
      const predicted = this._collisionMode === 'stop';
      const pathHits = (swept?.hits.length ? swept.hits : endHits).map((hit) => ({ ...hit, predicted }));
      if ((swept || endHits.length) && this._collisionMode === 'stop') {
        const free = swept ? swept.qFree
          : stopAtContact(this.robot.q, desired, (candidate) => this.isCollisionFree(candidate));
        this.glide = null;
        this.planner.pause();
        this.cartesianPlayback?.pause();
        this.robot.setAngles(free);
        this.cachedSingularity = null;
        this.commanded = this.robot.q.slice();
        this.servoVelocity.fill(0);
        this.servoAcceleration.fill(0);
        this.updateCollisionState(pathHits);
        this.emit('joints', this.robot.q);
        this.emitMotion();
        return hit;
      }
      this.robot.setAngles(desired);
      this.cachedSingularity = null;
      this.updateCollisionState(pathHits);
      this.emit('joints', this.robot.q);
      return hit;
    }
    this.robot.setAngles(desired);
    this.cachedSingularity = null;
    this.updateCollisionState([]);
    this.emit('joints', this.robot.q);
    return hit;
  }

  /** Slider input is a command in realistic mode and remains immediate in Instant mode. */
  setJoint(i: number, rad: number): void {
    this.interruptScripted('Manual joint command');
    this.glide = null;
    this.cartesianPlayback?.pause();
    if (this._motionMode === 'realistic') {
      const limit = this.robot.limits[i];
      this.commanded[i] = Math.min(limit.max, Math.max(limit.min, rad));
      this.emitMotion();
      return;
    }
    const q = this.robot.q;
    q[i] = rad;
    const hit = this.applyAngles(q);
    this.commanded = this.robot.q.slice();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.emitMotion();
    if (hit.length) this.log('warn', `J${i + 1} clamped to its limit.`);
  }

  setJoints(q: readonly number[]): void {
    this.interruptScripted('Manual joint command');
    this.glide = null;
    this.cartesianPlayback?.pause();
    const hit = this.applyAngles(q);
    this.commanded = this.robot.q.slice();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.emitMotion();
    if (hit.length) this.log('warn', `Clamped to limits: ${hit.map((i) => `J${i + 1}`).join(', ')}.`);
  }

  // ---- scripted motion (automated tasks) ---------------------------------
  get scriptedMotion(): ScriptedMotion | null { return this.scripted; }

  /** Starts executing `path`; its first configuration must be the current one. Other motion is stopped. */
  startScriptedMotion(path: TimedJointPath, label: string): ScriptedMotion {
    if (path.q[0].some((angle, joint) => Math.abs(angle - this.robot.q[joint]) > 1e-6)) {
      throw new RangeError(`Scripted motion "${label}" does not start at the current configuration.`);
    }
    this.glide = null;
    this.planner.pause();
    this.cartesianPlayback?.pause();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.scripted = { label, path, state: 'running', time: 0, blocked: null };
    return this.scripted;
  }

  /** Any other motion or model change ends a scripted motion; its owner sees state 'cancelled'. */
  private interruptScripted(reason: string): void {
    const motion = this.scripted;
    if (!motion || (motion.state !== 'running' && motion.state !== 'paused')) return;
    motion.state = 'cancelled';
    motion.blocked = { q: this.robot.q.slice(), hits: [], message: `${reason} interrupted "${motion.label}".` };
    this.scripted = null;
  }

  pauseScriptedMotion(): void {
    if (this.scripted?.state !== 'running') return;
    this.scripted.state = 'paused';
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.commanded = this.robot.q.slice();
  }

  resumeScriptedMotion(): void {
    if (this.scripted?.state === 'paused') this.scripted.state = 'running';
  }

  /** Ends the scripted motion where the robot is (no motion back); a finished one is just released. */
  endScriptedMotion(): void {
    if (this.scripted && (this.scripted.state === 'running' || this.scripted.state === 'paused')) this.scripted.state = 'cancelled';
    this.scripted = null;
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.commanded = this.robot.q.slice();
  }

  /**
   * Advances the scripted path by dt (to its end in instant mode). Every knot crossed is applied in order,
   * so the executed polyline is the validated one; each step is checked as a straight joint segment.
   */
  private advanceScripted(dt: number): void {
    const motion = this.scripted!;
    if (motion.state !== 'running') {
      this.servoVelocity.fill(0);
      this.servoAcceleration.fill(0);
      return;
    }
    const path = motion.path;
    const end = this._motionMode === 'instant' ? path.duration : Math.min(path.duration, motion.time + dt);
    const stops = path.times.filter((time) => time > motion.time + 1e-12 && time < end - 1e-12);
    stops.push(end);
    for (const time of stops) {
      const q = path.sampleAt(time);
      const blocked = this.scriptedStep(q);
      if (blocked) {
        motion.state = 'blocked';
        motion.blocked = blocked;
        this.servoVelocity.fill(0);
        this.servoAcceleration.fill(0);
        this.commanded = this.robot.q.slice();
        this.log('error', blocked.message);
        this.scripted = null;
        return;
      }
      motion.time = time;
    }
    if (this._motionMode === 'instant' || motion.time >= path.duration) {
      this.servoVelocity.fill(0);
      this.servoAcceleration.fill(0);
    } else {
      const sample = path.sampleKinematicsAt(motion.time);
      this.servoVelocity = sample.qd;
      this.servoAcceleration = sample.qdd;
    }
    this.commanded = this.robot.q.slice();
    if (motion.time >= path.duration) { motion.state = 'completed'; this.scripted = null; }
  }

  /** One checked step; returns the blocking contact or null when the robot reached q. */
  private scriptedStep(q: readonly number[]): ScriptedMotion['blocked'] {
    const desired = clampAngles(q, this.robot.limits);
    const limited = q.findIndex((angle, joint) => Math.abs(angle - desired[joint]) > 1e-9);
    if (limited >= 0) return { q: this.robot.q.slice(), hits: [], message: `Scripted motion blocked: J${limited + 1} limit.` };
    const swept = firstCollisionOnJointSegment(
      this.robot.config, this.robot.q, desired, this.collisionMap, (angles) => this.collisionBodiesAt(angles),
    );
    if (swept) {
      this.robot.setAngles(swept.qFree);
      this.cachedSingularity = null;
      const hits = swept.hits.map((hit) => ({ ...hit, predicted: true }));
      this.updateCollisionState(hits);
      this.emit('joints', this.robot.q);
      const first = hits[0];
      return {
        q: this.robot.q.slice(), hits,
        message: `Scripted motion blocked: ${first ? `${first.component ?? `J${first.jointIndex}`} vs ${first.obstacle}` : 'collision'}.`,
      };
    }
    this.robot.setAngles(desired);
    this.cachedSingularity = null;
    if (this.activeCollisionKey !== null) this.updateCollisionState([]);
    this.emit('joints', this.robot.q);
    return null;
  }

  /**
   * Moves the gripper to `toPercent` with a swept check of the finger travel (fingers and pads move
   * along the closing axis by |Δ|·travel each). Stops at the last free opening when blocked.
   */
  moveGripperChecked(toPercent: number, extraAllowances: readonly ExtraAllowance[] = []): GripperMoveResult {
    const target = Math.max(0, Math.min(100, toPercent));
    if (!Number.isFinite(target)) return { ok: false, openingPercent: this.gripperOpening, hits: [] };
    const bodiesAt = (opening: number) => collisionBodies(this.robot.config, this.robot.q, opening, this.attachedPayload());
    const template = bodiesAt(this.gripperOpening);
    const query = collisionQuery(this.robot.config, template, this.collisionMap, undefined, extraAllowances);
    const result = checkGripperSweep(
      query, (opening) => bodiesAt(opening).map((body) => body.body!), this.gripperOpening, target,
      this.robot.config.visual.gripperFingerMaxTravel,
    );
    if (result.free) {
      this.setGripper(target);
      return { ok: true, openingPercent: target, hits: [] };
    }
    // Back off to the last opening certified free (bisection on the opening, 1e-3 % resolution).
    let free = this.gripperOpening, hit = result.hitPercent!;
    const isFree = (opening: number) => {
      const sample = query.decisionSample(bodiesAt(opening).map((body) => body.body!));
      return !query.sampleViolates(sample);
    };
    while (Math.abs(hit - free) > 1e-3) {
      const middle = (free + hit) / 2;
      if (isFree(middle)) free = middle; else hit = middle;
    }
    this.setGripper(free);
    const hits = result.report ? toHits(result.report.contacts).map((h) => ({ ...h, predicted: true })) : [];
    this.updateCollisionState(hits);
    return { ok: false, openingPercent: free, hits };
  }

  /**
   * Exact signed distances (m) from each finger side (finger body and its pad, whichever is closer)
   * to a named obstacle at the current configuration and opening.
   */
  fingerDistancesTo(obstacleName: string, extraAllowances: readonly ExtraAllowance[] = []): { left: number; right: number } {
    const bodies = this.collisionBodiesAt(this.robot.q);
    const query = collisionQuery(this.robot.config, bodies, this.collisionMap, undefined, extraAllowances);
    const pairs = query.exactDistances(bodies.map((body) => body.body!),
      (a, b) => b === obstacleName && /^gripper (left|right) (finger|pad)$/.test(a));
    const side = (name: string) => Math.min(Number.POSITIVE_INFINITY, ...pairs.filter((p) => p.componentA.includes(name)).map((p) => p.distance));
    return { left: side('left'), right: side('right') };
  }

  /** Read-only collision report for an arbitrary opening at the current configuration. */
  checkGripperAt(openingPercent: number, extraAllowances: readonly ExtraAllowance[] = []) {
    const bodies = collisionBodies(this.robot.config, this.robot.q, openingPercent, this.attachedPayload());
    const query = collisionQuery(this.robot.config, bodies, this.collisionMap, undefined, extraAllowances);
    return query.report(bodies.map((body) => body.body!));
  }

  setGripper(openPercent: number): void {
    const value = Math.max(0, Math.min(100, openPercent));
    if (!Number.isFinite(value)) return;
    this.gripperOpening = value;
    this.emit('gripper', value);
  }

  /** Registers a callback to update the attached object's visual mesh position from the TCP. */
  setAttachedObjectMeshUpdate(cb: (tcp: Vec3) => void): void {
    this.attachedObjectMeshUpdate = cb;
  }

  glideTo(q: readonly number[], duration = 0.8): void {
    this.interruptScripted('Manual move command');
    this.planner.pause();
    this.cartesianPlayback?.pause();
    const from = this.robot.q.slice();
    const to = this.robot.limits.map((l, i) => Math.min(l.max, Math.max(l.min, q[i])));
    const profile = this._motionMode === 'realistic'
      ? planMove(from, to, this.robot.config.dynamics, this.robot.config.speedOverride)
      : null;
    const dur = Math.max(0.05, duration, profile?.duration ?? 0);
    this.glide = { from, to, t: 0, dur, profile };
    this.commanded = to.slice();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.emitMotion();
    this.setStatus('Moving', 'busy');
  }

  stopMotion(): void {
    this.interruptScripted('Stop command');
    this.glide = null;
    this.planner.pause();
    this.cartesianPlayback?.pause();
    if (this._motionMode === 'realistic') {
      this.commanded = this.robot.q.map((angle, i) => {
        const velocity = this.servoVelocity[i];
        const brakingDistance = velocity * Math.abs(velocity) / (2 * this.robot.config.dynamics.maxAcceleration[i]);
        const limit = this.robot.limits[i];
        return Math.max(limit.min, Math.min(limit.max, angle + brakingDistance));
      });
    } else {
      this.commanded = this.robot.q.slice();
      this.servoVelocity.fill(0);
      this.servoAcceleration.fill(0);
    }
    this.emitMotion();
    this.setStatus(this._motionMode === 'realistic' ? 'Stopping' : 'Ready', this._motionMode === 'realistic' ? 'busy' : 'ok');
  }

  zeroPose(): void { this.glideTo(new Array(6).fill(0)); this.log('info', 'Moving to zero pose (q = 0).'); }
  homePose(): void { this.glideTo(this.robot.config.homeAngles); this.log('info', 'Moving to home (ready) pose.'); }
  /**
   * Glides to a random pose in the central 70 % of every joint range. With collision checking on,
   * candidates are rejected until one is collision-free and reachable by a collision-free straight
   * joint-space move (about half of the raw samples are in self- or environment contact).
   * Returns false, without moving, when no such pose is found within the sampling budget.
   */
  randomPose(seed = Date.now()): boolean {
    const r = mulberry32(seed);
    const draw = () => this.robot.limits.map((l) => l.min + (0.15 + 0.7 * r()) * (l.max - l.min));
    if (this.collisionMode === 'off') { this.glideTo(draw(), 1.0); return true; }
    let pathChecks = 0;
    for (let attempt = 0; attempt < 60 && pathChecks < 6; attempt++) {
      const q = draw();
      if (this.checkCollisionAt(q).hits.length) continue;
      pathChecks++;
      const blocked = firstCollisionOnJointSegment(
        this.robot.config, this.robot.q, q, this.collisionMap, (angles) => this.collisionBodiesAt(angles));
      if (blocked) continue;
      this.glideTo(q, 1.0);
      return true;
    }
    this.log('warn', 'Random pose: no collision-free pose with a collision-free joint path was found; the robot did not move.');
    return false;
  }

  setLimit(i: number, minRad: number, maxRad: number): string | null {
    this.interruptScripted('Joint limit change');
    if (!Number.isFinite(minRad) || !Number.isFinite(maxRad)) return 'Limits must be numbers.';
    if (minRad >= maxRad) return 'Minimum must be smaller than maximum.';
    this.discardCartesianPlan();
    this.robot.limits[i] = { min: minRad, max: maxRad };
    this.commanded[i] = Math.max(minRad, Math.min(maxRad, this.commanded[i]));
    this.robot.invalidate();
    this.cachedSingularity = null;
    this.workspace = null;
    this.emit('workspace', null);
    this.emit('config', this.robot.config);
    this.emit('joints', this.robot.q);
    this.emitMotion();
    this.updateCollisionState(this._collisionMode === 'off'
      ? []
      : collides(this.collisionBodiesAt(this.robot.q), this.collisionObstaclesAt(this.robot.q)).hits);
    const prob = this.planner.limitProblems();
    if (prob.length) this.log('warn', `Waypoints now outside limits: ${prob.join('; ')}`);
    return null;
  }

  // ---- DH / config ------------------------------------------------------
  setDH(i: number, field: DHField, value: number): string | null {
    this.interruptScripted('Robot geometry change');
    if (!Number.isFinite(value)) return 'Value must be a finite number.';
    this.robot.config.dh[i][field] = value;
    this.afterGeometryChange();
    return null;
  }

  resetConfig(): void {
    this.interruptScripted('Configuration reset');
    const fresh = createDefaultConfig();
    this.robot.setConfig(fresh);
    this.afterGeometryChange();
    this.log('info', 'Robot configuration reset to defaults.');
  }

  setEnvironment(environment: EnvironmentConfig): string | null {
    this.interruptScripted('Environment change');
    const error = validateEnvironmentConfig(environment, this.robot.config.visual.baseRadius);
    if (error) {
      this.log('warn', error);
      return error;
    }
    const config = cloneConfig(this.robot.config);
    config.environment = environment;
    this.robot.setConfig(config);
    this.afterGeometryChange();
    return null;
  }

  private afterGeometryChange(): void {
    this.glide = null;
    this.discardCartesianPlan();
    this.commanded = this.robot.q.slice();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.robot.invalidate();
    this.cachedSingularity = null;
    this.refreshManipulationCollisionMap();
    this.workspace = null;
    this.emit('workspace', null);
    this.emit('config', this.robot.config);
    this.emit('joints', this.robot.q);
    this.emitMotion();
    this.updateCollisionState(this._collisionMode === 'off'
      ? []
      : collides(this.collisionBodiesAt(this.robot.q), this.collisionObstaclesAt(this.robot.q)).hits);
  }

  /** Rebuild runtime obstacles at object commit/attachment state transitions. */
  private refreshManipulationCollisionMap(): void {
    // The held object is excluded here (null position) and checked as a robot body instead.
    this.collisionMap = getObstacles(
      this.robot.config,
      this.manipulation?.getObjects() ?? [],
      this.manipulation?.getAttachedObjectId() ?? null,
      null,
    );
    if (this.robot && this._collisionMode !== 'off') {
      this.updateCollisionState(collides(this.collisionBodiesAt(this.robot.q), this.collisionObstaclesAt(this.robot.q)).hits);
    }
  }

  /** Rebuilds runtime collision obstacles after a committed manipulation-object edit. */
  refreshManipulationObjects(): void {
    this.refreshManipulationCollisionMap();
  }

  // ---- inverse kinematics ----------------------------------------------
  setIKTarget(t: IKTarget): void {
    this.ikTarget = { position: [...t.position], rpy: { ...t.rpy } };
    this.emit('target', this.ikTarget);
  }

  currentPoseAsTarget(): IKTarget {
    const fk = this.robot.fk();
    return { position: [...fk.position], rpy: { ...fk.rpy } };
  }

  runIK(target: IKTarget, partial: Partial<IKOptions> = {}): SimIKResult {
    this.setStatus('Solving IK…', 'busy');
    this.ikOptions = { ...this.ikOptions, ...partial };
    this.ikTarget = { position: [...target.position], rpy: { ...target.rpy } };
    const solved = solveIK(this.robot.dh, this.robot.limits, target, this.robot.q, {
      ...this.ikOptions,
      extraSeeds: [this.robot.config.homeAngles],
    });
    const filtered = this._collisionMode === 'off'
      ? { ...solved, collisionRejected: 0 }
      : filterIKCollisions(solved, (q) => this.isCollisionFree(q));
    const annotate = (solution: IKSolution): SimIKSolution => ({
      ...solution,
      singularityLevel: analyzeSingularity(this.robot.dh, solution.q, this.robot.config.singularity).level,
    });
    const res: SimIKResult = {
      ...filtered,
      solutions: filtered.solutions.map(annotate),
      best: filtered.best ? annotate(filtered.best) : null,
    };
    this.ikResult = res;
    this.emit('target', this.ikTarget);
    this.emit('ik', res);
    const lvl = res.status === 'converged' ? 'info' : res.status === 'failed' ? 'warn' : 'error';
    this.log(lvl, `IK (${this.ikOptions.mode}): ${res.message}`);
    if (res.best?.singularityLevel === 'near' || res.best?.singularityLevel === 'singular') {
      this.log('warn', `Best IK solution is ${res.best.singularityLevel} to a singularity.`);
    }
    this.setStatus(
      res.status === 'converged' ? 'IK converged' : res.status === 'failed' ? 'IK failed' : 'Target unreachable',
      res.status === 'converged' ? 'ok' : res.status === 'failed' ? 'warn' : 'error',
    );
    return res;
  }

  applySolution(sol: IKSolution): void {
    this.glideTo(sol.q, 0.9);
    this.log('info', `Applied IK solution (${sol.converged ? 'converged' : 'best attempt, NOT converged'}).`);
  }

  // ---- trajectory ---------------------------------------------------------
  planCartesian(path: CartesianPath, settings?: CartesianMotionSettings): CartesianPlanner {
    const planner = new CartesianPlanner(this.robot.config, path, this.robot.q, {
      settings,
      collisionEnabled: this._collisionMode !== 'off',
      obstacles: this.collisionMap,
      bodiesAt: (q) => this.collisionBodiesAt(q),
    });
    this.cartesianPlayback?.pause();
    this.currentCartesianPlan = planner;
    this.cartesianPlayback = null;
    this.setStatus('Planning Cartesian path', 'busy');
    this.emit('cartesian', planner);
    this.log('info', 'Cartesian path planning started; the current simulation pose is unchanged.');
    return planner;
  }

  cancelCartesianPlan(): void {
    if (!this.currentCartesianPlan || this.currentCartesianPlan.status !== 'planning') return;
    this.currentCartesianPlan.cancel();
    this.emit('cartesian', this.currentCartesianPlan);
    this.setStatus('Cartesian planning cancelled', 'warn');
  }

  clearCartesianPlan(): void {
    this.discardCartesianPlan();
    this.setStatus('Ready', 'ok');
  }

  playCartesian(): void {
    this.interruptScripted('Cartesian playback');
    const plan = this.currentCartesianPlan;
    const timedPath = plan?.timedPath;
    if (!plan || plan.status !== 'ok' || !timedPath) {
      this.log('error', 'Cannot play: the Cartesian plan is not complete and valid.');
      this.setStatus('Cartesian plan is not playable', 'error');
      return;
    }
    if (this.robot.q.some((value, joint) =>
      Math.abs(value - timedPath.q[0][joint]) > this.robot.config.cartesian.startJointTolerance)) {
      this.log('error', 'Cannot play: the robot pose changed after planning. Plan again from the current pose.');
      this.setStatus('Cartesian plan start pose is stale', 'warn');
      return;
    }
    this.glide = null;
    this.planner.pause();
    this.cartesianPlayback = timedPath;
    timedPath.onChange = () => this.emit('cartesian', this.currentCartesianPlan);
    timedPath.play();
    this.applyAngles(timedPath.sampleAt(0));
    this.commanded = this.robot.q.slice();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    if (plan.hasSingularityWarning) {
      this.log('warn', 'Cartesian plan contains near-singular samples; review the reported minimum manipulability before playback.');
    }
    this.setStatus('Cartesian path playing', 'busy');
    this.emit('cartesian', plan);
  }

  pauseCartesian(): void {
    this.cartesianPlayback?.pause();
    this.commanded = this.robot.q.slice();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.setStatus('Cartesian path paused', 'warn');
  }

  resumeCartesian(): void {
    this.interruptScripted('Cartesian playback');
    if (!this.cartesianPlayback || this.cartesianPlayback.state !== 'paused') return;
    this.planner.pause();
    this.cartesianPlayback.resume();
    this.setStatus('Cartesian path playing', 'busy');
  }

  resetCartesian(): void {
    const q = this.cartesianPlayback?.reset();
    if (q) {
      this.applyAngles(q);
      this.servoVelocity.fill(0);
      this.servoAcceleration.fill(0);
      this.commanded = this.robot.q.slice();
    }
    this.setStatus('Ready', 'ok');
  }

  addWaypointFromCurrent(): void {
    const r = this.planner.addWaypoint(this.robot.q);
    if (!r.ok) this.log('error', r.error ?? 'Could not add waypoint.');
    else this.log('info', `Waypoint added (${this.planner.waypoints.length} total).`);
  }

  addWaypointFromIK(target: IKTarget): boolean {
    const res = this.runIK(target);
    if (res.status !== 'converged' || !res.best) { this.log('error', 'Waypoint not added: IK did not converge.'); return false; }
    this.planner.addWaypoint(res.best.q);
    return true;
  }

  playTrajectory(): void {
    this.interruptScripted('Trajectory playback');
    this.glide = null;
    this.cartesianPlayback?.pause();
    const first = this.planner.state === 'idle' || this.planner.state === 'finished';
    if (this._collisionMode !== 'off') {
      // planMove drives all joints with one synchronized scalar profile, so each segment is the straight
      // joint-space line between its waypoints; conservative advancement checks it exactly.
      for (let segment = 0; segment < this.planner.waypoints.length - 1; segment++) {
        const qa = this.planner.waypoints[segment].q, qb = this.planner.waypoints[segment + 1].q;
        const start = collides(this.collisionBodiesAt(qa), this.collisionMap, undefined, this.robot.config);
        const swept = start.colliding ? null
          : firstCollisionOnJointSegment(this.robot.config, qa, qb, this.collisionMap, (q) => this.collisionBodiesAt(q));
        const hits = start.colliding ? start.hits : swept?.hits ?? [];
        if (hits.length) {
          const hit = hits[0];
          const at = start.colliding ? 'start' : `${((swept!.t) * 100).toFixed(1)} %`;
          const message = `Trajectory blocked: segment ${segment + 1}, J${hit.jointIndex} ${hit.component ?? ''} vs ${hit.obstacle} (predicted at ${at} of the segment).`;
          this.planner.reset();
          this.updateCollisionState(hits.map((h) => ({ ...h, predicted: true, segment: segment + 1 })));
          this.log('error', message);
          this.setStatus('Trajectory collision', 'error');
          return;
        }
      }
    }
    const r = this.planner.play();
    if (!r.ok) { this.log('error', r.error ?? 'Cannot play.'); this.setStatus('Trajectory error', 'error'); return; }
    if (first && this.planner.waypoints.length) {
      this.applyAngles(this.planner.waypoints[0].q);
      if (this.planner.state !== 'playing') return;
    }
    this.setStatus('Trajectory playing', 'busy');
  }
  pauseTrajectory(): void { this.planner.pause(); this.setStatus('Trajectory paused', 'warn'); }
  resumeTrajectory(): void { this.planner.resume(); this.setStatus('Trajectory playing', 'busy'); }
  resetTrajectory(): void {
    this.cartesianPlayback?.pause();
    const q = this.planner.reset();
    if (q) this.applyAngles(q);
    if (!this.status.label.startsWith('Collision')) this.setStatus('Ready', 'ok');
  }

  /** End-effector path of the planned trajectory (for display). */
  trajectoryPath(samplesPerSegment = 30): Vec3[] {
    const T = this.planner.totalDuration;
    if (this.planner.waypoints.length < 2 || T <= 0) return [];
    const n = samplesPerSegment * (this.planner.waypoints.length - 1);
    const pts: Vec3[] = [];
    for (let i = 0; i <= n; i++) {
      const q = this.planner.sampleAt((i / n) * T);
      if (q) pts.push(forwardKinematics(this.robot.dh, q).position);
    }
    return pts;
  }

  // ---- workspace ----------------------------------------------------------
  generateWorkspace(count: number): WorkspaceSamples {
    this.setStatus('Sampling workspace…', 'busy');
    this.workspace = sampleWorkspace(this.robot.dh, this.robot.limits, count);
    this.emit('workspace', this.workspace);
    this.log('info', `Workspace sampled: ${count} random configurations (approximation, not an analytic boundary).`);
    this.setStatus('Ready', 'ok');
    return this.workspace;
  }

  checkTarget(p: Vec3): WorkspaceCheck | null {
    if (!this.workspace) return null;
    const r = checkAgainstWorkspace(this.workspace, p);
    return { ...r, voxel: this.workspace.voxelSize };
  }

  // ---- frame update -------------------------------------------------------
  tick(dt: number): void {
    if (this.currentCartesianPlan?.status === 'planning') {
      const previousStatus = this.currentCartesianPlan.status;
      this.currentCartesianPlan.step(this.currentCartesianPlan.pointsPerFrame);
      this.emit('cartesian', this.currentCartesianPlan);
      if (previousStatus === 'planning' && this.currentCartesianPlan.status !== 'planning') {
        if (this.currentCartesianPlan.status === 'ok') {
          this.setStatus('Cartesian path planned', 'ok');
          if (this.currentCartesianPlan.hasSingularityWarning) {
            this.log('warn', 'Cartesian plan contains near-singular samples; review its quality report before playback.');
          } else {
            this.log('info', 'Cartesian path planning completed.');
          }
        } else {
          this.setStatus(`Cartesian planning ${this.currentCartesianPlan.status}`, 'error');
          this.log('error', this.currentCartesianPlan.failureMessage ?? `Cartesian planning ${this.currentCartesianPlan.status}.`);
        }
      }
    }
    if (this.glide) {
      const g = this.glide;
      g.t += dt;
      const u = Math.min(1, g.t / g.dur);
      if (g.profile) {
        const timeScale = g.profile.duration > 0 ? g.profile.duration / g.dur : 0;
        const sample = g.profile.sample(g.t * timeScale);
        this.servoVelocity = sample.qd.map((value) => value * timeScale);
        this.servoAcceleration = sample.qdd.map((value) => value * timeScale * timeScale);
        this.applyAngles(sample.q);
      } else {
        const s = u * u * (3 - 2 * u);
        const sd = 6 * u * (1 - u) / g.dur;
        const sdd = 6 * (1 - 2 * u) / (g.dur * g.dur);
        this.servoVelocity = g.from.map((value, i) => (g.to[i] - value) * sd);
        this.servoAcceleration = g.from.map((value, i) => (g.to[i] - value) * sdd);
        this.applyAngles(g.from.map((v, i) => v + (g.to[i] - v) * s));
      }
      if (u >= 1 && this.glide === g) {
        this.glide = null;
        this.servoVelocity.fill(0);
        this.servoAcceleration.fill(0);
        this.setStatus('Ready', 'ok');
      }
    }
    if (this.planner.state === 'playing') {
      this.planner.advance(dt);
      const sample = this.planner.sampleKinematicsAt(this.planner.time);
      if (sample) {
        this.applyAngles(sample.q);
        this.servoVelocity = sample.qd;
        this.servoAcceleration = sample.qdd;
      }
      this.emit('trajectory', null);
      if (this.planner.isFinished()) { this.setStatus('Trajectory finished', 'ok'); this.log('info', 'Trajectory finished.'); }
    } else if (this.cartesianPlayback?.state === 'playing') {
      const q = this.cartesianPlayback.advance(dt);
      if (q) {
        this.applyAngles(q);
        const collisionStopped = this.robot.q.some((value, joint) => Math.abs(value - q[joint]) > 1e-8);
        if (collisionStopped) {
          this.cartesianPlayback.pause();
          this.servoVelocity.fill(0);
          this.servoAcceleration.fill(0);
        } else {
          const sample = this.cartesianPlayback.sampleKinematicsAt(this.cartesianPlayback.time);
          this.servoVelocity = sample.qd;
          this.servoAcceleration = sample.qdd;
        }
        this.commanded = this.robot.q.slice();
        if (this.cartesianPlayback.time >= this.cartesianPlayback.duration) {
          this.servoVelocity.fill(0);
          this.servoAcceleration.fill(0);
          this.setStatus('Cartesian path finished', 'ok');
          this.log('info', 'Cartesian path finished.');
        }
      }
      this.emit('cartesian', this.currentCartesianPlan);
    } else if (this.scripted) {
      this.advanceScripted(dt);
    } else if (!this.glide && this._motionMode === 'realistic') {
      const step = 1 / 240;
      this.servoAccumulator += dt;
      while (this.servoAccumulator >= step) {
        const sample = stepServo(this.robot.q, this.servoVelocity, this.commanded, this.robot.config.dynamics, step);
        this.servoVelocity = sample.qd;
        this.servoAcceleration = sample.qdd;
        this.applyAngles(sample.q);
        if (this.robot.q.some((value, i) => Math.abs(value - sample.q[i]) > 1e-10)) {
          this.commanded = this.robot.q.slice();
          this.servoVelocity.fill(0);
          this.servoAcceleration.fill(0);
        }
        this.servoAccumulator -= step;
      }
      if (this.status.label === 'Stopping' &&
          this.commanded.every((value, i) => Math.abs(value - this.robot.q[i]) < 1e-8) &&
          this.servoVelocity.every((value) => Math.abs(value) < 1e-8)) this.setStatus('Ready', 'ok');
    } else if (!this.glide) {
      this.servoVelocity.fill(0);
      this.servoAcceleration.fill(0);
    }
    // ---- Manipulation (pick-and-place) -------------------------------------
    this.manipulation.tick(dt);
    // Keep the held object's pose synced with the TCP (the only place it is written while held).
    this.manipulation.syncAttachedObject();
    const attached = this.manipulation.getAttachedObjectPosition();
    if (attached && this.attachedObjectMeshUpdate) {
      this.attachedObjectMeshUpdate(attached);
    }
    this.updateMotionTelemetry(dt);
  }

  /** Re-export for UI formatting convenience. */
  static deg = toDeg;
  static cloneConfig = cloneConfig;
}
