import { Robot } from './Robot';
import { Emitter } from './Emitter';
import { EnvironmentConfig, RobotConfig, createDefaultConfig, cloneConfig, validateEnvironmentConfig } from './RobotConfig';
import { CollisionHit, CollisionObstacle, collides, collisionBodies, getObstacles, stopAtContact } from './Collision';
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
import { MotionDynamics, MotionPlan, MotionSample, planMove, stepServo, validateMotionDynamics } from '../trajectory/MotionProfile';

export interface StatusInfo { label: string; level: 'ok' | 'busy' | 'warn' | 'error' }
export interface LogEntry { time: number; level: 'info' | 'warn' | 'error'; message: string }
export type CollisionMode = 'stop' | 'warn' | 'off';
export interface SimIKResult extends IKResult { collisionRejected: number }
export type MotionMode = 'realistic' | 'instant';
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
      message: `No valid solution: all ${collisionRejected} converged solutions collide with the table`,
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
  private gripperOpening = 70;
  private collisionMap: CollisionObstacle[];
  private _collisionMode: CollisionMode = 'stop';
  private activeCollisionKey: string | null = null;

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
    const fk = this.robot.fk();
    const defaultPosition = presetPositions(this.robot.config).find((preset) => preset.id === 'front')?.position ?? fk.position;
    this.ikTarget = { position: [...defaultPosition], rpy: { ...fk.rpy } };
  }

  get q(): number[] { return this.robot.q; }
  get fk(): FKResult { return this.robot.fk(); }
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
  }

  setMotionMode(mode: MotionMode): void {
    if (this._motionMode === mode) return;
    this._motionMode = mode;
    this.glide = null;
    this.planner.pause();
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
    this.emit('motion', this.motionState);
    return null;
  }

  private emitMotion(): void {
    this.emit('motion', this.motionState);
  }

  private emitMotionTelemetry(dt: number): void {
    const qd = this.servoVelocity.slice();
    const jacobian = geometricJacobian(this.robot.fk());
    const linearVelocity = [0, 0, 0].map((row) =>
      qd.reduce((sum, velocity, joint) => sum + jacobian[row][joint] * velocity, 0));
    this.motionTime += dt;
    this.emit('motionSample', {
      time: this.motionTime,
      q: this.robot.q.slice(),
      qd,
      qdd: this.servoAcceleration.slice(),
      tcpSpeed: Math.hypot(...linearVelocity),
    });
    this.emitMotion();
  }

  private isCollisionFree(q: readonly number[]): boolean {
    return !collides(collisionBodies(this.robot.config, q), this.collisionMap).colliding;
  }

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
      this.log(this._collisionMode === 'warn' ? 'warn' : 'error', `Collision: J${first.jointIndex} vs ${first.obstacle}.`);
      this.activeCollisionKey = key;
    }
    const first = hits[0];
    this.setStatus(`${this._collisionMode === 'warn' ? 'Collision warning' : 'Collision'}: J${first.jointIndex} vs ${first.obstacle}`,
      this._collisionMode === 'warn' ? 'warn' : 'error');
  }

  // ---- joints -----------------------------------------------------------
  private applyAngles(q: readonly number[]): number[] {
    const desired = clampAngles(q, this.robot.limits);
    const hit = q.flatMap((angle, i) => (Math.abs(angle - desired[i]) > 1e-12 ? [i] : []));
    if (this._collisionMode !== 'off') {
      const result = collides(collisionBodies(this.robot.config, desired), this.collisionMap);
      if (result.colliding && this._collisionMode === 'stop') {
        const free = stopAtContact(this.robot.q, desired, (candidate) => this.isCollisionFree(candidate));
        this.glide = null;
        this.planner.pause();
        this.robot.setAngles(free);
        this.commanded = this.robot.q.slice();
        this.servoVelocity.fill(0);
        this.servoAcceleration.fill(0);
        this.updateCollisionState(result.hits);
        this.emit('joints', this.robot.q);
        this.emitMotion();
        return hit;
      }
      this.robot.setAngles(desired);
      this.updateCollisionState(result.hits);
      this.emit('joints', this.robot.q);
      return hit;
    }
    this.robot.setAngles(desired);
    this.updateCollisionState([]);
    this.emit('joints', this.robot.q);
    return hit;
  }

  /** Slider input is a command in realistic mode and remains immediate in Instant mode. */
  setJoint(i: number, rad: number): void {
    this.glide = null;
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
    this.glide = null;
    const hit = this.applyAngles(q);
    this.commanded = this.robot.q.slice();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.emitMotion();
    if (hit.length) this.log('warn', `Clamped to limits: ${hit.map((i) => `J${i + 1}`).join(', ')}.`);
  }

  setGripper(openPercent: number): void {
    const value = Math.max(0, Math.min(100, openPercent));
    if (!Number.isFinite(value)) return;
    this.gripperOpening = value;
    this.emit('gripper', value);
  }

  glideTo(q: readonly number[], duration = 0.8): void {
    this.planner.pause();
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
    this.glide = null;
    this.planner.pause();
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
  randomPose(seed = Date.now()): void {
    const r = mulberry32(seed);
    this.glideTo(this.robot.limits.map((l) => l.min + (0.15 + 0.7 * r()) * (l.max - l.min)), 1.0);
  }

  setLimit(i: number, minRad: number, maxRad: number): string | null {
    if (!Number.isFinite(minRad) || !Number.isFinite(maxRad)) return 'Limits must be numbers.';
    if (minRad >= maxRad) return 'Minimum must be smaller than maximum.';
    this.robot.limits[i] = { min: minRad, max: maxRad };
    this.commanded[i] = Math.max(minRad, Math.min(maxRad, this.commanded[i]));
    this.robot.invalidate();
    this.workspace = null;
    this.emit('workspace', null);
    this.emit('config', this.robot.config);
    this.emit('joints', this.robot.q);
    this.emitMotion();
    this.updateCollisionState(this._collisionMode === 'off'
      ? []
      : collides(collisionBodies(this.robot.config, this.robot.q), this.collisionMap).hits);
    const prob = this.planner.limitProblems();
    if (prob.length) this.log('warn', `Waypoints now outside limits: ${prob.join('; ')}`);
    return null;
  }

  // ---- DH / config ------------------------------------------------------
  setDH(i: number, field: DHField, value: number): string | null {
    if (!Number.isFinite(value)) return 'Value must be a finite number.';
    this.robot.config.dh[i][field] = value;
    this.afterGeometryChange();
    return null;
  }

  resetConfig(): void {
    const fresh = createDefaultConfig();
    this.robot.setConfig(fresh);
    this.afterGeometryChange();
    this.log('info', 'Robot configuration reset to defaults.');
  }

  setEnvironment(environment: EnvironmentConfig): string | null {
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
    this.commanded = this.robot.q.slice();
    this.servoVelocity.fill(0);
    this.servoAcceleration.fill(0);
    this.robot.invalidate();
    this.collisionMap = getObstacles(this.robot.config);
    this.workspace = null;
    this.emit('workspace', null);
    this.emit('config', this.robot.config);
    this.emit('joints', this.robot.q);
    this.emitMotion();
    this.updateCollisionState(this._collisionMode === 'off'
      ? []
      : collides(collisionBodies(this.robot.config, this.robot.q), this.collisionMap).hits);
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
    const res = this._collisionMode === 'off'
      ? { ...solved, collisionRejected: 0 }
      : filterIKCollisions(solved, (q) => this.isCollisionFree(q));
    this.ikResult = res;
    this.emit('target', this.ikTarget);
    this.emit('ik', res);
    const lvl = res.status === 'converged' ? 'info' : res.status === 'failed' ? 'warn' : 'error';
    this.log(lvl, `IK (${this.ikOptions.mode}): ${res.message}`);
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
    this.glide = null;
    const first = this.planner.state === 'idle' || this.planner.state === 'finished';
    if (this._collisionMode !== 'off') {
      let segmentStart = 0;
      for (let segment = 0; segment < this.planner.waypoints.length - 1; segment++) {
        const segmentDuration = this.planner.getSegmentDuration(segment);
        for (let sample = 0; sample <= 60; sample++) {
          const time = segmentStart + (sample / 60) * segmentDuration;
          const q = this.planner.sampleAt(time);
          if (!q) continue;
          const result = collides(collisionBodies(this.robot.config, q), this.collisionMap);
          if (result.colliding) {
            const hit = result.hits[0];
            const message = `Trajectory blocked: segment ${segment + 1}, J${hit.jointIndex} vs ${hit.obstacle}.`;
            this.planner.reset();
            this.updateCollisionState(result.hits);
            this.log('error', message);
            this.setStatus('Trajectory collision', 'error');
            return;
          }
        }
        segmentStart += segmentDuration;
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
    this.emitMotionTelemetry(dt);
  }

  /** Re-export for UI formatting convenience. */
  static deg = toDeg;
  static cloneConfig = cloneConfig;
}
