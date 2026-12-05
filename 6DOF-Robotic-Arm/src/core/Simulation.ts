import { Robot } from './Robot';
import { Emitter } from './Emitter';
import { RobotConfig, createDefaultConfig, cloneConfig } from './RobotConfig';
import { DHField } from '../kinematics/DHParameters';
import { FKResult } from '../kinematics/ForwardKinematics';
import { IKOptions, IKResult, IKSolution, IKTarget, defaultIKOptions, solveIK } from '../kinematics/InverseKinematics';
import { WorkspaceSamples, checkAgainstWorkspace, sampleWorkspace } from '../kinematics/WorkspaceSampler';
import { TrajectoryPlanner } from '../trajectory/TrajectoryPlanner';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { Vec3, toDeg } from '../kinematics/Transformation';
import { mulberry32 } from '../math/LinearAlgebra';

export interface StatusInfo { label: string; level: 'ok' | 'busy' | 'warn' | 'error' }
export interface LogEntry { time: number; level: 'info' | 'warn' | 'error'; message: string }

export interface SimEvents {
  joints: number[];
  gripper: number;
  config: RobotConfig;
  ik: IKResult | null;
  target: IKTarget;
  trajectory: null;
  workspace: WorkspaceSamples | null;
  status: StatusInfo;
  log: LogEntry;
}

export interface WorkspaceCheck { inside: boolean; nearest: number; voxel: number }

/** Central application state: robot, IK, trajectory, workspace. No rendering code lives here. */
export class Simulation extends Emitter<SimEvents> {
  readonly robot: Robot;
  readonly planner: TrajectoryPlanner;
  ikOptions: IKOptions = defaultIKOptions();
  ikResult: IKResult | null = null;
  ikTarget: IKTarget;
  workspace: WorkspaceSamples | null = null;
  status: StatusInfo = { label: 'Ready', level: 'ok' };
  readonly logs: LogEntry[] = [];
  private glide: { from: number[]; to: number[]; t: number; dur: number } | null = null;
  private gripperOpening = 70;

  constructor(config: RobotConfig = createDefaultConfig()) {
    super();
    this.robot = new Robot(config);
    this.planner = new TrajectoryPlanner(() => this.robot.limits);
    this.planner.onChange = () => this.emit('trajectory', null);
    const fk = this.robot.fk();
    this.ikTarget = { position: [...fk.position], rpy: { ...fk.rpy } };
  }

  get q(): number[] { return this.robot.q; }
  get fk(): FKResult { return this.robot.fk(); }
  get config(): RobotConfig { return this.robot.config; }
  get gripper(): number { return this.gripperOpening; }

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

  // ---- joints -----------------------------------------------------------
  private applyAngles(q: readonly number[]): number[] {
    const hit = this.robot.setAngles(q);
    this.emit('joints', this.robot.q);
    return hit;
  }

  /** Immediate set (user dragging a slider). Cancels any glide; does not stop a running trajectory. */
  setJoint(i: number, rad: number): void {
    this.glide = null;
    const q = this.robot.q;
    q[i] = rad;
    const hit = this.applyAngles(q);
    if (hit.length) this.log('warn', `J${i + 1} clamped to its limit.`);
  }

  setJoints(q: readonly number[]): void {
    this.glide = null;
    const hit = this.applyAngles(q);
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
    this.glide = { from: this.robot.q, to: this.robot.limits.map((l, i) => Math.min(l.max, Math.max(l.min, q[i]))), t: 0, dur: Math.max(0.05, duration) };
    this.setStatus('Moving', 'busy');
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
    this.robot.invalidate();
    this.workspace = null;
    this.emit('workspace', null);
    this.emit('config', this.robot.config);
    this.emit('joints', this.robot.q);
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

  private afterGeometryChange(): void {
    this.robot.invalidate();
    this.workspace = null;
    this.emit('workspace', null);
    this.emit('config', this.robot.config);
    this.emit('joints', this.robot.q);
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

  runIK(target: IKTarget, partial: Partial<IKOptions> = {}): IKResult {
    this.setStatus('Solving IK…', 'busy');
    this.ikOptions = { ...this.ikOptions, ...partial };
    this.ikTarget = { position: [...target.position], rpy: { ...target.rpy } };
    const res = solveIK(this.robot.dh, this.robot.limits, target, this.robot.q, {
      ...this.ikOptions,
      extraSeeds: [this.robot.config.homeAngles],
    });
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
    const r = this.planner.play();
    if (!r.ok) { this.log('error', r.error ?? 'Cannot play.'); this.setStatus('Trajectory error', 'error'); return; }
    if (first && this.planner.waypoints.length) this.applyAngles(this.planner.waypoints[0].q);
    this.setStatus('Trajectory playing', 'busy');
  }
  pauseTrajectory(): void { this.planner.pause(); this.setStatus('Trajectory paused', 'warn'); }
  resumeTrajectory(): void { this.planner.resume(); this.setStatus('Trajectory playing', 'busy'); }
  resetTrajectory(): void {
    const q = this.planner.reset();
    if (q) this.applyAngles(q);
    this.setStatus('Ready', 'ok');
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
      const s = u * u * (3 - 2 * u);
      this.applyAngles(g.from.map((v, i) => v + (g.to[i] - v) * s));
      if (u >= 1) { this.glide = null; this.setStatus('Ready', 'ok'); }
    }
    if (this.planner.state === 'playing') {
      const q = this.planner.advance(dt);
      if (q) this.applyAngles(q);
      this.emit('trajectory', null);
      if (this.planner.isFinished()) { this.setStatus('Trajectory finished', 'ok'); this.log('info', 'Trajectory finished.'); }
    }
  }

  /** Re-export for UI formatting convenience. */
  static deg = toDeg;
  static cloneConfig = cloneConfig;
}
