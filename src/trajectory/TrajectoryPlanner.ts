import { JointLimit, clampAngles, violations } from '../kinematics/Limits';
import { MotionDynamics, MotionPlan, MotionSample, planMove } from './MotionProfile';

export interface Waypoint { id: number; name: string; q: number[] }
export type Easing = 'linear' | 'smooth' | 'profiled';
export type PlayState = 'idle' | 'playing' | 'paused' | 'finished';

/** Smooth (quintic) easing: zero velocity and acceleration at both ends. */
export const ease = (u: number, kind: Exclude<Easing, 'profiled'>): number => {
  const x = Math.min(1, Math.max(0, u));
  return kind === 'linear' ? x : x * x * x * (x * (6 * x - 15) + 10);
};

/** Joint-space trajectory through waypoints with a fixed duration per segment. */
export class TrajectoryPlanner {
  waypoints: Waypoint[] = [];
  segmentDuration = 2;
  easing: Easing = 'smooth';
  loop = false;
  state: PlayState = 'idle';
  time = 0;
  onChange: () => void = () => {};
  private nextId = 1;

  constructor(
    private limits: () => JointLimit[],
    private motion?: () => { dynamics: MotionDynamics; speed: number },
  ) {}

  get totalDuration(): number {
    return this.waypoints.slice(0, -1).reduce((total, _, index) => total + this.getSegmentDuration(index), 0);
  }
  isFinished(): boolean { return this.state === 'finished'; }
  get progress(): number { return this.totalDuration > 0 ? Math.min(1, this.time / this.totalDuration) : 0; }

  addWaypoint(q: readonly number[], name?: string): { ok: boolean; error?: string } {
    const bad = violations(q, this.limits());
    if (bad.length) return { ok: false, error: `Waypoint violates joint limits of ${bad.map((i) => `J${i + 1}`).join(', ')}.` };
    const id = this.nextId++;
    this.waypoints.push({ id, name: name ?? `WP${id}`, q: q.slice() });
    this.stop();
    return { ok: true };
  }

  updateWaypoint(id: number, q: readonly number[]): { ok: boolean; error?: string } {
    const bad = violations(q, this.limits());
    if (bad.length) return { ok: false, error: `Waypoint violates joint limits of ${bad.map((i) => `J${i + 1}`).join(', ')}.` };
    const w = this.waypoints.find((x) => x.id === id);
    if (w) w.q = q.slice();
    this.stop();
    return { ok: !!w };
  }

  removeWaypoint(id: number): void { this.waypoints = this.waypoints.filter((w) => w.id !== id); this.stop(); }
  moveWaypoint(id: number, delta: number): void {
    const i = this.waypoints.findIndex((w) => w.id === id);
    const j = i + delta;
    if (i < 0 || j < 0 || j >= this.waypoints.length) return;
    [this.waypoints[i], this.waypoints[j]] = [this.waypoints[j], this.waypoints[i]];
    this.stop();
  }
  clear(): void { this.waypoints = []; this.stop(); }

  setSegmentDuration(s: number): void { if (s > 0.05) { this.segmentDuration = s; this.time = Math.min(this.time, this.totalDuration); this.onChange(); } }

  private profiledSegment(index: number): MotionPlan {
    if (!this.motion) throw new Error('Profiled easing requires motion dynamics.');
    const settings = this.motion();
    return planMove(
      this.waypoints[index].q,
      this.waypoints[index + 1].q,
      settings.dynamics,
      settings.speed,
    );
  }

  private profiledSegmentDuration(index: number): number {
    return Math.max(this.segmentDuration, this.profiledSegment(index).duration);
  }

  private smoothSegmentDuration(index: number): number {
    let duration = this.segmentDuration;
    if (!this.motion) return duration;
    const { dynamics, speed } = this.motion();
    const from = this.waypoints[index].q, to = this.waypoints[index + 1].q;
    for (let joint = 0; joint < from.length; joint++) {
      const distance = Math.abs(to[joint] - from[joint]);
      if (distance === 0) continue;
      duration = Math.max(
        duration,
        1.875 * distance / (dynamics.maxVelocity[joint] * speed),
        Math.sqrt(5.773502691896258 * distance / (dynamics.maxAcceleration[joint] * speed ** 2)),
      );
      if (dynamics.maxJerk) {
        duration = Math.max(duration, Math.cbrt(60 * distance / (dynamics.maxJerk[joint] * speed ** 3)));
      }
    }
    return duration;
  }

  getSegmentDuration(index: number): number {
    if (index < 0 || index >= this.waypoints.length - 1) throw new RangeError('Segment index is out of range.');
    if (this.easing === 'profiled') return this.profiledSegmentDuration(index);
    if (this.easing === 'smooth') return this.smoothSegmentDuration(index);
    return this.motion ? this.profiledSegmentDuration(index) : this.segmentDuration;
  }

  /** Joint position, velocity and acceleration at time t, with endpoints clamped. */
  sampleKinematicsAt(t: number): MotionSample | null {
    const n = this.waypoints.length;
    if (n === 0) return null;
    if (n === 1) return {
      q: this.waypoints[0].q.slice(),
      qd: this.waypoints[0].q.map(() => 0),
      qdd: this.waypoints[0].q.map(() => 0),
    };
    const T = this.totalDuration;
    const tt = Math.min(T, Math.max(0, t));
    let seg = 0, segmentStart = 0;
    while (seg < n - 2) {
      const duration = this.getSegmentDuration(seg);
      if (tt <= segmentStart + duration) break;
      segmentStart += duration;
      seg++;
    }
    const segmentDuration = this.getSegmentDuration(seg);
    const localTime = Math.min(segmentDuration, Math.max(0, tt - segmentStart));
    if (this.easing === 'profiled' || (this.easing === 'linear' && this.motion)) {
      const profile = this.profiledSegment(seg);
      const timeScale = profile.duration > 0 ? profile.duration / segmentDuration : 0;
      const sample = profile.sample(localTime * timeScale);
      return {
        q: clampAngles(sample.q, this.limits()),
        qd: sample.qd.map((value) => value * timeScale),
        qdd: sample.qdd.map((value) => value * timeScale * timeScale),
      };
    }
    const u = segmentDuration > 0 ? localTime / segmentDuration : 1;
    const s = ease(u, this.easing);
    const sd = this.easing === 'linear' ? 1 : 30 * u * u * (1 - u) * (1 - u);
    const sdd = this.easing === 'linear' ? 0 : 60 * u * (1 - u) * (1 - 2 * u);
    const a = this.waypoints[seg].q, b = this.waypoints[seg + 1].q;
    const delta = a.map((value, i) => b[i] - value);
    return {
      q: clampAngles(a.map((value, i) => value + delta[i] * s), this.limits()),
      qd: delta.map((value) => value * sd / segmentDuration),
      qdd: delta.map((value) => value * sdd / (segmentDuration * segmentDuration)),
    };
  }
  /** Pure sampling of the joint vector at time t (clamped to limits). */
  sampleAt(t: number): number[] | null {
    return this.sampleKinematicsAt(t)?.q ?? null;
  }

  /** Waypoints that violate the *current* limits (e.g. after the limits were edited). */
  limitProblems(): string[] {
    return this.waypoints.flatMap((w) => {
      const bad = violations(w.q, this.limits());
      return bad.length ? [`${w.name}: outside limits of ${bad.map((i) => `J${i + 1}`).join(', ')}`] : [];
    });
  }

  play(): { ok: boolean; error?: string } {
    if (this.waypoints.length < 2) return { ok: false, error: 'Add at least two waypoints.' };
    if (this.limitProblems().length) return { ok: false, error: 'Some waypoints violate the current joint limits.' };
    if (this.state === 'idle' || this.state === 'finished') this.time = 0;
    this.state = 'playing';
    this.onChange();
    return { ok: true };
  }
  pause(): void { if (this.state === 'playing') { this.state = 'paused'; this.onChange(); } }
  resume(): void { if (this.state === 'paused') { this.state = 'playing'; this.onChange(); } }
  /** Stops and rewinds. Returns the first waypoint (the pose to move to), if any. */
  reset(): number[] | null { this.stop(); return this.waypoints.length ? this.waypoints[0].q.slice() : null; }
  private stop(): void { this.state = 'idle'; this.time = 0; this.onChange(); }

  /** Advances time by dt seconds and returns the new joint vector (or null if not playing). */
  advance(dt: number): number[] | null {
    if (this.state !== 'playing') return null;
    this.time += dt;
    const T = this.totalDuration;
    if (this.time >= T) {
      if (this.loop) this.time = T > 0 ? this.time % T : 0;
      else { this.time = T; this.state = 'finished'; }
    }
    return this.sampleAt(this.time);
  }
}
