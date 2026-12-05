import { JointLimit, clampAngles, violations } from '../kinematics/Limits';

export interface Waypoint { id: number; name: string; q: number[] }
export type Easing = 'linear' | 'smooth';
export type PlayState = 'idle' | 'playing' | 'paused' | 'finished';

/** Smooth (quintic) easing: zero velocity and acceleration at both ends. */
export const ease = (u: number, kind: Easing): number => {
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

  constructor(private limits: () => JointLimit[]) {}

  get totalDuration(): number { return Math.max(0, this.waypoints.length - 1) * this.segmentDuration; }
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

  /** Pure sampling of the joint vector at time t (clamped to limits). */
  sampleAt(t: number): number[] | null {
    const n = this.waypoints.length;
    if (n === 0) return null;
    if (n === 1) return this.waypoints[0].q.slice();
    const T = this.totalDuration;
    const tt = Math.min(T, Math.max(0, t));
    let seg = Math.floor(tt / this.segmentDuration);
    if (seg >= n - 1) seg = n - 2;
    const u = (tt - seg * this.segmentDuration) / this.segmentDuration;
    const s = ease(u, this.easing);
    const a = this.waypoints[seg].q, b = this.waypoints[seg + 1].q;
    return clampAngles(a.map((v, i) => v + (b[i] - v) * s), this.limits());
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
