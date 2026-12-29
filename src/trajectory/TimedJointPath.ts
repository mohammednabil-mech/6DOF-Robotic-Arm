import { MotionPlan, MotionSample } from './MotionProfile';

export type TimedPathState = 'idle' | 'playing' | 'paused' | 'finished';

export class TimedJointPath {
  state: TimedPathState = 'idle';
  time = 0;
  onChange: () => void = () => {};
  readonly times: number[];
  readonly q: number[][];
  readonly duration: number;
  private readonly profiles: readonly MotionPlan[] | null;

  constructor(times: readonly number[], configurations: readonly (readonly number[])[], profiles?: readonly MotionPlan[]) {
    if (times.length < 2 || configurations.length !== times.length ||
        times.some((value, index) => !Number.isFinite(value) || (index === 0 ? Math.abs(value) > 1e-12 : value <= times[index - 1]))) {
      throw new RangeError('Timed path needs at least two finite, strictly increasing times starting at zero.');
    }
    const jointCount = configurations[0].length;
    if (jointCount === 0 || configurations.some((angles) =>
      angles.length !== jointCount || angles.some((angle) => !Number.isFinite(angle)))) {
      throw new RangeError('Timed path configurations must be nonempty finite vectors of equal length.');
    }
    if (profiles && (profiles.length !== configurations.length - 1 || profiles.some((profile) => !Number.isFinite(profile.duration) || profile.duration < 0))) {
      throw new RangeError('Timed path motion profiles must match its segments and have finite nonnegative durations.');
    }
    this.times = [...times];
    this.q = configurations.map((angles) => [...angles]);
    this.duration = this.times[this.times.length - 1];
    this.profiles = profiles ?? null;
  }

  get progress(): number {
    return this.duration > 0 ? Math.min(1, this.time / this.duration) : 0;
  }

  sampleKinematicsAt(time: number): MotionSample {
    if (!Number.isFinite(time)) throw new RangeError('Timed path sample time must be finite.');
    const t = Math.max(0, Math.min(this.duration, time));
    if (t <= 0 || t >= this.duration) {
      const q = t <= 0 ? this.q[0] : this.q[this.q.length - 1];
      return { q: [...q], qd: q.map(() => 0), qdd: q.map(() => 0) };
    }
    let low = 0, high = this.times.length - 1;
    while (high - low > 1) {
      const middle = Math.floor((low + high) / 2);
      if (this.times[middle] <= t) low = middle;
      else high = middle;
    }
    const segmentDuration = this.times[high] - this.times[low];
    const localTime = t - this.times[low];
    const profile = this.profiles?.[low];
    if (profile) {
      const timeScale = profile.duration > 0 ? profile.duration / segmentDuration : 0;
      const sample = profile.sample(localTime * timeScale);
      return {
        q: sample.q,
        qd: sample.qd.map((value) => value * timeScale),
        qdd: sample.qdd.map((value) => value * timeScale * timeScale),
      };
    }
    const amount = localTime / segmentDuration;
    const a = this.q[low], b = this.q[high];
    return {
      q: a.map((value, index) => value + amount * (b[index] - value)),
      qd: a.map((value, index) => (b[index] - value) / segmentDuration),
      qdd: a.map(() => 0),
    };
  }

  sampleAt(time: number): number[] { return this.sampleKinematicsAt(time).q; }
  play(): { ok: boolean; error?: string } {
    if (this.state === 'idle' || this.state === 'finished') this.time = 0;
    this.state = 'playing';
    this.onChange();
    return { ok: true };
  }

  pause(): void {
    if (this.state !== 'playing') return;
    this.state = 'paused';
    this.onChange();
  }

  resume(): void {
    if (this.state !== 'paused') return;
    this.state = 'playing';
    this.onChange();
  }

  reset(): number[] {
    this.state = 'idle';
    this.time = 0;
    this.onChange();
    return [...this.q[0]];
  }

  advance(deltaTime: number): number[] | null {
    if (!Number.isFinite(deltaTime) || deltaTime < 0) throw new RangeError('Time step must be finite and nonnegative.');
    if (this.state !== 'playing') return null;
    this.time += deltaTime;
    if (this.time >= this.duration) {
      this.time = this.duration;
      this.state = 'finished';
    }
    this.onChange();
    return this.sampleAt(this.time);
  }
}
