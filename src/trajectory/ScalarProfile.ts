import { MotionPlan, planMove } from './MotionProfile';

export interface ScalarSample {
  distance: number;
  velocity: number;
  acceleration: number;
}

/** Arc-length profile built with the same acceleration-limited trapezoid used by joint motion. */
export class ScalarProfile {
  readonly duration: number;
  readonly maxSpeed: number;
  readonly maxAcceleration: number;
  private readonly profile: MotionPlan;

  constructor(readonly length: number, maxSpeed: number, maxAcceleration: number) {
    if (!Number.isFinite(length) || length <= 0) throw new RangeError('Path length must be positive and finite.');
    if (!Number.isFinite(maxSpeed) || maxSpeed <= 0 ||
        !Number.isFinite(maxAcceleration) || maxAcceleration <= 0) {
      throw new RangeError('Cartesian speed and acceleration must be positive and finite.');
    }
    this.maxSpeed = maxSpeed;
    this.maxAcceleration = maxAcceleration;
    this.profile = planMove(
      [0],
      [length],
      { maxVelocity: [maxSpeed], maxAcceleration: [maxAcceleration] },
    );
    this.duration = this.profile.duration;
  }

  sample(time: number): ScalarSample {
    if (!Number.isFinite(time)) throw new RangeError('Profile time must be finite.');
    const sample = this.profile.sample(time);
    return {
      distance: sample.q[0],
      velocity: sample.qd[0],
      acceleration: sample.qdd[0],
    };
  }

  /** Inverts the monotone distance profile using bounded binary search. */
  timeAtDistance(distance: number): number {
    if (!Number.isFinite(distance)) throw new RangeError('Path distance must be finite.');
    const target = Math.max(0, Math.min(this.length, distance));
    if (target === 0) return 0;
    if (target === this.length) return this.duration;
    let low = 0, high = this.duration;
    for (let iteration = 0; iteration < 56; iteration++) {
      const middle = (low + high) / 2;
      if (this.sample(middle).distance < target) low = middle;
      else high = middle;
    }
    return (low + high) / 2;
  }
}
