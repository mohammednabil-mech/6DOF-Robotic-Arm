import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { planMove, stepServo, validateMotionDynamics } from '../src/trajectory/MotionProfile';
import { TrajectoryPlanner } from '../src/trajectory/TrajectoryPlanner';

const dynamics = createDefaultConfig().dynamics;

describe('synchronized motion profiles', () => {
  it('respects velocity and acceleration limits and finishes every joint together', () => {
    const from = [0, 0, 0, 0, 0, 0];
    const to = [2, 0.25, -1.2, 0.5, 0, -2];
    const plan = planMove(from, to, dynamics);
    expect(plan.sample(0).q).toEqual(from);
    expect(plan.sample(plan.duration).q).toEqual(to);
    expect(plan.sample(plan.duration).qd).toEqual(to.map(() => 0));
    for (let t = 0; t <= plan.duration; t += 0.002) {
      const sample = plan.sample(t);
      sample.qd.forEach((value, i) => expect(Math.abs(value)).toBeLessThanOrEqual(dynamics.maxVelocity[i] + 1e-9));
      sample.qdd.forEach((value, i) => expect(Math.abs(value)).toBeLessThanOrEqual(dynamics.maxAcceleration[i] + 1e-9));
    }
    expect(plan.sample(plan.duration * 0.5).q[0]).toBeGreaterThan(0);
    expect(plan.sample(plan.duration * 0.5).q[1]).toBeGreaterThan(0);
    expect(plan.sample(plan.duration * 0.5).q[3]).toBeGreaterThan(0);
  });

  it('handles triangular and zero-length moves', () => {
    const short = planMove([0], [0.001], { maxVelocity: [2], maxAcceleration: [4] });
    expect(short.duration).toBeCloseTo(2 * Math.sqrt(0.001 / 4));
    expect(short.sample(short.duration / 2).qd[0]).toBeGreaterThan(0);
    const still = planMove([1, 2], [1, 2], { maxVelocity: [1, 1], maxAcceleration: [1, 1] });
    expect(still.duration).toBe(0);
    expect(still.sample(0)).toEqual({ q: [1, 2], qd: [0, 0], qdd: [0, 0] });
  });

  it('scales duration inversely with speed override', () => {
    const target = [1, -0.5];
    const full = planMove([0, 0], target, { maxVelocity: [1, 2], maxAcceleration: [2, 3] }, 1);
    const slow = planMove([0, 0], target, { maxVelocity: [1, 2], maxAcceleration: [2, 3] }, 0.4);
    expect(slow.duration).toBeCloseTo(full.duration / 0.4, 10);
  });

  it('uses a jerk-bounded S-curve when jerk limits are configured', () => {
    const limits = { maxVelocity: [2], maxAcceleration: [4], maxJerk: [20] };
    const plan = planMove([0], [1], limits);
    let previousAcceleration = plan.sample(0).qdd[0];
    const dt = 0.001;
    for (let t = dt; t <= plan.duration; t += dt) {
      const sample = plan.sample(t);
      expect(Math.abs(sample.qd[0])).toBeLessThanOrEqual(2 + 1e-9);
      expect(Math.abs(sample.qdd[0])).toBeLessThanOrEqual(4 + 1e-9);
      expect(Math.abs((sample.qdd[0] - previousAcceleration) / dt)).toBeLessThanOrEqual(20 + 1e-5);
      previousAcceleration = sample.qdd[0];
    }
  });

  it('validates dynamics vectors', () => {
    expect(validateMotionDynamics(dynamics, 6)).toBeNull();
    expect(validateMotionDynamics({ maxVelocity: [1], maxAcceleration: [1] }, 6)).toContain('6');
  });
});

describe('joint trajectory timing respects configured limits', () => {
  const config = createDefaultConfig();
  const makePlanner = (easing: 'smooth' | 'linear' | 'profiled'): TrajectoryPlanner => {
    const planner = new TrajectoryPlanner(() => config.limits, () => ({ dynamics: config.dynamics, speed: 1 }));
    planner.easing = easing;
    planner.segmentDuration = 0.1;
    planner.addWaypoint([0, 0, 0, 0, 0, 0]);
    planner.addWaypoint([1, -0.6, 0.4, -0.25, 0.15, 0.8]);
    return planner;
  };

  for (const easing of ['smooth', 'linear', 'profiled'] as const) {
    it(`${easing} interpolation stretches duration to meet joint velocity and acceleration bounds`, () => {
      const planner = makePlanner(easing);
      const duration = planner.getSegmentDuration(0);
      expect(duration).toBeGreaterThan(0.1);
      let previous = planner.sampleKinematicsAt(0)!;
      const steps = 1000;
      for (let index = 1; index <= steps; index++) {
        const sample = planner.sampleKinematicsAt(duration * index / steps)!;
        sample.qd.forEach((value, joint) =>
          expect(Math.abs(value)).toBeLessThanOrEqual(config.dynamics.maxVelocity[joint] + 1e-8));
        sample.qdd.forEach((value, joint) =>
          expect(Math.abs(value)).toBeLessThanOrEqual(config.dynamics.maxAcceleration[joint] + 1e-8));
        previous = sample;
      }
      expect(previous.q).toEqual([1, -0.6, 0.4, -0.25, 0.15, 0.8]);
      expect(previous.qd.every((value) => Math.abs(value) < 1e-12)).toBe(true);
    });
  }

  it('linear timing keeps every sample on the straight joint-space segment', () => {
    const planner = makePlanner('linear');
    const duration = planner.getSegmentDuration(0);
    for (let index = 1; index < 20; index++) {
      const q = planner.sampleAt(duration * index / 20)!;
      expect(q[1] / -0.6).toBeCloseTo(q[0], 8);
      expect(q[2] / 0.4).toBeCloseTo(q[0], 8);
    }
  });
});
describe('acceleration-limited servo follower', () => {
  it('respects velocity and acceleration limits and converges to the command', () => {
    const dt = 1 / 240;
    const servoDynamics = {
      maxVelocity: dynamics.maxVelocity.slice(0, 2),
      maxAcceleration: dynamics.maxAcceleration.slice(0, 2),
    };
    let q = [0, 0], qd = [0, 0];
    const command = [1, -0.4];
    let sample = { q, qd, qdd: [0, 0] };
    for (let i = 0; i < 5000; i++) {
      sample = stepServo(q, qd, command, servoDynamics, dt);
      sample.qd.forEach((value, j) => expect(Math.abs(value)).toBeLessThanOrEqual(servoDynamics.maxVelocity[j] + 1e-9));
      sample.qdd.forEach((value, j) => expect(Math.abs(value)).toBeLessThanOrEqual(servoDynamics.maxAcceleration[j] + 1e-8));
      q = sample.q;
      qd = sample.qd;
    }
    expect(q[0]).toBeCloseTo(command[0], 3);
    expect(q[1]).toBeCloseTo(command[1], 3);
    expect(qd).toEqual([0, 0]);
  });
});
