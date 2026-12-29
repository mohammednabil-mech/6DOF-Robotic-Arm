import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { Simulation } from '../src/core/Simulation';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { maxReach } from '../src/kinematics/InverseKinematics';
import { rpyToRotation, norm3, sub3 } from '../src/kinematics/Transformation';
import { CartesianPlanner, maxJointJumpBetween, retimeCartesianSamples } from '../src/trajectory/CartesianPlanner';
import { createHorizontalCirclePath, createLinePath } from '../src/trajectory/CartesianPath';
import { ScalarProfile } from '../src/trajectory/ScalarProfile';

function finishPlanning(planner: CartesianPlanner): void {
  let guard = 0;
  while (planner.status === 'planning' && guard++ < 1000) planner.step(25);
  expect(planner.status).not.toBe('planning');
}

describe('Cartesian planner', () => {
  it('detects large branch jumps and retimes synthetic joint changes', () => {
    expect(maxJointJumpBetween([0, -0.1], [0.2, 0.4])).toBeCloseTo(0.5, 12);
    expect(() => maxJointJumpBetween([0], [0, 1])).toThrow(/equal/);
    const profile = new ScalarProfile(0.1, 0.2, 1);
    const samples = [
      { s: 0, q: [0, 0] },
      { s: 0.05, q: [0.01, 0] },
      { s: 0.1, q: [0.61, 0] },
    ];
    const timing = retimeCartesianSamples(samples, profile, [1, 1]);
    expect(timing.times[0]).toBe(0);
    expect(timing.times[2]).toBeGreaterThan(profile.duration);
    expect(timing.segmentDurations[1]).toBeCloseTo(0.6, 10);
    expect(timing.slowdownFactor).toBeGreaterThan(1);
  });

  it('with acceleration limits, keeps the commanded arc-length trapezoid unless a joint limit forces one uniform slowdown', () => {
    const profile = new ScalarProfile(0.1, 0.25, 1);
    const n = 21;
    const line = (gain: number) => Array.from({ length: n }, (_, i) => ({ s: (0.1 * i) / (n - 1), q: [gain * (0.1 * i) / (n - 1), 0] }));
    // 1 rad/m joint gain: joint speed ≤ 0.25 rad/s, well inside the limits → exact profile timing.
    const free = retimeCartesianSamples(line(1), profile, [1, 1], [10, 10]);
    expect(free.slowdownFactor).toBeCloseTo(1, 12);
    line(1).forEach((sample, i) => expect(free.times[i]).toBeCloseTo(profile.timeAtDistance(sample.s), 12));
    // 20 rad/m gain: unit-scale joint speed 5 rad/s > 1 rad/s → uniform factor of at least 5.
    const bound = retimeCartesianSamples(line(20), profile, [1, 1], [10, 10]);
    expect(bound.slowdownFactor).toBeGreaterThanOrEqual(5 - 1e-9);
    const ratio = bound.times[n - 1] / free.times[n - 1];
    bound.times.forEach((time, i) => expect(time).toBeCloseTo(free.times[i] * ratio, 12));
    for (let i = 0; i + 1 < n; i++) {
      const v = (20 * (line(1)[i + 1].s - line(1)[i].s)) / bound.segmentDurations[i];
      expect(v).toBeLessThanOrEqual(1 + 1e-9);
    }
  });

  it('plays a planned line at the commanded TCP speed (FK finite differences, sample-resolution tolerance)', () => {
    const config = createDefaultConfig();
    const start = forwardKinematics(config.dh, config.homeAngles);
    const end: [number, number, number] = [start.position[0] - 0.1, start.position[1] + 0.15, start.position[2] - 0.05];
    const planner = new CartesianPlanner(config, createLinePath(start.position, end, { startRotation: rpyToRotation(start.rpy) }), config.homeAngles, { collisionEnabled: false });
    finishPlanning(planner);
    expect(planner.status).toBe('ok');
    const timed = planner.timedPath!;
    let peak = 0;
    const dt = 1e-3;
    let previous = forwardKinematics(config.dh, timed.sampleAt(0)).position;
    for (let t = dt; t <= timed.duration + 1e-12; t += dt) {
      const p = forwardKinematics(config.dh, timed.sampleAt(t)).position;
      peak = Math.max(peak, norm3(sub3(p, previous)) / dt);
      previous = p;
    }
    expect(planner.retiming!.slowdownFactor).toBeCloseTo(1, 9);
    expect(timed.duration).toBeCloseTo(planner.scalarProfile.duration, 9);
    expect(peak).toBeGreaterThan(0.95 * config.cartesian.maxSpeed);
    expect(peak).toBeLessThanOrEqual(1.01 * config.cartesian.maxSpeed);
  });

  it('plans a short held-orientation line and measures FK residual and joint interpolation deviation', () => {
    const config = createDefaultConfig();
    const q = [0.2, -0.4, 0.75, 0.3, -0.62, 0.5];
    const start = forwardKinematics(config.dh, q);
    const path = createLinePath(start.position, [start.position[0], start.position[1] + 0.015, start.position[2]], {
      startRotation: rpyToRotation(start.rpy),
      currentPose: { position: start.position, rotation: rpyToRotation(start.rpy) },
    });
    const planner = new CartesianPlanner(config, path, q, { collisionEnabled: false });
    while (planner.status === 'planning') planner.step(3);
    expect(planner.status).toBe('ok');
    expect(planner.samples.length).toBeGreaterThan(2);
    for (const sample of planner.samples) {
      const actual = forwardKinematics(config.dh, sample.q).position;
      expect(norm3(sub3(actual, sample.pose.position))).toBeLessThanOrEqual(config.cartesian.positionTolerance + 1e-8);
    }
    expect(planner.quality?.maxIkPositionError).toBeLessThanOrEqual(config.cartesian.positionTolerance);
    expect(planner.quality?.maxPathDeviation).toBeGreaterThanOrEqual(0);
    expect(planner.comparisonPath).toHaveLength(planner.samples.length);
    expect(planner.timedPath).not.toBeNull();
    const timed = planner.timedPath!;
    for (let time = 0; time <= timed.duration; time += Math.min(0.001, timed.duration / 500)) {
      const sample = timed.sampleKinematicsAt(time);
      sample.qd.forEach((value, joint) =>
        expect(Math.abs(value)).toBeLessThanOrEqual(config.dynamics.maxVelocity[joint] + 1e-8));
      sample.qdd.forEach((value, joint) =>
        expect(Math.abs(value)).toBeLessThanOrEqual(config.dynamics.maxAcceleration[joint] + 1e-8));
    }
    expect(timed.duration).toBeGreaterThan(0);
    console.info('[Cartesian line quality]', {
      maxResidual: planner.quality?.maxIkPositionError,
      maxDeviation: planner.quality?.maxPathDeviation,
    });
  });

  it('plans a horizontal circle with warm-started solutions', () => {
    const config = createDefaultConfig();
    const q = config.homeAngles;
    const start = forwardKinematics(config.dh, q);
    const radius = 0.015;
    const path = createHorizontalCirclePath(
      [start.position[0] - radius, start.position[1], start.position[2]],
      radius,
      {
        startRotation: rpyToRotation(start.rpy),
        currentPose: { position: start.position, rotation: rpyToRotation(start.rpy) },
      },
    );
    const planner = new CartesianPlanner(config, path, q, { collisionEnabled: false });
    finishPlanning(planner);
    expect(planner.status).toBe('ok');
    expect(planner.samples[0].q).toEqual(q);
    expect(planner.samples[planner.samples.length - 1].positionError).toBeLessThan(config.cartesian.positionTolerance);
  });

  it('reports an honestly beyond-reach failure at the corresponding sampled point', () => {
    const config = createDefaultConfig();
    const q = config.homeAngles;
    const start = forwardKinematics(config.dh, q);
    const radialDistance = norm3(start.position);
    const end = start.position.map((value) => value + value / radialDistance * 1.6) as [number, number, number];
    const path = createLinePath(start.position, end, {
      startRotation: rpyToRotation(start.rpy),
      currentPose: { position: start.position, rotation: rpyToRotation(start.rpy) },
      orientationMode: 'free',
    });
    const planner = new CartesianPlanner(config, path, q, { collisionEnabled: false });
    finishPlanning(planner);
    expect(planner.status).toBe('unreachable');
    expect(planner.failureIndex).not.toBeNull();
    expect(planner.failureIndex! / (planner.totalSamples - 1)).toBeGreaterThan(0.05);
    expect(planner.failureIndex! / (planner.totalSamples - 1)).toBeLessThan(0.5);
    const failureDistance = norm3(planner.failurePoint!);
    if (failureDistance > maxReach(config.dh)) {
      expect(planner.failureMessage).toMatch(/Beyond the rigorous reach bound/);
    } else {
      expect(planner.failureMessage).toMatch(/does not prove/);
    }
  });

  it('marks colliding sampled poses and planning alone leaves simulation state unchanged', () => {
    const config = createDefaultConfig();
    const sim = new Simulation(config);
    const q = sim.q.slice();
    const start = sim.fk;
    const path = createLinePath(start.position, [start.position[0], start.position[1] + 0.005, start.position[2]], {
      startRotation: rpyToRotation(start.rpy),
      currentPose: { position: start.position, rotation: rpyToRotation(start.rpy) },
    });
    sim.planner.addWaypoint(q);
    sim.planner.addWaypoint(q.map((value, index) => value + (index === 0 ? 0.01 : 0)));
    const targetBefore = JSON.stringify(sim.ikTarget);
    const waypointsBefore = JSON.stringify(sim.planner.waypoints);
    const planner = new CartesianPlanner(config, path, q, { collisionEnabled: false });
    finishPlanning(planner);
    expect(sim.q).toEqual(q);
    expect(JSON.stringify(sim.ikTarget)).toBe(targetBefore);
    expect(JSON.stringify(sim.planner.waypoints)).toBe(waypointsBefore);

    const obstacleConfig = createDefaultConfig();
    const obstaclePose = forwardKinematics(obstacleConfig.dh, obstacleConfig.homeAngles);
    obstacleConfig.environment.objects.push({
      id: 'planner-test-obstacle',
      shape: 'box',
      size: [0.4, 0.4, 0.4],
      position: [...obstaclePose.position],
      color: '#000000',
    });
    const obstaclePath = createLinePath(
      obstaclePose.position,
      [obstaclePose.position[0], obstaclePose.position[1] + 0.005, obstaclePose.position[2]],
      { startRotation: rpyToRotation(obstaclePose.rpy) },
    );
    const colliding = new CartesianPlanner(obstacleConfig, obstaclePath, obstacleConfig.homeAngles);
    expect(colliding.step(1)).toBe('collision');
    expect(colliding.samples[0].collision).toBe(true);
  });
});
