/**
 * Phase 3 — workspace sampling, interpolation, time parameterisation and motion-limit validation.
 */
import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { maxReach } from '../src/kinematics/InverseKinematics';
import { checkAgainstWorkspace, sampleWorkspace } from '../src/kinematics/WorkspaceSampler';
import { ease, TrajectoryPlanner } from '../src/trajectory/TrajectoryPlanner';
import { planMove, stepServo } from '../src/trajectory/MotionProfile';
import { createLinePath } from '../src/trajectory/CartesianPath';
import { CartesianPlanner } from '../src/trajectory/CartesianPlanner';
import { rotationOf } from '../src/kinematics/Transformation';
import { lcg, norm, pos, rotationAngle, mm, tr, rot, sub } from './phase3Reference';

const config = createDefaultConfig();
const { dh, limits, dynamics } = config;
const rand = lcg(2718);
const randomQ = () => limits.map((l) => l.min + rand() * (l.max - l.min));

describe('Phase 3 · workspace sampler (Monte-Carlo approximation, not an exact workspace)', () => {
  it('every sample is an FK position of an in-limit joint vector: inside the rigorous reach bound', () => {
    const ws = sampleWorkspace(dh, limits, 20000, 3);
    expect(ws.maxRadius).toBeLessThanOrEqual(maxReach(dh));
    for (let i = 0; i < ws.count; i++) {
      expect(Math.hypot(ws.points[3 * i], ws.points[3 * i + 1], ws.points[3 * i + 2])).toBeLessThanOrEqual(maxReach(dh) + 1e-6);
    }
    // Deterministic for a seed (reproducible), different for another seed.
    expect(sampleWorkspace(dh, limits, 500, 3).points).toEqual(sampleWorkspace(dh, limits, 500, 3).points);
    expect(sampleWorkspace(dh, limits, 500, 4).points).not.toEqual(sampleWorkspace(dh, limits, 500, 3).points);
  });

  it('reports membership only for voxels that contain a sample; sampled points themselves are inside', () => {
    const ws = sampleWorkspace(dh, limits, 5000, 5);
    for (let i = 0; i < ws.count; i += 50) {
      expect(checkAgainstWorkspace(ws, [ws.points[3 * i], ws.points[3 * i + 1], ws.points[3 * i + 2]]).inside).toBe(true);
    }
    expect(checkAgainstWorkspace(ws, [2, 2, 2]).inside).toBe(false);
  });

  // Defect found in Phase 3: voxel keys packed each index into 10 bits (offset 512), so any sample with
  // |coordinate| ≥ 512·voxelSize overflowed into the neighbouring field and aliased a distant voxel.
  it('voxel keys do not alias for small voxels: a point 1 m below the reach envelope is not "inside"', () => {
    const voxel = 0.002;
    const ws = sampleWorkspace(dh, limits, 40000, 7, voxel);
    let high = -1;
    for (let i = 0; i < ws.count; i++) if (ws.points[3 * i + 2] >= 512 * voxel + 0.005) { high = i; break; }
    expect(high).toBeGreaterThanOrEqual(0);
    const alias: [number, number, number] = [ws.points[3 * high], ws.points[3 * high + 1] + voxel, ws.points[3 * high + 2] - 1024 * voxel];
    const check = checkAgainstWorkspace(ws, alias);
    expect(check.nearest).toBeGreaterThan(0.3);
    expect(check.inside).toBe(false);
  });

  it('rejects voxel sizes whose index range cannot be represented', () => {
    expect(() => sampleWorkspace(dh, limits, 10, 1, 1e-6)).toThrow(RangeError);
  });
});

describe('Phase 3 · interpolation and boundary conditions', () => {
  it('quintic easing s(u) = 10u³ − 15u⁴ + 6u⁵: s(0)=0, s(1)=1, s′ = s″ = 0 at both ends, monotone', () => {
    const d = 1e-5;
    const s = (u: number) => ease(u, 'smooth');
    expect(s(0)).toBe(0);
    expect(s(1)).toBe(1);
    for (const u of [0, 1]) {
      const at = Math.min(1 - 2 * d, Math.max(2 * d, u));
      expect(Math.abs((s(at + d) - s(at - d)) / (2 * d))).toBeLessThan(1e-3);
    }
    for (let u = 0; u < 1; u += 0.01) expect(s(u + 0.01)).toBeGreaterThanOrEqual(s(u));
    // Peak |s′| = 1.875 at u = ½ and peak |s″| = 10/√3 at u = ½ ± √3/6: the constants used for durations.
    expect(30 * 0.25 * 0.25).toBeCloseTo(1.875, 15);
    const u = 0.5 - Math.sqrt(3) / 6;
    expect(Math.abs(60 * u - 180 * u * u + 120 * u ** 3)).toBeCloseTo(5.773502691896258, 12);
  });

  it('planMove (trapezoid, no jerk limit): synchronised straight joint line, rest-to-rest, within v/a limits', () => {
    for (let k = 0; k < 50; k++) {
      const q0 = randomQ(), q1 = randomQ();
      const plan = planMove(q0, q1, dynamics, 1);
      const delta = q1.map((v, i) => v - q0[i]);
      expect(plan.sample(0).qd.every((v) => v === 0)).toBe(true);
      expect(plan.sample(plan.duration).q).toEqual(q1);
      for (let step = 0; step <= 400; step++) {
        const t = (plan.duration * step) / 400;
        const s = plan.sample(t);
        for (let j = 0; j < 6; j++) {
          expect(Math.abs(s.qd[j])).toBeLessThanOrEqual(dynamics.maxVelocity[j] * (1 + 1e-12));
          expect(Math.abs(s.qdd[j])).toBeLessThanOrEqual(dynamics.maxAcceleration[j] * (1 + 1e-12));
        }
        // On the straight joint-space segment: q(t) − q0 = σ(t)·Δ with one σ for all joints.
        const sigma = (s.q[0] - q0[0]) / delta[0];
        for (let j = 1; j < 6; j++) expect(Math.abs(s.q[j] - q0[j] - sigma * delta[j])).toBeLessThan(1e-12);
      }
      // The limiting joint actually reaches its velocity or acceleration limit (time-optimal for this profile).
      const peaks = [0, 1, 2, 3, 4, 5].map((j) => Math.max(...Array.from({ length: 401 }, (_, i) => Math.abs(plan.sample(plan.duration * i / 400).qd[j]) / dynamics.maxVelocity[j])));
      const accelPeaks = [0, 1, 2, 3, 4, 5].map((j) => Math.max(...Array.from({ length: 401 }, (_, i) => Math.abs(plan.sample(plan.duration * i / 400).qdd[j]) / dynamics.maxAcceleration[j])));
      expect(Math.max(...peaks, ...accelPeaks)).toBeGreaterThan(0.99);
    }
  });

  it('reported velocity and acceleration are the derivatives of the reported position (planMove and jerk-limited quintic)', () => {
    const q0 = [0, 0.2, -0.3, 0.5, 0.1, -1], q1 = [1, -0.4, 0.6, -0.5, 0.9, 2];
    const jerk = { ...dynamics, maxJerk: dynamics.maxAcceleration.map((a) => 10 * a) };
    for (const dyn of [dynamics, jerk]) {
      const plan = planMove(q0, q1, dyn, 0.7);
      const h = 1e-6;
      for (let step = 1; step < 50; step++) {
        const t = (plan.duration * step) / 50;
        const s = plan.sample(t), p = plan.sample(t + h), m = plan.sample(t - h);
        for (let j = 0; j < 6; j++) {
          expect(Math.abs((p.q[j] - m.q[j]) / (2 * h) - s.qd[j])).toBeLessThan(1e-5);
          expect(Math.abs((p.qd[j] - m.qd[j]) / (2 * h) - s.qdd[j])).toBeLessThan(1e-2 * Math.max(1, Math.abs(s.qdd[j])));
        }
      }
      if (dyn.maxJerk) {
        // Quintic S-curve: jerk |q‴| = 60·|Δ|/T³ at the ends must not exceed the jerk limit.
        for (let j = 0; j < 6; j++) expect(60 * Math.abs(q1[j] - q0[j]) / plan.duration ** 3).toBeLessThanOrEqual(dyn.maxJerk![j] * 0.7 ** 3 * (1 + 1e-12));
      }
    }
  });

  it('TrajectoryPlanner "smooth": C² within segments, stops at each waypoint, segment durations respect v/a limits', () => {
    const planner = new TrajectoryPlanner(() => limits, () => ({ dynamics, speed: 1 }));
    planner.segmentDuration = 0.1; // deliberately too short: limits must stretch it
    const wps = [config.homeAngles, randomQ(), randomQ(), randomQ()];
    wps.forEach((q) => planner.addWaypoint(q));
    planner.easing = 'smooth';
    let t = 0;
    for (let seg = 0; seg < wps.length - 1; seg++) {
      const T = planner.getSegmentDuration(seg);
      const boundary = planner.sampleKinematicsAt(t)!;
      expect(boundary.q.map((v, i) => Math.abs(v - wps[seg][i])).every((e) => e < 1e-12)).toBe(true);
      expect(boundary.qd.every((v) => Math.abs(v) < 1e-12)).toBe(true);
      for (let i = 1; i < 200; i++) {
        const s = planner.sampleKinematicsAt(t + (T * i) / 200)!;
        for (let j = 0; j < 6; j++) {
          expect(Math.abs(s.qd[j])).toBeLessThanOrEqual(dynamics.maxVelocity[j] * (1 + 1e-9));
          expect(Math.abs(s.qdd[j])).toBeLessThanOrEqual(dynamics.maxAcceleration[j] * (1 + 1e-9));
          expect(s.q[j]).toBeGreaterThanOrEqual(limits[j].min);
          expect(s.q[j]).toBeLessThanOrEqual(limits[j].max);
        }
      }
      t += T;
    }
  });

  it('TrajectoryPlanner "linear" without dynamics is only C⁰: velocity jumps at interior waypoints (documented)', () => {
    const planner = new TrajectoryPlanner(() => limits);
    planner.easing = 'linear';
    planner.addWaypoint([0, 0, 0, 0, 0, 0]);
    planner.addWaypoint([0.5, 0, 0, 0, 0, 0]);
    planner.addWaypoint([0.5, 0.5, 0, 0, 0, 0]);
    const T = planner.getSegmentDuration(0);
    const before = planner.sampleKinematicsAt(T - 1e-9)!.qd, after = planner.sampleKinematicsAt(T + 1e-9)!.qd;
    expect(Math.abs(before[0] - after[0])).toBeGreaterThan(0.2);
  });

  it('servo model: per-step |Δq̇| ≤ a·dt and |q̇| ≤ v_max, and it settles exactly on the command', () => {
    let q = [0, 0, 0, 0, 0, 0], qd = [0, 0, 0, 0, 0, 0];
    const command = [1, -0.8, 0.6, 2, -1.5, 3];
    const dt = 1 / 240;
    for (let i = 0; i < 2400; i++) {
      const s = stepServo(q, qd, command, dynamics, dt);
      for (let j = 0; j < 6; j++) {
        expect(Math.abs(s.qd[j] - qd[j])).toBeLessThanOrEqual(dynamics.maxAcceleration[j] * dt * (1 + 1e-12));
        expect(Math.abs(s.qd[j])).toBeLessThanOrEqual(dynamics.maxVelocity[j] * (1 + 1e-12));
      }
      q = s.q; qd = s.qd;
    }
    expect(q).toEqual(command);
    expect(qd.every((v) => v === 0)).toBe(true);
  });
});

describe('Phase 3 · Cartesian straight-line planning', () => {
  const start = forwardKinematics(dh, config.homeAngles).endEffector;
  const p0 = pos(start) as [number, number, number];
  const p1: [number, number, number] = [p0[0] - 0.1, p0[1] + 0.15, p0[2] - 0.05];

  function planned() {
    const planner = new CartesianPlanner(config, createLinePath(p0, p1, { orientationMode: 'hold', startRotation: rotationOf(start) }), config.homeAngles, { collisionEnabled: false });
    while (planner.step(50) === 'planning') { /* run */ }
    expect(planner.status).toBe('ok');
    return planner;
  }

  it('every sample is on the commanded line (≤ IK tolerance) with the orientation held (≤ IK tolerance)', () => {
    const planner = planned();
    const dir = sub(p1, p0).map((v) => v / norm(sub(p1, p0)));
    for (const s of planner.samples) {
      const T = forwardKinematics(dh, s.q).endEffector;
      const rel = sub(pos(T), p0);
      const along = rel.reduce((acc, v, i) => acc + v * dir[i], 0);
      expect(norm(rel.map((v, i) => v - along * dir[i]))).toBeLessThanOrEqual(config.cartesian.positionTolerance);
      expect(rotationAngle(mm(tr(rot(start)), rot(T)))).toBeLessThanOrEqual(config.cartesian.orientationTolerance);
    }
  });

  it('timed playback follows one continuous speed profile within joint velocity and knot-acceleration limits', () => {
    const planner = planned();
    const path = planner.timedPath!;
    let maxRatio = 0, accelRatio = 0, interiorKnotSpeed = Infinity;
    const segV = (i: number) => path.q[i + 1].map((v, j) => (v - path.q[i][j]) / (path.times[i + 1] - path.times[i]));
    for (let i = 0; i < path.times.length - 1; i++) {
      maxRatio = Math.max(maxRatio, ...segV(i).map((v, j) => Math.abs(v) / dynamics.maxVelocity[j]));
      const before = i === 0 ? segV(0).map(() => 0) : segV(i - 1);
      const span = ((i === 0 ? 0 : path.times[i] - path.times[i - 1]) + (path.times[i + 1] - path.times[i])) / 2;
      accelRatio = Math.max(accelRatio, ...segV(i).map((v, j) => Math.abs(v - before[j]) / span / dynamics.maxAcceleration[j]));
      if (i > 0 && i < path.times.length - 2) interiorKnotSpeed = Math.min(interiorKnotSpeed, Math.max(...segV(i).map(Math.abs)));
    }
    expect(maxRatio).toBeLessThanOrEqual(1 + 1e-9);
    expect(accelRatio).toBeLessThanOrEqual(1 + 1e-9);
    // Phase 3 finding fixed in Phase 6: interior samples are passed through without stopping, and the
    // total time equals the commanded arc-length trapezoid when no joint limit binds.
    expect(interiorKnotSpeed).toBeGreaterThan(1e-3);
    expect(path.duration).toBeCloseTo(planner.scalarProfile.duration * planner.retiming!.slowdownFactor, 9);
  });
});
