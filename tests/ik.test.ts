import { describe, it, expect } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { solveIK, defaultIKOptions, maxReach } from '../src/kinematics/InverseKinematics';
import { rotationError, rotationOf, norm3, rotationToRPY, toDeg } from '../src/kinematics/Transformation';
import { violations } from '../src/kinematics/Limits';
import { mulberry32 } from '../src/math/LinearAlgebra';

const cfg = createDefaultConfig();
const opts = defaultIKOptions();

function randomPose(rand: () => number, shrink = 0.7) {
  return cfg.limits.map((l) => {
    const c = (l.min + l.max) / 2, h = ((l.max - l.min) / 2) * shrink;
    return c + (rand() * 2 - 1) * h;
  });
}

describe('Inverse kinematics (damped least squares)', () => {
  it('FK/IK round trip — full pose', () => {
    const rand = mulberry32(2024);
    const N = 40;
    let ok = 0, maxPos = 0, maxOri = 0;
    for (let k = 0; k < N; k++) {
      const qTrue = randomPose(rand);
      const fk = forwardKinematics(cfg.dh, qTrue);
      const res = solveIK(cfg.dh, cfg.limits, { position: fk.position, rpy: fk.rpy }, cfg.homeAngles, { mode: 'pose' });
      if (res.status !== 'converged' || !res.best) continue;
      ok++;
      // independent verification: recompute FK from the returned joints
      const chk = forwardKinematics(cfg.dh, res.best.q);
      const pe = norm3([0, 1, 2].map((i) => chk.position[i] - fk.position[i]) as [number, number, number]);
      const oe = norm3(rotationError(rotationOf(fk.endEffector), rotationOf(chk.endEffector)));
      maxPos = Math.max(maxPos, pe); maxOri = Math.max(maxOri, oe);
      expect(pe).toBeLessThanOrEqual(opts.positionTolerance + 1e-12);
      expect(oe).toBeLessThanOrEqual(opts.orientationTolerance + 1e-12);
      expect(violations(res.best.q, cfg.limits)).toEqual([]);
    }
    console.info(`[IK pose round-trip] solved ${ok}/${N}; max pos err ${(maxPos * 1e3).toFixed(5)} mm (tol ${opts.positionTolerance * 1e3} mm); max ori err ${toDeg(maxOri).toFixed(5)}° (tol ${toDeg(opts.orientationTolerance).toFixed(4)}°)`);
    expect(ok / N).toBeGreaterThanOrEqual(0.9);
  });

  it('FK/IK round trip — position only', () => {
    const rand = mulberry32(99);
    const N = 40;
    let ok = 0, maxPos = 0;
    for (let k = 0; k < N; k++) {
      const fk = forwardKinematics(cfg.dh, randomPose(rand));
      const res = solveIK(cfg.dh, cfg.limits, { position: fk.position, rpy: { roll: 0, pitch: 0, yaw: 0 } }, cfg.homeAngles, { mode: 'position' });
      if (res.status !== 'converged' || !res.best) continue;
      ok++;
      const chk = forwardKinematics(cfg.dh, res.best.q);
      maxPos = Math.max(maxPos, norm3([0, 1, 2].map((i) => chk.position[i] - fk.position[i]) as [number, number, number]));
    }
    console.info(`[IK position round-trip] solved ${ok}/${N}; max pos err ${(maxPos * 1e3).toFixed(5)} mm`);
    expect(ok / N).toBeGreaterThanOrEqual(0.95);
    expect(maxPos).toBeLessThanOrEqual(opts.positionTolerance + 1e-12);
  });

  it('returns multiple distinct solutions for a reachable target', () => {
    const q = [0.4, -0.5, 0.8, 0.5, -0.7, 0.3];
    const fk = forwardKinematics(cfg.dh, q);
    const res = solveIK(cfg.dh, cfg.limits, { position: fk.position, rpy: fk.rpy }, cfg.homeAngles, { mode: 'pose', randomSeeds: 40 });
    expect(res.status).toBe('converged');
    console.info(`[IK multiple solutions] ${res.solutions.length} distinct solutions`);
    expect(res.solutions.length).toBeGreaterThanOrEqual(2);
  });

  it('reports targets beyond the maximum reach as unreachable', () => {
    const res = solveIK(cfg.dh, cfg.limits, { position: [3, 0, 0.5], rpy: { roll: 0, pitch: 0, yaw: 0 } }, cfg.homeAngles, { mode: 'position' });
    expect(res.status).toBe('unreachable');
    expect(res.best).toBeNull();
    expect(maxReach(cfg.dh)).toBeGreaterThan(1.1);
  });

  it('reports non-convergence honestly when joint limits make a target impossible', () => {
    const limits = cfg.limits.map((l) => ({ ...l }));
    limits[0] = { min: 0, max: 0 }; // base locked at 0 -> TCP stays in the x–z plane
    const res = solveIK(cfg.dh, limits, { position: [0.3, 0.5, 0.6], rpy: { roll: 0, pitch: 0, yaw: 0 } }, [0, 0, 0, 0, 0, 0], { mode: 'position' });
    expect(res.status).toBe('failed');
    expect(res.best?.converged).toBe(false);
    expect(res.best!.positionError).toBeGreaterThan(0.1);
  });

  it('enforces joint limits on every returned solution', () => {
    const limits = cfg.limits.map((l) => ({ min: l.min / 3, max: l.max / 3 }));
    const rand = mulberry32(3);
    for (let k = 0; k < 15; k++) {
      const q = limits.map((l) => l.min + rand() * (l.max - l.min));
      const fk = forwardKinematics(cfg.dh, q);
      const res = solveIK(cfg.dh, limits, { position: fk.position, rpy: fk.rpy }, [0, 0, 0, 0, 0, 0], { mode: 'pose' });
      for (const s of [...res.solutions, ...(res.best ? [res.best] : [])]) expect(violations(s.q, limits)).toEqual([]);
    }
  });

  it('keeps RPY consistent between solver target and FK pose', () => {
    const q = [0.2, -0.4, 0.6, 0.1, -0.5, 0.2];
    const fk = forwardKinematics(cfg.dh, q);
    const rpy = rotationToRPY(rotationOf(fk.endEffector));
    expect(rpy.roll).toBeCloseTo(fk.rpy.roll, 12);
  });
});
