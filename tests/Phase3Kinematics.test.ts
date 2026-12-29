/**
 * Phase 3 — FK, Jacobian, IK and singularity validation against independent references.
 */
import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { forwardKinematics, geometricJacobian } from '../src/kinematics/ForwardKinematics';
import { defaultIKOptions, maxReach, solveIK } from '../src/kinematics/InverseKinematics';
import { analyticIK } from '../src/kinematics/AnalyticIK';
import { analyzeSingularity } from '../src/kinematics/Singularity';
import { rotationToRPY, rotationOf } from '../src/kinematics/Transformation';
import { cross, framesRef, lcg, maxAbs, mm, norm, pos, poseError, rot, sub, tr, wristCentreClosedForm } from './phase3Reference';

const config = createDefaultConfig();
const { dh, limits } = config;
const rand = lcg(31415);
const randomQ = () => limits.map((l) => l.min + rand() * (l.max - l.min));
const geometry = { a1: dh[0].a, d1: dh[0].d, a2: dh[1].a, d4: dh[3].d, off2: dh[1].thetaOffset, off3: dh[2].thetaOffset };
const deg = Math.PI / 180;

describe('Phase 3 · forward kinematics against hand derivations', () => {
  it('zero pose: TCP (0.67, 0, 0.85) m, tool x = +z₀, y = −y₀, z = +x₀ (hand-derived frame by frame)', () => {
    const T = forwardKinematics(dh, [0, 0, 0, 0, 0, 0]).endEffector;
    expect(maxAbs(T, [[0, 0, 1, 0.67], [0, -1, 0, 0], [1, 0, 0, 0.85], [0, 0, 0, 1]])).toBeLessThan(1e-15);
  });

  it('q2 = −90°: upper arm horizontal, forearm and tool pointing down → TCP (0.55, 0, −0.17) m', () => {
    // θ2 = 0: o2 = (a1 + a2, 0, d1) = (0.55, 0, 0.4); φ = 0: z3 = −ẑ, so o4 = o2 − d4 ẑ, TCP = o4 − d6 ẑ.
    const T = forwardKinematics(dh, [0, -90 * deg, 0, 0, 0, 0]).endEffector;
    expect(pos(T).map((v, i) => Math.abs(v - [0.55, 0, -0.17][i])).every((e) => e < 1e-15)).toBe(true);
    expect([T[0][2], T[1][2], T[2][2]].map((v, i) => Math.abs(v - [0, 0, -1][i])).every((e) => e < 1e-15)).toBe(true);
  });

  it('J1 rotates the whole arm about z₀: FK(q1 = 90°) = Rz(90°)·FK(0)', () => {
    const q = randomQ();
    const T0 = forwardKinematics(dh, [0, ...q.slice(1)]).endEffector;
    const T1 = forwardKinematics(dh, [Math.PI / 2, ...q.slice(1)]).endEffector;
    const Rz90 = [[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
    expect(maxAbs(T1, mm(Rz90, T0))).toBeLessThan(1e-15);
  });

  it('wrist centre o₄ = closed-form elbow geometry; TCP = o₄ + d6·z₆ (random and limit configurations)', () => {
    let worst = 0;
    const configurations = [...Array.from({ length: 500 }, randomQ), limits.map((l) => l.min), limits.map((l) => l.max)];
    for (const q of configurations) {
      const fk = forwardKinematics(dh, q);
      const wc = wristCentreClosedForm(geometry, q);
      worst = Math.max(worst, norm(sub(pos(fk.frames[4]), wc)), norm(sub(pos(fk.frames[5]), wc)));
      const z6 = [fk.endEffector[0][2], fk.endEffector[1][2], fk.endEffector[2][2]];
      worst = Math.max(worst, norm(sub(fk.position, wc.map((v, k) => v + dh[5].d * z6[k]))));
    }
    expect(worst).toBeLessThan(1e-14);
  });

  it('spherical wrist: z₃, z₄, z₅ pass through one point (the wrist centre) for any q', () => {
    for (let k = 0; k < 100; k++) {
      const fk = forwardKinematics(dh, randomQ());
      const c = pos(fk.frames[4]);
      for (const i of [3, 4, 5]) {
        const o = pos(fk.frames[i]), z = [fk.frames[i][0][2], fk.frames[i][1][2], fk.frames[i][2][2]];
        expect(norm(cross(sub(c, o), z))).toBeLessThan(1e-14);
      }
    }
  });

  it('reach: every TCP lies within the rigorous bound Σ√(aᵢ² + dᵢ²) = 1.432 m', () => {
    expect(maxReach(dh)).toBeCloseTo(Math.hypot(0.1, 0.4) + 0.45 + 0.45 + 0.12, 12);
    for (let k = 0; k < 2000; k++) expect(norm(forwardKinematics(dh, randomQ()).position)).toBeLessThanOrEqual(maxReach(dh));
  });
});

describe('Phase 3 · geometric Jacobian', () => {
  const h = 1e-6;
  it('linear rows equal central differences of the TCP position (error O(h²) + round-off)', () => {
    let worst = 0;
    for (let k = 0; k < 100; k++) {
      const q = randomQ();
      const J = geometricJacobian(forwardKinematics(dh, q));
      for (let j = 0; j < 6; j++) {
        const qp = [...q], qm = [...q];
        qp[j] += h; qm[j] -= h;
        const d = sub(pos(framesRef(dh, qp)[6]), pos(framesRef(dh, qm)[6])).map((v) => v / (2 * h));
        worst = Math.max(worst, ...d.map((v, r) => Math.abs(v - J[r][j])));
      }
    }
    expect(worst).toBeLessThan(1e-8);
  });

  it('angular rows equal the world-frame angular velocity from finite rotations: ω̂ ≈ (R(q+h) − R(q−h))·Rᵀ / 2h', () => {
    let worst = 0;
    for (let k = 0; k < 100; k++) {
      const q = randomQ();
      const J = geometricJacobian(forwardKinematics(dh, q));
      const R = rot(framesRef(dh, q)[6]);
      for (let j = 0; j < 6; j++) {
        const qp = [...q], qm = [...q];
        qp[j] += h; qm[j] -= h;
        const dR = rot(framesRef(dh, qp)[6]).map((row, r) => row.map((v, c) => (v - rot(framesRef(dh, qm)[6])[r][c]) / (2 * h)));
        const W = mm(dR, tr(R)); // skew-symmetric: Ṙ Rᵀ = [ω]×
        const omega = [(W[2][1] - W[1][2]) / 2, (W[0][2] - W[2][0]) / 2, (W[1][0] - W[0][1]) / 2];
        worst = Math.max(worst, ...omega.map((v, r) => Math.abs(v - J[r + 3][j])));
      }
    }
    expect(worst).toBeLessThan(1e-8);
  });

  it('ẋ = J(q)·q̇ predicts the TCP displacement for a small joint step to first order', () => {
    for (let k = 0; k < 50; k++) {
      const q = randomQ();
      const qd = q.map(() => rand() * 2 - 1);
      const dt = 1e-7;
      const J = geometricJacobian(forwardKinematics(dh, q));
      const predicted = [0, 1, 2].map((r) => J[r].reduce((s, v, j) => s + v * qd[j], 0));
      const p1 = pos(framesRef(dh, q.map((v, j) => v + qd[j] * dt))[6]);
      const actual = sub(p1, pos(framesRef(dh, q)[6])).map((v) => v / dt);
      expect(norm(sub(actual, predicted))).toBeLessThan(1e-5);
    }
  });

  it('units: linear rows are m/rad (bounded by the lever arm to each axis), angular rows are unit axes', () => {
    const fk = forwardKinematics(dh, randomQ());
    const J = geometricJacobian(fk);
    for (let j = 0; j < 6; j++) {
      expect(Math.hypot(J[3][j], J[4][j], J[5][j])).toBeCloseTo(1, 14);
      expect(Math.hypot(J[0][j], J[1][j], J[2][j])).toBeLessThanOrEqual(norm(sub(fk.position, pos(fk.frames[j]))) + 1e-15);
    }
  });
});

describe('Phase 3 · singular configurations', () => {
  it('wrist (q5 = 0), elbow extended (q3 = 90°) and shoulder (wrist centre on z₀) are rank deficient and detected', () => {
    // Shoulder: radial(o4) = a1 + a2 cos θ2 + d4 sin φ = 0. With θ2 = 90° (q2 = 0): 0.1 + 0.45 sin(90° + q3) = 0.
    const q3Shoulder = Math.acos(-dh[0].a / dh[3].d);
    const cases: Array<[string, number[], string]> = [
      ['wrist', [0.3, -0.2, 0.4, 0.5, 0, 0.1], 'wrist'],
      ['elbow', [0.3, -0.2, 90 * deg, 0.5, 0.7, 0.1], 'elbow-extended'],
      ['shoulder', [0.3, 0, q3Shoulder, 0.5, 0.7, 0.1], 'shoulder'],
    ];
    for (const [label, q, type] of cases) {
      const wc = wristCentreClosedForm(geometry, q);
      if (label === 'shoulder') expect(Math.hypot(wc[0], wc[1])).toBeLessThan(1e-15);
      const analysis = analyzeSingularity(dh, q, config.singularity);
      expect(analysis.muFull, label).toBeLessThan(1e-8);
      expect(analysis.level, label).toBe('singular');
      expect(analysis.types, label).toContain(type);
    }
  });

  it('a generic configuration is well conditioned', () => {
    const analysis = analyzeSingularity(dh, config.homeAngles, config.singularity);
    expect(analysis.level).toBe('ok');
    expect(analysis.muFull).toBeGreaterThan(0.01);
  });
});

describe('Phase 3 · numerical IK (damped least squares)', () => {
  const tightPose = { mode: 'pose' as const, positionTolerance: 1e-6, orientationTolerance: 1e-6 };

  it('FK→IK: reported success always means the true pose error T_target⁻¹·T_achieved is within tolerance', () => {
    const o = defaultIKOptions();
    let converged = 0, worstPosition = 0, worstAngle = 0;
    for (let k = 0; k < 60; k++) {
      const T = forwardKinematics(dh, randomQ()).endEffector;
      const result = solveIK(dh, limits, { position: pos(T) as [number, number, number], rpy: rotationToRPY(rotationOf(T)) }, config.homeAngles);
      for (const s of result.solutions) {
        const e = poseError(T, framesRef(dh, s.q)[6]);
        worstPosition = Math.max(worstPosition, e.position);
        worstAngle = Math.max(worstAngle, e.angle);
        expect(Math.abs(e.position - s.positionError)).toBeLessThan(1e-12);
        expect(Math.abs(e.angle - s.orientationError)).toBeLessThan(1e-9);
        expect(s.q.every((v, i) => v >= limits[i].min && v <= limits[i].max)).toBe(true);
      }
      if (result.status === 'converged') converged++;
      else expect(result.best!.positionError > o.positionTolerance || result.best!.orientationError > o.orientationTolerance).toBe(true);
    }
    expect(worstPosition).toBeLessThanOrEqual(o.positionTolerance);
    expect(worstAngle).toBeLessThanOrEqual(o.orientationTolerance);
    // Reachable-by-construction targets: the seeded multi-start solver should find almost all of them.
    expect(converged).toBeGreaterThanOrEqual(57);
  });

  it('converges to tight tolerances (1 µm, 1 µrad) when asked: errors are not limited by the method', () => {
    for (let k = 0; k < 20; k++) {
      const q = randomQ();
      const T = forwardKinematics(dh, q).endEffector;
      const r = solveIK(dh, limits, { position: pos(T) as [number, number, number], rpy: rotationToRPY(rotationOf(T)) }, q.map((v) => v + 0.05), tightPose);
      expect(r.status).toBe('converged');
      const e = poseError(T, framesRef(dh, r.best!.q)[6]);
      expect(e.position).toBeLessThanOrEqual(1e-6);
      expect(e.angle).toBeLessThanOrEqual(1e-6);
    }
  });

  it('finds several distinct joint solutions for one pose; each one reproduces the pose', () => {
    const T = forwardKinematics(dh, [0.2, -0.3, 0.6, 0.4, -0.8, 0.3]).endEffector;
    const r = solveIK(dh, limits, { position: pos(T) as [number, number, number], rpy: rotationToRPY(rotationOf(T)) }, config.homeAngles, { ...tightPose, randomSeeds: 40 });
    expect(r.solutions.length).toBeGreaterThanOrEqual(2);
    for (const s of r.solutions) expect(poseError(T, framesRef(dh, s.q)[6]).position).toBeLessThanOrEqual(1e-6);
  });

  it('reports targets beyond the reach bound as unreachable and never claims success for impossible targets', () => {
    const far = solveIK(dh, limits, { position: [1.6, 0, 0.4], rpy: { roll: 0, pitch: 0, yaw: 0 } }, config.homeAngles);
    expect(far.status).toBe('unreachable');
    // Inside the reach bound but behind the J1 limit wedge (|q1| ≤ 170°, x < 0 on the −x axis needs q1 = 180°)
    // with the tool pointing away, and below the table-level reach of the arm: the solver must fail honestly.
    const impossible = solveIK(dh, limits, { position: [0, 0, -0.9], rpy: { roll: 0, pitch: 0, yaw: 0 } }, config.homeAngles);
    expect(impossible.status).not.toBe('converged');
    expect(impossible.best === null || impossible.best.positionError > 1e-4).toBe(true);
  });

  it('behaves at a wrist singularity: converges to the pose (DLS is bounded) and keeps q within limits', () => {
    const q = [0.4, -0.3, 0.5, 0.7, 0, -0.2];
    const T = forwardKinematics(dh, q).endEffector;
    const r = solveIK(dh, limits, { position: pos(T) as [number, number, number], rpy: rotationToRPY(rotationOf(T)) }, config.homeAngles, tightPose);
    expect(r.status).toBe('converged');
    // At q5 = 0 only q4 + q6 is determined; any split is a valid solution.
    for (const s of r.solutions) expect(poseError(T, framesRef(dh, s.q)[6]).angle).toBeLessThanOrEqual(1e-6);
  });
});

describe('Phase 3 · closed-form IK (spherical wrist)', () => {
  it('for random in-limit q, analyticIK(FK(q)) contains q, and every returned solution reproduces the pose', () => {
    let worst = 0;
    for (let k = 0; k < 300; k++) {
      const q = randomQ();
      q[5] = Math.atan2(Math.sin(q[5]), Math.cos(q[5])); // the closed form returns wrapped angles
      const T = forwardKinematics(dh, q).endEffector;
      const result = analyticIK(dh, limits, T);
      for (const s of result.solutions) {
        const e = poseError(T, framesRef(dh, s.q)[6]);
        worst = Math.max(worst, e.position, e.angle);
      }
      if (Math.abs(Math.sin(q[4])) > 1e-6) {
        const match = result.solutions.some((s) => s.q.every((v, i) => Math.abs(Math.atan2(Math.sin(v - q[i]), Math.cos(v - q[i]))) < 1e-7));
        expect(match).toBe(true);
      }
    }
    expect(worst).toBeLessThan(1e-9);
  });

  it('numerical and closed-form IK agree: every converged numerical solution is one of the ≤ 8 closed-form branches', () => {
    const T = forwardKinematics(dh, [0.2, -0.3, 0.6, 0.4, -0.8, 0.3]).endEffector;
    const closed = analyticIK(dh, limits, T).solutions.filter((s) => s.withinLimits);
    const numeric = solveIK(dh, limits, { position: pos(T) as [number, number, number], rpy: rotationToRPY(rotationOf(T)) }, config.homeAngles, { mode: 'pose', positionTolerance: 1e-9, orientationTolerance: 1e-9, randomSeeds: 40 });
    for (const s of numeric.solutions) {
      const nearest = Math.min(...closed.map((c) => Math.max(...c.q.map((v, i) => Math.abs(Math.atan2(Math.sin(v - s.q[i]), Math.cos(v - s.q[i])))))));
      expect(nearest).toBeLessThan(1e-6);
    }
  });
});
