/**
 * Phase 3 — DH and homogeneous-transform validation against the independent reference in
 * phase3Reference.ts (no shared code with src/kinematics/Transformation.ts).
 */
import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { dhMatrix } from '../src/kinematics/DHParameters';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import {
  invertRigid, mul4, poseToMatrix, rotationError, rotationToRPY, rotationVectorFromMatrix, rpyToRotation, wrapPi,
} from '../src/kinematics/Transformation';
import { RX, RY, RZ, dhModified, dhStandard, eye, framesRef, lcg, maxAbs, mm, rodrigues, rot, rotationAngle, tr } from './phase3Reference';

const config = createDefaultConfig();
const rand = lcg(20261221);
const randomQ = () => config.limits.map((l) => l.min + rand() * (l.max - l.min));

describe('Phase 3 · DH convention', () => {
  it('each link transform equals Rz(θ)·Tz(d)·Tx(a)·Rx(α) and the brief\'s closed-form matrix', () => {
    let worst = 0;
    for (let k = 0; k < 200; k++) {
      const row = { thetaOffset: rand() * 2 - 1, d: rand() - 0.5, a: rand() - 0.5, alpha: (rand() * 2 - 1) * Math.PI };
      const q = (rand() * 2 - 1) * Math.PI;
      const A = dhMatrix({ name: 'x', ...row }, q);
      const th = q + row.thetaOffset, ct = Math.cos(th), st = Math.sin(th), ca = Math.cos(row.alpha), sa = Math.sin(row.alpha);
      const brief = [
        [ct, -st * ca, st * sa, row.a * ct],
        [st, ct * ca, -ct * sa, row.a * st],
        [0, sa, ca, row.d],
        [0, 0, 0, 1],
      ];
      worst = Math.max(worst, maxAbs(A, dhStandard(row, q)), maxAbs(A, brief));
    }
    expect(worst).toBeLessThan(1e-15);
  });

  it('is the standard, not the modified (Craig), convention', () => {
    // Per link the two forms differ (standard A1 contains Tx(a1)·Rx(α1)); frame 1 shows it directly.
    const q = [0.3, -0.4, 0.5, 0.2, -0.6, 0.1];
    const zero = { thetaOffset: 0, d: 0, a: 0, alpha: 0 };
    const frame1 = forwardKinematics(config.dh, q).frames[1];
    expect(maxAbs(frame1, dhStandard(config.dh[0], q[0]))).toBeLessThan(1e-15);
    expect(maxAbs(frame1, dhModified(zero, config.dh[0], q[0]))).toBeGreaterThan(0.09);
    // Over the whole chain the products telescope: Π[Rz Tz Tx Rx]_i = Π[Rx Tx Rz Tz]_i · Tx(a6)Rx(α6),
    // so with a6 = α6 = 0 the end-effector pose is the same under both readings of this table.
    let modified = eye(4);
    config.dh.forEach((row, i) => { modified = mm(modified, dhModified(i ? config.dh[i - 1] : zero, row, q[i])); });
    expect(config.dh[5].a).toBe(0);
    expect(config.dh[5].alpha).toBe(0);
    expect(maxAbs(forwardKinematics(config.dh, q).endEffector, modified)).toBeLessThan(1e-14);
  });

  it('joint offsets enter only as θ = q + offset (J2 offset 90°), all angles in radians', () => {
    expect(config.dh.map((r) => r.thetaOffset)).toEqual([0, Math.PI / 2, 0, 0, 0, 0]);
    const q = randomQ();
    const shifted = config.dh.map((r) => ({ ...r, thetaOffset: 0 }));
    const qShifted = q.map((v, i) => v + config.dh[i].thetaOffset);
    expect(maxAbs(forwardKinematics(config.dh, q).endEffector, forwardKinematics(shifted, qShifted).endEffector)).toBeLessThan(1e-15);
  });
});

describe('Phase 3 · forward-kinematics chain and rigid-transform properties', () => {
  it('every ^0T_i equals the independent elementary-matrix chain (random and limit configurations)', () => {
    const configurations = [
      ...Array.from({ length: 300 }, randomQ),
      config.limits.map((l) => l.min), config.limits.map((l) => l.max),
      config.limits.map((l, i) => (i % 2 ? l.min : l.max)),
    ];
    let worst = 0;
    for (const q of configurations) {
      const fk = forwardKinematics(config.dh, q);
      const ref = framesRef(config.dh, q);
      fk.frames.forEach((F, i) => { worst = Math.max(worst, maxAbs(F, ref[i])); });
    }
    expect(worst).toBeLessThan(1e-14);
  });

  it('rotations satisfy RᵀR = I and det R = +1; the last row is [0 0 0 1]', () => {
    let orth = 0, det = 0, bottom = 0;
    for (let k = 0; k < 300; k++) {
      for (const T of forwardKinematics(config.dh, randomQ()).frames) {
        const R = rot(T);
        orth = Math.max(orth, maxAbs(mm(tr(R), R), eye(3)));
        const d = R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
        det = Math.max(det, Math.abs(d - 1));
        bottom = Math.max(bottom, ...T[3].map((v, j) => Math.abs(v - (j === 3 ? 1 : 0))));
      }
    }
    expect(orth).toBeLessThan(1e-14);
    expect(det).toBeLessThan(1e-14);
    expect(bottom).toBe(0);
  });

  it('frames map local → world (column-vector convention): p_world = ^0T_i · p_local', () => {
    // A point on z_{i} at distance 1 from o_i must lie at o_i + z_i in world coordinates.
    const fk = forwardKinematics(config.dh, randomQ());
    for (const T of fk.frames) {
      const world = mm(T, [[0], [0], [1], [1]]).map((r) => r[0]);
      expect(world.slice(0, 3).map((v, k) => v - T[k][3] - T[k][2]).every((e) => Math.abs(e) < 1e-15)).toBe(true);
    }
  });

  it('invertRigid is the exact group inverse and composes associatively', () => {
    let worst = 0;
    for (let k = 0; k < 100; k++) {
      const A = forwardKinematics(config.dh, randomQ()).endEffector;
      const B = forwardKinematics(config.dh, randomQ()).frames[3];
      worst = Math.max(worst, maxAbs(mul4(invertRigid(A), A), eye(4)), maxAbs(mul4(A, invertRigid(A)), eye(4)),
        maxAbs(invertRigid(mul4(A, B)), mul4(invertRigid(B), invertRigid(A))));
    }
    expect(worst).toBeLessThan(1e-14);
  });
});

describe('Phase 3 · orientation representations', () => {
  it('rpyToRotation is the fixed-axis X-Y-Z product Rz(yaw)·Ry(pitch)·Rx(roll)', () => {
    for (let k = 0; k < 100; k++) {
      const rpy = { roll: (rand() * 2 - 1) * Math.PI, pitch: (rand() - 0.5) * Math.PI, yaw: (rand() * 2 - 1) * Math.PI };
      const ref = rot([RZ(rpy.yaw), RY(rpy.pitch), RX(rpy.roll)].reduce(mm));
      expect(maxAbs(rpyToRotation(rpy), ref)).toBeLessThan(1e-15);
    }
  });

  // Defect found in Phase 3: the gimbal branch was taken for |r20| > 1 − 1e-9, i.e. for every pitch within
  // √(2·1e-9) ≈ 4.5e-5 rad of ±90°, and it snapped pitch to exactly ±90°, so the round trip lost the
  // remaining angle (error = distance from gimbal lock, up to 4.5e-5 rad).
  it('rotationToRPY reproduces R to round-off at every pitch, including near and at gimbal lock', () => {
    let worst = 0;
    for (const delta of [0.3, 1e-3, 1e-4, 4e-5, 3e-5, 1e-5, 1e-6, 1e-8, 1e-10, 1e-13, 0]) {
      for (const sign of [1, -1]) for (let k = 0; k < 20; k++) {
        const rpy = { roll: (rand() * 2 - 1) * Math.PI, pitch: sign * (Math.PI / 2 - delta), yaw: (rand() * 2 - 1) * Math.PI };
        const R = rpyToRotation(rpy);
        worst = Math.max(worst, rotationAngle(mm(tr(rpyToRotation(rotationToRPY(R))), R)));
      }
    }
    expect(worst).toBeLessThan(1e-12);
  });

  it('rotationToRPY returns the documented ranges and yaw = 0 at exact gimbal lock', () => {
    // Exactly singular matrix (r00 = r10 = 0): Ry(90°)·Rx(0.4). Only roll ∓ yaw is defined; yaw := 0.
    const c = Math.cos(0.4), sn = Math.sin(0.4);
    const at = rotationToRPY([[0, sn, c], [0, c, -sn], [-1, 0, 0]]);
    expect(at.yaw).toBe(0);
    expect(at.pitch).toBeCloseTo(Math.PI / 2, 15);
    expect(at.roll).toBeCloseTo(0.4, 15);
    const r = rotationToRPY(rpyToRotation({ roll: 3, pitch: -1.2, yaw: -3 }));
    expect([r.roll, r.pitch, r.yaw].every((v) => Math.abs(v) <= Math.PI)).toBe(true);
    expect(Math.abs(r.pitch)).toBeLessThanOrEqual(Math.PI / 2);
  });

  it('rotation vector (log map) inverts Rodrigues\' formula for 0 < θ ≤ π', () => {
    let worst = 0;
    for (const angle of [1e-12, 1e-7, 1e-3, 0.5, 2, Math.PI - 1e-3, Math.PI - 1e-7, Math.PI]) {
      for (let k = 0; k < 20; k++) {
        const axis = [rand() - 0.5, rand() - 0.5, rand() - 0.5];
        const n = Math.hypot(...axis);
        const R = rodrigues(axis.map((v) => (v / n) * angle));
        const w = rotationVectorFromMatrix(R);
        worst = Math.max(worst, maxAbs(rodrigues(w), R));
        expect(Math.hypot(...w)).toBeLessThanOrEqual(Math.PI + 1e-12);
      }
    }
    expect(worst).toBeLessThan(1e-12);
  });

  it('rotationError is the world-frame rotation vector e with R_target = exp(ê)·R_current', () => {
    for (let k = 0; k < 50; k++) {
      const Rc = rot(forwardKinematics(config.dh, randomQ()).endEffector);
      const Rt = rot(forwardKinematics(config.dh, randomQ()).endEffector);
      expect(maxAbs(mm(rodrigues(rotationError(Rt, Rc)), Rc), Rt)).toBeLessThan(1e-9);
    }
  });

  it('wrapPi maps to [−π, π) (π itself maps to −π) and preserves angles modulo 2π', () => {
    expect(wrapPi(Math.PI)).toBeCloseTo(-Math.PI, 15);
    expect(wrapPi(-Math.PI)).toBeCloseTo(-Math.PI, 15);
    for (let k = 0; k < 200; k++) {
      const a = (rand() * 2 - 1) * 50;
      const w = wrapPi(a);
      expect(w).toBeGreaterThanOrEqual(-Math.PI);
      expect(w).toBeLessThan(Math.PI);
      expect(Math.abs(Math.sin(w) - Math.sin(a)) + Math.abs(Math.cos(w) - Math.cos(a))).toBeLessThan(1e-13);
    }
  });

  it('poseToMatrix places the RPY rotation and the translation in [R p; 0 1]', () => {
    const T = poseToMatrix([0.1, -0.2, 0.3], { roll: 0.2, pitch: -0.1, yaw: 0.4 });
    expect(T[3]).toEqual([0, 0, 0, 1]);
    expect([T[0][3], T[1][3], T[2][3]]).toEqual([0.1, -0.2, 0.3]);
  });
});
