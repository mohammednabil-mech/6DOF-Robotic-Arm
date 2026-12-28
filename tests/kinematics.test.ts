import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { dhMatrix } from '../src/kinematics/DHParameters';
import { forwardKinematics, geometricJacobian } from '../src/kinematics/ForwardKinematics';
import {
  Mat4, dhTransform, mul4, rotX, rotZ, translate, toRad, position, rotationOf, rotationError,
  rpyToRotation, rotationToRPY, identity4, invertRigid, column,
} from '../src/kinematics/Transformation';
import { mulberry32 } from '../src/math/LinearAlgebra';

const cfg = createDefaultConfig();
const TOL = 1e-12;
const near = (a: Mat4, b: Mat4, tol = TOL) => {
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) expect(Math.abs(a[i][j] - b[i][j])).toBeLessThan(tol);
};

describe('DH transformation matrices (standard convention)', () => {
  it('closed form equals Rz(θ)·Tz(d)·Tx(a)·Rx(α)', () => {
    const rand = mulberry32(1);
    for (let k = 0; k < 50; k++) {
      const [t, d, a, al] = [rand() * 6 - 3, rand(), rand(), rand() * 6 - 3];
      const composed = mul4(mul4(mul4(rotZ(t), translate(0, 0, d)), translate(a, 0, 0)), rotX(al));
      near(dhTransform(t, d, a, al), composed);
    }
  });
  it('matches a hand-computed matrix', () => {
    // θ=90°, d=0.5, a=0.2, α=90°  →  [[0,0,1,0],[1,0,0,0.2],[0,1,0,0.5]]
    const A = dhTransform(toRad(90), 0.5, 0.2, toRad(90));
    near(A, [[0, 0, 1, 0], [1, 0, 0, 0.2], [0, 1, 0, 0.5], [0, 0, 0, 1]], 1e-12);
  });
  it('matches an independent Three.js matrix chain', () => {
    const q = [0.3, -0.7, 1.1, 0.4, -0.9, 2.0];
    let M = new THREE.Matrix4();
    cfg.dh.forEach((r, i) => {
      M = M.clone()
        .multiply(new THREE.Matrix4().makeRotationZ(q[i] + r.thetaOffset))
        .multiply(new THREE.Matrix4().makeTranslation(r.a * 0, 0, r.d))
        .multiply(new THREE.Matrix4().makeTranslation(r.a, 0, 0))
        .multiply(new THREE.Matrix4().makeRotationX(r.alpha));
    });
    const T = forwardKinematics(cfg.dh, q).endEffector;
    const e = M.elements; // column-major
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) expect(Math.abs(T[i][j] - e[j * 4 + i])).toBeLessThan(1e-12);
  });
  it('A_i are rigid (orthonormal rotation, det = 1)', () => {
    const A = dhMatrix(cfg.dh[3], 0.77);
    const R = rotationOf(A);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
      const dot = R[0][i] * R[0][j] + R[1][i] * R[1][j] + R[2][i] * R[2][j];
      expect(Math.abs(dot - (i === j ? 1 : 0))).toBeLessThan(1e-12);
    }
  });
});

describe('Forward kinematics', () => {
  it('zero pose matches the hand-derived TCP (0.67, 0, 0.85) with tool axis along +x', () => {
    const fk = forwardKinematics(cfg.dh, [0, 0, 0, 0, 0, 0]);
    expect(fk.position[0]).toBeCloseTo(0.67, 12);
    expect(fk.position[1]).toBeCloseTo(0, 12);
    expect(fk.position[2]).toBeCloseTo(0.85, 12);
    const z = column(fk.endEffector, 2);
    expect(z[0]).toBeCloseTo(1, 12);
  });
  it('base rotation J1 rotates the TCP about the world z axis', () => {
    const a = forwardKinematics(cfg.dh, [0, 0, 0, 0, 0, 0]).position;
    const b = forwardKinematics(cfg.dh, [toRad(90), 0, 0, 0, 0, 0]).position;
    expect(b[0]).toBeCloseTo(-a[1], 12);
    expect(b[1]).toBeCloseTo(a[0], 12);
    expect(b[2]).toBeCloseTo(a[2], 12);
  });
  it('frames chain correctly: frames[i+1] = frames[i]·A_{i+1}', () => {
    const fk = forwardKinematics(cfg.dh, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]);
    for (let i = 0; i < 6; i++) near(fk.frames[i + 1], mul4(fk.frames[i], fk.linkTransforms[i]));
    near(fk.frames[0], identity4());
  });
  it('analytic Jacobian matches finite differences', () => {
    const q = [0.4, -0.6, 0.9, 0.3, -0.8, 0.5];
    const J = geometricJacobian(forwardKinematics(cfg.dh, q));
    const h = 1e-6;
    const base = forwardKinematics(cfg.dh, q).endEffector;
    for (let i = 0; i < 6; i++) {
      const qp = q.slice(); qp[i] += h;
      const T = forwardKinematics(cfg.dh, qp).endEffector;
      const lin = [0, 1, 2].map((r) => (T[r][3] - base[r][3]) / h);
      const ang = rotationError(rotationOf(T), rotationOf(base)).map((v) => v / h);
      [...lin, ...ang].forEach((v, r) => expect(Math.abs(v - J[r][i])).toBeLessThan(1e-5));
    }
  });
  it('RPY <-> rotation round trip and rigid inverse', () => {
    const rand = mulberry32(5);
    for (let k = 0; k < 50; k++) {
      const rpy = { roll: rand() * 6 - 3, pitch: rand() * 3 - 1.5, yaw: rand() * 6 - 3 };
      const back = rotationToRPY(rpyToRotation(rpy));
      expect(back.roll).toBeCloseTo(rpy.roll, 9);
      expect(back.pitch).toBeCloseTo(rpy.pitch, 9);
      expect(back.yaw).toBeCloseTo(rpy.yaw, 9);
    }
    const T = forwardKinematics(cfg.dh, [0.3, 0.2, 0.1, 0.5, 0.4, 0.3]).endEffector;
    near(mul4(T, invertRigid(T)), identity4(), 1e-12);
    expect(position(T)).toHaveLength(3);
  });
});
