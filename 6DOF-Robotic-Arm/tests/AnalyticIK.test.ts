import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { analyticIK, approachToRotation, hasSphericalWristElbowStructure } from '../src/kinematics/AnalyticIK';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { solveIK } from '../src/kinematics/InverseKinematics';
import { cloneDH } from '../src/kinematics/DHParameters';
import { mulberry32 } from '../src/math/LinearAlgebra';
import { Mat3, Vec3, norm3, wrapPi } from '../src/kinematics/Transformation';

const config = createDefaultConfig();
const randomPose = (random: () => number): number[] => config.limits.map((limit) =>
  limit.min + random() * (limit.max - limit.min),
);
const matrixColumns = (R: Mat3): Vec3[] => [
  [R[0][0], R[1][0], R[2][0]],
  [R[0][1], R[1][1], R[2][1]],
  [R[0][2], R[1][2], R[2][2]],
];

describe('Analytic inverse kinematics', () => {
  it('passes the 200-pose FK → analytic IK → FK round-trip gate', () => {
    const random = mulberry32(20261206);
    let accepted = 0;
    for (let attempt = 0; attempt < 3000 && accepted < 200; attempt++) {
      const q = randomPose(random);
      if (Math.abs(Math.sin(q[4])) < 0.15 || Math.abs(Math.cos(q[2])) < 0.15) continue;

      const fk = forwardKinematics(config.dh, q);
      const result = analyticIK(config.dh, config.limits, fk.endEffector);
      if (result.steps.radius === null || result.steps.radius < 0.05) continue;
      expect(result.errors).toEqual([]);
      expect(result.solutions.length).toBeGreaterThan(0);
      expect(result.solutions.length).toBeLessThanOrEqual(8);

      const matchesOriginal = result.solutions.some((solution) =>
        solution.q.every((angle, i) => Math.abs(wrapPi(angle - q[i])) < 1e-8),
      );
      expect(matchesOriginal).toBe(true);

      for (const solution of result.solutions) {
        expect(solution.positionError).toBeLessThan(1e-9);
        expect(solution.orientationError).toBeLessThan(1e-9);
        const check = forwardKinematics(config.dh, solution.q);
        expect(norm3([
          check.position[0] - fk.position[0],
          check.position[1] - fk.position[1],
          check.position[2] - fk.position[2],
        ])).toBeLessThan(1e-9);
      }
      accepted++;
    }
    expect(accepted).toBe(200);
  });

  it('checks the DH structure and reports unsupported edits', () => {
    expect(hasSphericalWristElbowStructure(config.dh).ok).toBe(true);
    const edited = cloneDH(config.dh);
    edited[2].a = 0.01;
    const result = hasSphericalWristElbowStructure(edited);
    expect(result.ok).toBe(false);
    expect(result.reason).toContain('a3 must be zero');
    expect(analyticIK(edited, config.limits, forwardKinematics(config.dh, config.homeAngles).endEffector).solutions).toEqual([]);
  });

  it('reports targets outside the planar reach without throwing', () => {
    const T = forwardKinematics(config.dh, config.homeAngles).endEffector.map((row) => row.slice()) as number[][];
    T[0][3] = 4;
    T[1][3] = 0;
    T[2][3] = 4;
    const result = analyticIK(config.dh, config.limits, T);
    expect(result.solutions).toEqual([]);
    expect(result.errors.length).toBeGreaterThan(0);
  });

  it('reports a singular wrist and still verifies its non-unique solution', () => {
    const q = [0.2, -0.4, 0.6, 0.7, 0, 0.3];
    const fk = forwardKinematics(config.dh, q);
    const result = analyticIK(config.dh, config.limits, fk.endEffector);
    expect(result.singularities.some((description) => description.includes('Wrist singularity'))).toBe(true);
    expect(result.solutions.length).toBeGreaterThan(0);
    for (const solution of result.solutions) {
      expect(solution.positionError).toBeLessThan(1e-9);
      expect(solution.orientationError).toBeLessThan(1e-9);
    }
  });

  it('agrees with a converged numeric DLS solution', () => {
    const q = [0.4, -0.5, 0.8, 0.5, -0.7, 0.3];
    const fk = forwardKinematics(config.dh, q);
    const analytic = analyticIK(config.dh, config.limits, fk.endEffector);
    const seed = q.map((angle, i) => angle + [0.04, -0.05, 0.04, -0.04, 0.05, -0.04][i]);
    const numeric = solveIK(config.dh, config.limits, { position: fk.position, rpy: fk.rpy }, seed, {
      mode: 'pose',
      randomSeeds: 0,
    });
    expect(numeric.status).toBe('converged');
    expect(numeric.best).not.toBeNull();
    const closestJointDistance = Math.min(...analytic.solutions
      .filter((solution) => solution.withinLimits)
      .map((solution) => Math.hypot(...solution.q.map((angle, i) => wrapPi(angle - numeric.best!.q[i])))));
    expect(closestJointDistance).toBeLessThan(0.1);
    expect(numeric.best!.positionError).toBeLessThan(1e-4);
    expect(numeric.best!.orientationError).toBeLessThan(1e-3);
  });
});

describe('approachToRotation', () => {
  it.each([
    ['down', [0, 0, -1]],
    ['forward', [1, 0, 0]],
    ['toward-target', [1, 2, 3]],
    [[0.2, -0.4, 0.8], [0.2, -0.4, 0.8]],
  ] as const)('builds a right-handed frame for %s', (kind, expectedAxis) => {
    const R = approachToRotation(kind, [1, 2, 3]);
    const [x, y, z] = matrixColumns(R);
    const expectedLength = norm3([...expectedAxis] as Vec3);
    expect(norm3([z[0] - expectedAxis[0] / expectedLength, z[1] - expectedAxis[1] / expectedLength, z[2] - expectedAxis[2] / expectedLength])).toBeLessThan(1e-12);
    expect(norm3([norm3(x) - 1, norm3(y) - 1, norm3(z) - 1])).toBeLessThan(1e-12);
    expect(x[0] * y[0] + x[1] * y[1] + x[2] * y[2]).toBeCloseTo(0, 12);
  });

  it('rolls around the approach axis and rejects a zero vector', () => {
    const unrolled = approachToRotation('forward', [0, 0, 1]);
    const rolled = approachToRotation('forward', [0, 0, 1], Math.PI / 2);
    expect(matrixColumns(rolled)[2]).toEqual(matrixColumns(unrolled)[2]);
    expect(() => approachToRotation([0, 0, 0], [1, 0, 0])).toThrow('nonzero finite vector');
    expect(() => approachToRotation('down', [1, 0, 0], Number.NaN)).toThrow('roll must be finite');
  });
});
