import { describe, expect, it } from 'vitest';
import { rpyToRotation, rotationError } from '../src/kinematics/Transformation';
import {
  quaternionDot, quaternionToRotationMatrix, rotationMatrixToQuaternion, shortestPathQuaternion, slerp,
} from '../src/kinematics/Quaternion';

const rotationDistance = (a: number[][], b: number[][]): number => Math.hypot(...rotationError(a, b));

describe('quaternion rotations', () => {
  it('round-trips representative rotations including half-turns', () => {
    const rotations = [
      rpyToRotation({ roll: 0, pitch: 0, yaw: 0 }),
      rpyToRotation({ roll: Math.PI, pitch: 0, yaw: 0 }),
      rpyToRotation({ roll: 0, pitch: -Math.PI / 2, yaw: 0 }),
      rpyToRotation({ roll: 0.6, pitch: -0.8, yaw: 1.2 }),
    ];
    for (const rotation of rotations) {
      const actual = quaternionToRotationMatrix(rotationMatrixToQuaternion(rotation));
      expect(rotationDistance(rotation, actual)).toBeLessThan(1e-8);
    }
  });

  it('uses the shortest sign-equivalent path and preserves slerp endpoints', () => {
    const start = rotationMatrixToQuaternion(rpyToRotation({ roll: 0.2, pitch: 0.1, yaw: -0.4 }));
    const end = rotationMatrixToQuaternion(rpyToRotation({ roll: -0.7, pitch: 0.5, yaw: 1.1 }));
    const [shortStart, shortEnd] = shortestPathQuaternion(start, end.map((value) => -value));
    expect(quaternionDot(shortStart, shortEnd)).toBeGreaterThanOrEqual(0);
    expect(rotationDistance(quaternionToRotationMatrix(start), quaternionToRotationMatrix(slerp(start, end, 0)))).toBeLessThan(1e-9);
    expect(rotationDistance(quaternionToRotationMatrix(end), quaternionToRotationMatrix(slerp(start, end, 1)))).toBeLessThan(1e-9);
    expect(Math.hypot(...slerp(start, end, 0.5))).toBeCloseTo(1, 12);
  });

  it('rejects invalid quaternions and interpolation amounts', () => {
    expect(() => quaternionToRotationMatrix([0, 0, 0, 0])).toThrow(/zero quaternion/);
    expect(() => slerp([0, 0, 0, 1], [0, 0, 0, 1], Number.NaN)).toThrow(/finite/);
  });
});
