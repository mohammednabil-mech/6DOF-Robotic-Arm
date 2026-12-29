import { describe, expect, it } from 'vitest';
import { BoxShape, ConvexShape, Vec3, aabbGap, aabbOf, clearanceAbovePlane, support } from '../src/collision/ConvexShapes';
import { boxBoxSeparation, shapeDistance } from '../src/collision/Gjk';
import { mulberry32 } from '../src/math/LinearAlgebra';
import { rpyToRotation } from '../src/kinematics/Transformation';

const axesOf = (roll: number, pitch: number, yaw: number): [Vec3, Vec3, Vec3] => {
  const R = rpyToRotation({ roll, pitch, yaw });
  return [0, 1, 2].map((c) => [R[0][c], R[1][c], R[2][c]] as Vec3) as [Vec3, Vec3, Vec3];
};
const identityAxes: [Vec3, Vec3, Vec3] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const box = (center: Vec3, half: Vec3, axes = identityAxes): BoxShape => ({ kind: 'box', center, half, axes });

/**
 * Exact optimality certificate. For unit n along pB − pA, the projected gap
 * min_B(n·x) − max_A(n·x) is a lower bound on the distance (separating-axis theorem),
 * and |pB − pA| is an upper bound when the witnesses lie on the shapes. Equality proves exactness.
 */
function certificateGap(A: ConvexShape, B: ConvexShape, pA: Vec3, pB: Vec3): { lower: number; upper: number } {
  const d: Vec3 = [pB[0] - pA[0], pB[1] - pA[1], pB[2] - pA[2]];
  const upper = Math.hypot(...d);
  const n: Vec3 = [d[0] / upper, d[1] / upper, d[2] / upper];
  const maxA = support(A, n), minB = support(B, [-n[0], -n[1], -n[2]]);
  const lower = (minB[0] * n[0] + minB[1] * n[1] + minB[2] * n[2]) - (maxA[0] * n[0] + maxA[1] * n[1] + maxA[2] * n[2]);
  return { lower, upper };
}

describe('GJK narrow phase', () => {
  it('matches analytic sphere–sphere, capsule–capsule and point–box distances', () => {
    expect(shapeDistance({ kind: 'sphere', center: [0, 0, 0], radius: 0.1 }, { kind: 'sphere', center: [0.5, 0, 0], radius: 0.2 }).distance)
      .toBeCloseTo(0.2, 9);
    const crossed = shapeDistance(
      { kind: 'capsule', a: [-1, 0, 0], b: [1, 0, 0], radius: 0.05 },
      { kind: 'capsule', a: [0, -1, 0.3], b: [0, 1, 0.3], radius: 0.05 },
    );
    expect(crossed.distance).toBeCloseTo(0.2, 9);
    expect(crossed.pointA[2]).toBeCloseTo(0.05, 9);
    expect(crossed.pointB[2]).toBeCloseTo(0.25, 9);
    // Sphere near a box corner: distance from centre to corner minus radius.
    const corner = shapeDistance({ kind: 'sphere', center: [0.2, 0.2, 0.2], radius: 0.01 }, box([0, 0, 0], [0.1, 0.1, 0.1]));
    expect(corner.distance).toBeCloseTo(Math.sqrt(3) * 0.1 - 0.01, 9);
  });

  it('reports penetration for overlapping margins and deep core overlap', () => {
    const shallow = shapeDistance({ kind: 'sphere', center: [0, 0, 0], radius: 0.1 }, { kind: 'sphere', center: [0.15, 0, 0], radius: 0.1 });
    expect(shallow.distance).toBeCloseTo(-0.05, 9);
    expect(shallow.deep).toBe(false);
    const deep = shapeDistance({ kind: 'capsule', a: [0, 0, 0], b: [1, 0, 0], radius: 0.02 }, box([0.5, 0, 0], [0.1, 0.1, 0.1]));
    expect(deep.deep).toBe(true);
    expect(deep.distance).toBeLessThanOrEqual(-0.02);
  });

  it('uses SAT depth for overlapping boxes and exact GJK distance for separated rotated boxes', () => {
    expect(boxBoxSeparation(box([0, 0, 0], [0.1, 0.1, 0.1]), box([0.18, 0, 0], [0.1, 0.1, 0.1]))).toBeCloseTo(-0.02, 12);
    expect(shapeDistance(box([0, 0, 0], [0.1, 0.1, 0.1]), box([0.18, 0, 0], [0.1, 0.1, 0.1])).distance).toBeCloseTo(-0.02, 12);
    // A cube rotated 45° about z: its edge reaches x = 0.1·√2.
    const rotated = box([0.5, 0, 0], [0.1, 0.1, 0.1], axesOf(0, 0, Math.PI / 4));
    expect(shapeDistance(box([0, 0, 0], [0.1, 0.1, 0.1]), rotated).distance).toBeCloseTo(0.4 - 0.1 * Math.SQRT2, 8);
  });

  it('computes exact cylinder and frustum distances including flat caps', () => {
    const cylinder: ConvexShape = { kind: 'cylinder', center: [0, 0, 0.5], axis: [0, 0, 1], radius: 0.1, halfHeight: 0.5 };
    expect(shapeDistance(cylinder, { kind: 'sphere', center: [0.3, 0, 0.5], radius: 0.05 }).distance).toBeCloseTo(0.15, 8);
    // Flat top: a capsule-shaped envelope would overestimate the cylinder here.
    expect(shapeDistance(cylinder, { kind: 'sphere', center: [0.1, 0, 1.2], radius: 0.05 }).distance).toBeCloseTo(0.15, 8);
    const frustum: ConvexShape = { kind: 'frustum', a: [0, 0, 0], b: [1, 0, 0], radiusA: 0.1, radiusB: 0.05 };
    // Point above the frustum mid-plane: slanted surface distance.
    const p: Vec3 = [0.5, 0, 0.3];
    const slope = Math.atan2(0.05, 1);
    const expected = (0.3 - 0.075) * Math.cos(slope);
    expect(shapeDistance(frustum, { kind: 'sphere', center: p, radius: 0 }).distance).toBeCloseTo(expected, 7);
  });

  it('is certified exact (separating-axis lower bound = witness distance) on random rotated pairs', () => {
    const rand = mulberry32(99);
    const r = () => rand() * 2 - 1;
    const shapes = (): ConvexShape[] => [
      box([r(), r(), r()], [0.05 + rand() * 0.2, 0.05 + rand() * 0.2, 0.05 + rand() * 0.2], axesOf(r() * 3, r() * 3, r() * 3)),
      { kind: 'cylinder', center: [r(), r(), r()], axis: axesOf(r() * 3, r() * 3, 0)[2], radius: 0.05 + rand() * 0.1, halfHeight: 0.05 + rand() * 0.2 },
      { kind: 'frustum', a: [r(), r(), r()], b: [r(), r(), r()], radiusA: 0.05 + rand() * 0.1, radiusB: 0.02 + rand() * 0.05 },
      { kind: 'capsule', a: [r(), r(), r()], b: [r(), r(), r()], radius: 0.02 + rand() * 0.05 },
    ];
    let compared = 0;
    for (let trial = 0; trial < 30; trial++) {
      const [A] = shapes().slice(trial % 4, trial % 4 + 1);
      const [B] = shapes().slice((trial + 1) % 4, (trial + 1) % 4 + 1);
      const gjk = shapeDistance(A, B);
      if (gjk.distance <= 0.01) continue;
      const { lower, upper } = certificateGap(A, B, gjk.pointA, gjk.pointB);
      expect(upper - lower).toBeLessThan(1e-6);
      expect(gjk.distance).toBeGreaterThanOrEqual(lower - 1e-6);
      expect(gjk.distance).toBeLessThanOrEqual(upper + 1e-12);
      compared++;
    }
    expect(compared).toBeGreaterThan(10);
  });

  it('gives tight AABBs, conservative AABB gaps and exact plane clearance', () => {
    const tilted: ConvexShape = { kind: 'cylinder', center: [0, 0, 0.3], axis: [Math.SQRT1_2, 0, Math.SQRT1_2], radius: 0.1, halfHeight: 0.2 };
    const bounds = aabbOf(tilted);
    expect(bounds.min[2]).toBeCloseTo(0.3 - 0.2 * Math.SQRT1_2 - 0.1 * Math.SQRT1_2, 12);
    expect(clearanceAbovePlane(tilted, 0).distance).toBeCloseTo(bounds.min[2], 12);
    const a = box([0, 0, 0], [0.1, 0.1, 0.1]), b = box([0.5, 0.5, 0], [0.1, 0.1, 0.1], axesOf(0, 0, 0.7));
    expect(aabbGap(aabbOf(a), aabbOf(b))).toBeLessThanOrEqual(shapeDistance(a, b).distance + 1e-12);
  });

  it('handles touching, coincident and degenerate inputs without NaN', () => {
    const touching = shapeDistance(box([0, 0, 0], [0.1, 0.1, 0.1]), box([0.2, 0, 0], [0.1, 0.1, 0.1]));
    expect(touching.distance).toBeCloseTo(0, 12);
    const same = shapeDistance({ kind: 'sphere', center: [1, 1, 1], radius: 0.1 }, { kind: 'sphere', center: [1, 1, 1], radius: 0.1 });
    expect(Number.isFinite(same.distance)).toBe(true);
    expect(same.distance).toBeLessThan(0);
    const point = shapeDistance({ kind: 'capsule', a: [0, 0, 0], b: [0, 0, 0], radius: 0 }, box([1, 0, 0], [0.1, 0.1, 0.1]));
    expect(point.distance).toBeCloseTo(0.9, 9);
  });
});
