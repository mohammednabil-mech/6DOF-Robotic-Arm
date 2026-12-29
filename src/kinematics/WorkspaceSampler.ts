import { DHRow } from './DHParameters';
import { forwardKinematics } from './ForwardKinematics';
import { maxReach } from './InverseKinematics';
import { JointLimit } from './Limits';
import { Vec3 } from './Transformation';
import { mulberry32 } from '../math/LinearAlgebra';

/**
 * Monte-Carlo sample of tool-origin positions reachable by random joint vectors within limits.
 * Joint vectors are uniform in the joint-limit box (not uniform in Cartesian space); the point set and the
 * occupied-voxel set are a sampled approximation of the reachable position workspace (orientation is
 * not constrained), not an exact boundary: a free voxel may still be reachable and an occupied voxel
 * may contain unreachable points.
 */
export interface WorkspaceSamples {
  /** xyz triplets (m). */
  points: Float32Array;
  count: number;
  voxelSize: number;
  occupied: Set<number>;
  minRadius: number;
  maxRadius: number;
  bounds: { min: Vec3; max: Vec3 };
}

/**
 * Voxel index packing: 17 bits per axis (offset 2¹⁶), 51 bits in all, so keys are exact integers in a
 * double (< 2⁵³) and distinct voxels never share a key. Indices outside ±2¹⁶ are not representable.
 */
const VOXEL_HALF_RANGE = 65536;
const voxelKey = (p: Vec3, size: number): number | null => {
  const idx = [Math.floor(p[0] / size), Math.floor(p[1] / size), Math.floor(p[2] / size)];
  if (idx.some((i) => i < -VOXEL_HALF_RANGE || i >= VOXEL_HALF_RANGE)) return null;
  const [ix, iy, iz] = idx.map((i) => i + VOXEL_HALF_RANGE);
  return (ix * 2 * VOXEL_HALF_RANGE + iy) * 2 * VOXEL_HALF_RANGE + iz;
};

export function sampleWorkspace(
  dh: readonly DHRow[], limits: readonly JointLimit[], count = 40000, seed = 7, voxelSize = 0.08,
): WorkspaceSamples {
  if (!Number.isFinite(voxelSize) || voxelSize <= 0 || maxReach(dh) / voxelSize >= VOXEL_HALF_RANGE - 1) {
    throw new RangeError(`Voxel size must be positive and at least ${(maxReach(dh) / (VOXEL_HALF_RANGE - 1)).toExponential(2)} m for this robot.`);
  }
  const rand = mulberry32(seed);
  const points = new Float32Array(count * 3);
  const occupied = new Set<number>();
  const min: Vec3 = [Infinity, Infinity, Infinity];
  const max: Vec3 = [-Infinity, -Infinity, -Infinity];
  let rMin = Infinity, rMax = 0;
  for (let i = 0; i < count; i++) {
    const q = limits.map((l) => l.min + rand() * (l.max - l.min));
    const p = forwardKinematics(dh, q).position;
    points[3 * i] = p[0]; points[3 * i + 1] = p[1]; points[3 * i + 2] = p[2];
    occupied.add(voxelKey(p, voxelSize)!); // in range: |p| ≤ maxReach(dh) (checked above)
    for (let k = 0; k < 3; k++) { min[k] = Math.min(min[k], p[k]); max[k] = Math.max(max[k], p[k]); }
    const r = Math.hypot(p[0], p[1], p[2]);
    rMin = Math.min(rMin, r); rMax = Math.max(rMax, r);
  }
  return { points, count, voxelSize, occupied, minRadius: rMin, maxRadius: rMax, bounds: { min, max } };
}

/** Approximate membership test: is the point in a voxel that contains at least one sample? */
export function checkAgainstWorkspace(ws: WorkspaceSamples, p: Vec3): { inside: boolean; nearest: number } {
  let best = Infinity;
  for (let i = 0; i < ws.count; i++) {
    const d = Math.hypot(ws.points[3 * i] - p[0], ws.points[3 * i + 1] - p[1], ws.points[3 * i + 2] - p[2]);
    if (d < best) best = d;
  }
  const key = voxelKey(p, ws.voxelSize);
  return { inside: key !== null && ws.occupied.has(key), nearest: best };
}
