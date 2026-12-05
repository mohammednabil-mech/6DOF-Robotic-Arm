import { DHRow } from './DHParameters';
import { forwardKinematics } from './ForwardKinematics';
import { JointLimit } from './Limits';
import { Vec3 } from './Transformation';
import { mulberry32 } from '../math/LinearAlgebra';

/** Monte-Carlo sample of tool-origin positions reachable by random joint vectors within limits. */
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

const voxelKey = (p: Vec3, size: number): number => {
  const ix = Math.floor(p[0] / size) + 512, iy = Math.floor(p[1] / size) + 512, iz = Math.floor(p[2] / size) + 512;
  return (ix * 1024 + iy) * 1024 + iz;
};

export function sampleWorkspace(
  dh: readonly DHRow[], limits: readonly JointLimit[], count = 40000, seed = 7, voxelSize = 0.08,
): WorkspaceSamples {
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
    occupied.add(voxelKey(p, voxelSize));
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
  return { inside: ws.occupied.has(voxelKey(p, ws.voxelSize)), nearest: best };
}
