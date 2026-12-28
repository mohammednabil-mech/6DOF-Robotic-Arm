import { Vec3 } from './Transformation';
import { WorkspaceSamples } from './WorkspaceSampler';

export type WorkspaceSlicePlane = 'XZ' | 'XY' | 'YZ';

export interface WorkspaceExtents {
  min: Vec3;
  max: Vec3;
  extent: Vec3;
  maxRadius: number;
}

/** Returns the sampler's measured per-axis bounds without altering its approximation. */
export function workspaceExtents(ws: WorkspaceSamples): WorkspaceExtents {
  return {
    min: [...ws.bounds.min],
    max: [...ws.bounds.max],
    extent: [
      ws.bounds.max[0] - ws.bounds.min[0],
      ws.bounds.max[1] - ws.bounds.min[1],
      ws.bounds.max[2] - ws.bounds.min[2],
    ],
    maxRadius: ws.maxRadius,
  };
}

/** Selects sampled points within a centered slab parallel to the requested cross-section. */
export function sliceWorkspace(
  ws: WorkspaceSamples,
  plane: WorkspaceSlicePlane,
  offset: number,
  thickness: number,
): Vec3[] {
  if (!Number.isFinite(offset)) throw new RangeError('Slice offset must be finite.');
  if (!Number.isFinite(thickness) || thickness < 0) throw new RangeError('Slice thickness must be finite and nonnegative.');
  const normalAxis = plane === 'XZ' ? 1 : plane === 'XY' ? 2 : 0;
  const halfThickness = thickness / 2;
  const points: Vec3[] = [];
  for (let i = 0; i < ws.count; i++) {
    const point: Vec3 = [ws.points[3 * i], ws.points[3 * i + 1], ws.points[3 * i + 2]];
    if (Math.abs(point[normalAxis] - offset) <= halfThickness) points.push(point);
  }
  return points;
}
