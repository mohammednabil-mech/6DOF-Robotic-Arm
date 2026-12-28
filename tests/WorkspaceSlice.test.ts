import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { sliceWorkspace, workspaceExtents } from '../src/kinematics/WorkspaceSlice';
import { sampleWorkspace, WorkspaceSamples } from '../src/kinematics/WorkspaceSampler';
import { Vec3 } from '../src/kinematics/Transformation';

const points: Vec3[] = [
  [0.1, 0.2, 0.3],
  [0.4, 0.5, 0.6],
  [-0.1, 0.2, 0.8],
  [0.2, -0.5, 0.3],
];
const workspace: WorkspaceSamples = {
  points: new Float32Array(points.flat()),
  count: points.length,
  voxelSize: 0.1,
  occupied: new Set(),
  minRadius: 0,
  maxRadius: 1,
  bounds: { min: [-0.1, -0.5, 0.3], max: [0.4, 0.5, 0.8] },
};

describe('workspace cross-section slices', () => {
  it('selects points in XZ, XY and YZ slabs, including the slab boundaries', () => {
    const stored = points.map((_, i) => [
      workspace.points[3 * i], workspace.points[3 * i + 1], workspace.points[3 * i + 2],
    ] as Vec3);
    expect(sliceWorkspace(workspace, 'XZ', stored[0][1], 0)).toEqual([stored[0], stored[2]]);
    expect(sliceWorkspace(workspace, 'XY', stored[0][2], 0)).toEqual([stored[0], stored[3]]);
    expect(sliceWorkspace(workspace, 'YZ', stored[0][0], 0)).toEqual([stored[0]]);
    expect(sliceWorkspace(workspace, 'XZ', 0.25, 0.1001)).toHaveLength(2);
  });

  it('rejects invalid slab values', () => {
    expect(() => sliceWorkspace(workspace, 'XY', Number.NaN, 0.1)).toThrow('offset must be finite');
    expect(() => sliceWorkspace(workspace, 'XY', 0, -0.1)).toThrow('thickness must be finite and nonnegative');
  });

  it('exposes the sampled bounds and radius without recomputing or expanding them', () => {
    const sampled = sampleWorkspace(createDefaultConfig().dh, createDefaultConfig().limits, 128, 19, 0.08);
    const extents = workspaceExtents(sampled);
    expect(extents.min).toEqual(sampled.bounds.min);
    expect(extents.max).toEqual(sampled.bounds.max);
    expect(extents.extent).toEqual(sampled.bounds.max.map((value, i) => value - sampled.bounds.min[i]));
    expect(extents.maxRadius).toBe(sampled.maxRadius);
  });
});
