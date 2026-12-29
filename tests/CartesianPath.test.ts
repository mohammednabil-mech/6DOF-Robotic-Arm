import { describe, expect, it } from 'vitest';
import { rpyToRotation } from '../src/kinematics/Transformation';
import {
  CartesianPath, createArcPath, createHorizontalCirclePath, createLinePath, horizontalCirclePoints,
} from '../src/trajectory/CartesianPath';

const identity = rpyToRotation({ roll: 0, pitch: 0, yaw: 0 });

describe('Cartesian path geometry', () => {
  it('builds a line with analytic length and held/interpolated orientation', () => {
    const endRotation = rpyToRotation({ roll: 0, pitch: 0, yaw: Math.PI / 2 });
    const held = createLinePath([0, 0, 0], [0, 3, 4], { startRotation: identity });
    expect(held.totalLength).toBe(5);
    held.positionAt(held.totalLength).forEach((value, i) => expect(value).toBeCloseTo([0, 3, 4][i], 12));
    held.poseAt(held.totalLength).rotation.flat().forEach((value, i) => expect(value).toBeCloseTo(identity.flat()[i], 12));
    const interpolated = createLinePath([0, 0, 0], [1, 0, 0], {
      orientationMode: 'interpolate', startRotation: identity, endRotation,
    });
    expect(interpolated.poseAt(0.5).rotation[1][0]).toBeCloseTo(Math.SQRT1_2, 10);
  });

  it('reproduces all three points on an analytic arc and supports full circles', () => {
    const start: [number, number, number] = [1, 0, 0];
    const via: [number, number, number] = [0, 1, 0];
    const end: [number, number, number] = [-1, 0, 0];
    const arc = createArcPath(start, via, end);
    expect(arc.totalLength).toBeCloseTo(Math.PI, 10);
    expect(arc.positionAt(0)).toEqual(start);
    arc.positionAt(arc.totalLength / 2).forEach((value, i) => expect(value).toBeCloseTo(via[i], 10));
    expect(arc.positionAt(arc.totalLength)).toEqual(end);
    const circle = createArcPath(start, via, end, { fullCircle: true, orientationMode: 'tangent' });
    expect(circle.totalLength).toBeCloseTo(2 * Math.PI, 10);
    expect(circle.positionAt(circle.totalLength)).toEqual(start);
    expect(circle.segments[0].label).toBe('Circle');
  });

  it('adds and labels an optional lead-in only when it exceeds one millimetre', () => {
    const currentPose = { position: [0, 0, 0] as [number, number, number], rotation: identity };
    const path = createLinePath([0.01, 0, 0], [0.02, 0, 0], { currentPose });
    expect(path.segments.map((segment) => segment.label)).toEqual(['Lead-in', 'Line']);
    expect(path.leadInLength).toBeCloseTo(0.01, 12);
    const near = createLinePath([0.0005, 0, 0], [0.01, 0, 0], { currentPose });
    expect(near.segments).toHaveLength(1);
    expect(() => createLinePath([0.01, 0, 0], [0.02, 0, 0], { orientationMode: 'tangent' })).toThrow(/arc paths/);
  });

  it('aligns the tool x-axis with the arc tangent after a tangent-mode lead-in', () => {
    const currentPose = { position: [1, -0.1, 0] as [number, number, number], rotation: identity };
    const path = createArcPath([1, 0, 0], [0, 1, 0], [-1, 0, 0], {
      orientationMode: 'tangent',
      startRotation: identity,
      currentPose,
    });
    const rotation = path.poseAt(path.leadInLength).rotation;
    [rotation[0][0], rotation[1][0], rotation[2][0]].forEach((value, index) =>
      expect(value).toBeCloseTo([0, 1, 0][index], 10));
  });

  it('computes a horizontal-circle preset and rejects degenerate geometry', () => {
    const points = horizontalCirclePoints([0.2, -0.1, 0.4], 0.3);
    expect(Math.hypot(points.start[0] - 0.2, points.start[1] + 0.1)).toBeCloseTo(0.3, 12);
    const circle = createHorizontalCirclePath([0, 0, 0], 0.25);
    expect(circle.totalLength).toBeCloseTo(2 * Math.PI * 0.25, 10);
    expect(() => createLinePath([0, 0, 0], [0, 0, 0])).toThrow(/nonzero separation/);
    expect(() => createArcPath([0, 0, 0], [1, 0, 0], [2, 0, 0])).toThrow(/non-collinear/);
    expect(() => createArcPath([0, 0, 0], [1, 0, 0], [0, 1, 0], {
      leadInThreshold: Number.NaN,
    })).toThrow(/Lead-in threshold/);
    expect(circle).toBeInstanceOf(CartesianPath);
  });
});
