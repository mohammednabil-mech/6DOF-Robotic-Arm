import { describe, expect, it } from 'vitest';
import { Simulation } from '../src/core/Simulation';
import { getObstacles } from '../src/core/Collision';
import { tableCenter } from '../src/core/RobotConfig';
import { EnvironmentModel } from '../src/visualization/Environment';

describe('manipulation object editing', () => {
  it('commits valid SI edits and derives tabletop support height from dimensions', () => {
    const sim = new Simulation();
    const controller = sim.manipulation;
    const cube = controller.getObject('cube-1')!;
    const result = controller.commitObjectEdit(cube.id, { positionXY: [0.4, 0.25], size: [0.05, 0.05, 0.05] });
    expect(result.valid).toBe(true);
    expect(cube.position).toEqual([0.4, 0.25, 0.025]);
    expect(cube.size).toEqual([0.05, 0.05, 0.05]);
  });

  it('rejects nonfinite, nonpositive, incompatible, overlapping, and out-of-table drafts without mutating state', () => {
    const sim = new Simulation();
    const controller = sim.manipulation;
    const cube = controller.getObject('cube-1')!;
    const originalPosition = [...cube.position];
    const originalSize = [...cube.size];

    expect(controller.validateObjectEdit(cube.id, { size: [0, 0.06, 0.06] }).message).toMatch(/Dimensions:/);
    expect(controller.validateObjectEdit(cube.id, { size: [Number.NaN, 0.06, 0.06] }).message).toMatch(/Dimensions:/);
    expect(controller.validateObjectEdit(cube.id, { positionXY: [0.45, 0] }).message).toMatch(/overlaps/);
    expect(controller.validateObjectEdit(cube.id, { positionXY: [10, 0.25] }).message).toMatch(/complete object footprint/);
    expect(controller.validateObjectEdit(cube.id, { size: [0.11, 0.11, 0.06] }).message).toMatch(/100\.00 mm maximum/);
    expect(controller.commitObjectEdit(cube.id, { size: [0, 0.06, 0.06] }).valid).toBe(false);
    expect(cube.position).toEqual(originalPosition);
    expect(cube.size).toEqual(originalSize);
  });

  it('keeps edits independent and synchronizes collision obstacles after commit', () => {
    const sim = new Simulation();
    const controller = sim.manipulation;
    const cube = controller.getObject('cube-1')!;
    const cylinder = controller.getObject('cylinder-1')!;
    const cylinderPosition = [...cylinder.position];
    controller.commitObjectEdit(cube.id, { positionXY: [0.4, 0.25] });
    expect(cylinder.position).toEqual(cylinderPosition);
    const internals = sim as unknown as { collisionMap: ReturnType<typeof getObstacles> };
    const obstacle = internals.collisionMap.find((entry) => entry.name === `work object ${cube.id}`)!;
    expect(obstacle.type).toBe('aabb');
    if (obstacle.type === 'aabb') expect(obstacle.min[0]).toBeCloseTo(0.37);
  });

  it('prevents edits to a held object and enforces complete footprints at table edges', () => {
    const sim = new Simulation();
    const controller = sim.manipulation;
    const cube = controller.getObject('cube-1')!;
    cube.grasped = true;
    expect(controller.validateObjectEdit(cube.id, { positionXY: [0.4, 0.25] }).message).toMatch(/held/);
    cube.grasped = false;
    const [cx] = tableCenter(sim.config.environment.table, sim.config.environment.mount);
    const maxX = cx + sim.config.environment.table.depth / 2 - cube.size[0] / 2;
    expect(controller.validateObjectEdit(cube.id, { positionXY: [maxX + 0.001, 0.25] }).valid).toBe(false);
  });

});
