import { describe, expect, it } from 'vitest';
import { COLLISION_MARGIN } from '../src/core/Collision';
import { Simulation } from '../src/core/Simulation';
import { createDefaultConfig } from '../src/core/RobotConfig';
import {
  computeReachMap,
  isReachMapPointSolved,
  TABLE_REACH_MAP_DEFAULTS,
} from '../src/kinematics/TableReachMap';

describe('table reach map', () => {
  it('solves a point in front of the robot and rejects a point three metres away', () => {
    const config = createDefaultConfig();
    const z = config.visual.gripperCollisionRadius + 2 * COLLISION_MARGIN;
    expect(isReachMapPointSolved(config, [0.55, 0, z])).toBe(true);
    expect(isReachMapPointSolved(config, [3, 0, z])).toBe(false);
  });

  it('reports area coverage and leaves the live simulation unchanged', () => {
    const sim = new Simulation();
    const before = {
      q: [...sim.q],
      target: JSON.stringify(sim.ikTarget),
      config: JSON.stringify(sim.config),
      workspace: sim.workspace,
    };
    const result = computeReachMap(sim.config, {
      spacing: TABLE_REACH_MAP_DEFAULTS.comparisonSpacing * 2.5,
      approach: 'any',
      z: sim.config.visual.gripperCollisionRadius + 2 * COLLISION_MARGIN,
    });

    expect(result.cells.length).toBeGreaterThan(0);
    expect(result.coverage).toBeGreaterThan(0);
    expect(result.coverage).toBeLessThan(100);
    expect(result.maximumSolvedRadius).toBeGreaterThan(0);
    expect(sim.q).toEqual(before.q);
    expect(JSON.stringify(sim.ikTarget)).toBe(before.target);
    expect(JSON.stringify(sim.config)).toBe(before.config);
    expect(sim.workspace).toBe(before.workspace);
  });
});
