import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { Simulation } from '../src/core/Simulation';
import { presetPositions } from '../src/core/TargetValidation';

// The two far corners of the 2.0 x 1.3 m table are further away than the arm can stretch.
const OUT_OF_REACH = ['Front-left corner', 'Front-right corner'];

describe('table presets with the default setup', () => {
  for (const preset of presetPositions(createDefaultConfig())) {
    const reachable = !OUT_OF_REACH.includes(preset.label);
    it(`${reachable ? 'solves' : 'rejects out-of-reach'} "${preset.label}"`, () => {
      const sim = new Simulation(createDefaultConfig());
      const result = sim.runIK({ position: preset.position, rpy: sim.ikTarget.rpy }, { mode: 'position' });
      expect(result.status === 'converged', result.message).toBe(reachable);
    });
  }
});
