import { describe, expect, it } from 'vitest';
import { Simulation } from '../src/core/Simulation';
import { analyzeSingularity } from '../src/kinematics/Singularity';

describe('simulation singularity integration', () => {
  it('caches the analysis and invalidates it when joints or DH geometry change', () => {
    const sim = new Simulation();
    const initial = sim.singularity;
    expect(sim.singularity).toBe(initial);

    sim.setCollisionMode('off');
    const moved = sim.q;
    moved[0] += 0.2;
    sim.setJoints(moved);
    const afterMove = sim.singularity;
    expect(afterMove).not.toBe(initial);
    expect(sim.singularity).toBe(afterMove);

    sim.setDH(0, 'a', sim.config.dh[0].a + 0.01);
    expect(sim.singularity).not.toBe(afterMove);
  });

  it('annotates IK solutions with singularity levels without changing the solver', () => {
    const sim = new Simulation();
    sim.setCollisionMode('off');
    const result = sim.runIK(sim.currentPoseAsTarget(), { randomSeeds: 0 });

    expect(result.best).not.toBeNull();
    const best = result.best;
    if (!best) throw new Error('Current-pose IK did not produce its expected solution.');
    expect(best.singularityLevel).toBe(analyzeSingularity(sim.config.dh, best.q, sim.config.singularity).level);
    result.solutions.forEach((solution) => expect(solution.singularityLevel).toBeDefined());
  });
});
