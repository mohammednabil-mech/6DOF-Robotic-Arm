import { describe, expect, it } from 'vitest';
import { Simulation } from '../src/core/Simulation';
import { collides, collisionBodies } from '../src/core/Collision';
import { createDefaultConfig } from '../src/core/RobotConfig';

const deg = Math.PI / 180;

/** Ticks 5 s of simulated time: a Random glide lasts at least 1 s and at most the profiled joint move. */
function settle(sim: Simulation): void {
  for (let i = 0; i < 300; i++) sim.tick(1 / 60);
}

describe('Phase 6 · Random pose respects collision checking', () => {
  it('with collision checking on, every random pose is collision-free and reached without a contact stop', () => {
    for (const seed of [1, 2, 3, 4, 5, 6, 7, 8]) {
      const sim = new Simulation();
      sim.setMotionMode('instant');
      const contacts: number[] = [];
      sim.on('collision', (hits) => { if (hits.length) contacts.push(hits.length); });
      const moved = sim.randomPose(seed);
      const target = sim.commandedJoints.slice();
      settle(sim);
      expect(sim.checkCollisionAt(target).hits, `seed ${seed} target`).toEqual([]);
      expect(contacts, `seed ${seed}`).toEqual([]);
      sim.q.forEach((value, joint) => expect(value).toBeCloseTo(target[joint], 9));
      expect(moved).toBe(true);
    }
  });

  it('with collision checking off, Random keeps the unfiltered behaviour (central 70 % of each range)', () => {
    const sim = new Simulation();
    sim.setCollisionMode('off');
    expect(sim.randomPose(3)).toBe(true);
    sim.commandedJoints.forEach((value, joint) => {
      const { min, max } = sim.config.limits[joint];
      expect(value).toBeGreaterThanOrEqual(min + 0.15 * (max - min) - 1e-12);
      expect(value).toBeLessThanOrEqual(min + 0.85 * (max - min) + 1e-12);
    });
  });
});

describe('Phase 6 · documented geometry constraint (Robot panel assumption)', () => {
  it('the upper arm (J2 link) first touches the J1 column end cap at q2 ≈ +4.5°, independent of q3', () => {
    const config = createDefaultConfig();
    const capContact = (q2: number, q3: number) => collides(collisionBodies(config, [0, q2 * deg, q3 * deg, 0, 0, 0]), [], undefined, config)
      .hits.some((hit) => `${hit.component} ${hit.obstacle}`.includes('J1 d-link') && `${hit.component} ${hit.obstacle}`.includes('J2 a-link'));
    for (const q3 of [-60, 0, 55, 90]) {
      expect(capContact(4.3, q3), `q3=${q3}`).toBe(false);
      expect(capContact(4.7, q3), `q3=${q3}`).toBe(true);
    }
    // The configured limit is wider than the geometry allows; the collision checker, not the limit, enforces it.
    expect(config.limits[1].max).toBeCloseTo(110 * deg, 12);
  });
});
