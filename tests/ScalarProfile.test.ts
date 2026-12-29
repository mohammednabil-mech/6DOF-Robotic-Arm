import { describe, expect, it } from 'vitest';
import { ScalarProfile } from '../src/trajectory/ScalarProfile';

describe('Cartesian scalar profile', () => {
  it('respects speed and acceleration limits and ends at the exact path length', () => {
    const profile = new ScalarProfile(0.7, 0.25, 0.8);
    for (let i = 0; i <= 500; i++) {
      const sample = profile.sample(profile.duration * i / 500);
      expect(sample.distance).toBeGreaterThanOrEqual(-1e-12);
      expect(sample.distance).toBeLessThanOrEqual(0.7 + 1e-12);
      expect(sample.velocity).toBeLessThanOrEqual(0.25 + 1e-12);
      expect(sample.velocity).toBeGreaterThanOrEqual(-1e-12);
      expect(Math.abs(sample.acceleration)).toBeLessThanOrEqual(0.8 + 1e-12);
    }
    expect(profile.sample(0).distance).toBe(0);
    expect(profile.sample(profile.duration).distance).toBe(0.7);
    expect(profile.sample(profile.duration).velocity).toBe(0);
    expect(profile.timeAtDistance(0.35)).toBeCloseTo(profile.duration / 2, 8);
  });

  it('validates path and dynamics inputs', () => {
    expect(() => new ScalarProfile(0, 0.25, 1)).toThrow(/length/);
    expect(() => new ScalarProfile(1, Number.NaN, 1)).toThrow(/speed/);
  });
});
