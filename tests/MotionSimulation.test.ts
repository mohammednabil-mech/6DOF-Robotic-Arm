import { describe, expect, it } from 'vitest';
import { Simulation } from '../src/core/Simulation';
import { toRad } from '../src/kinematics/Transformation';

describe('realistic simulation motion', () => {
  it('queues slider commands and follows them within configured limits', () => {
    const sim = new Simulation();
    const start = sim.q[0];
    const command = start + toRad(25);
    sim.setJoint(0, command);
    expect(sim.motionMode).toBe('realistic');
    expect(sim.q[0]).toBe(start);
    expect(sim.commandedJoints[0]).toBeCloseTo(command);

    sim.tick(1 / 240);
    expect(sim.q[0]).toBeGreaterThan(start);
    expect(sim.q[0]).toBeLessThan(command);
    for (let step = 0; step < 1000; step++) sim.tick(1 / 240);
    expect(sim.q[0]).toBeCloseTo(command, 5);
  });

  it('preserves immediate behavior in Instant mode', () => {
    const sim = new Simulation();
    sim.setMotionMode('instant');
    const command = sim.q[0] + toRad(10);
    sim.setJoint(0, command);
    expect(sim.q[0]).toBeCloseTo(command);
    expect(sim.commandedJoints[0]).toBeCloseTo(command);
  });

  it('decelerates a moving servo command when Stop is pressed', () => {
    const sim = new Simulation();
    sim.setCollisionMode('off');
    sim.setJoint(0, sim.q[0] + toRad(80));
    for (let step = 0; step < 100; step++) sim.tick(1 / 240);
    const velocityBeforeStop = sim.motionState.velocity[0];
    expect(velocityBeforeStop).toBeGreaterThan(0);

    sim.stopMotion();
    sim.tick(2 / 240);
    const motion = sim.motionState;
    expect(motion.velocity[0]).toBeLessThan(velocityBeforeStop);
    expect(Math.abs(motion.acceleration[0])).toBeLessThanOrEqual(sim.config.dynamics.maxAcceleration[0] + 1e-8);
  });

  it('uses synchronized profiled glides within all configured limits', () => {
    const sim = new Simulation();
    sim.setCollisionMode('off');
    const target = sim.q.map((angle, i) => angle + toRad((i + 1) * 5));
    sim.glideTo(target, 0.1);
    for (let step = 0; step < 3000 && sim.status.label !== 'Ready'; step++) {
      sim.tick(1 / 240);
      sim.motionState.velocity.forEach((value, i) =>
        expect(Math.abs(value)).toBeLessThanOrEqual(sim.config.dynamics.maxVelocity[i] + 1e-9));
      sim.motionState.acceleration.forEach((value, i) =>
        expect(Math.abs(value)).toBeLessThanOrEqual(sim.config.dynamics.maxAcceleration[i] + 1e-9));
    }
    expect(sim.q).toEqual(target);
    expect(sim.motionState.velocity).toEqual(target.map(() => 0));
  });
});
