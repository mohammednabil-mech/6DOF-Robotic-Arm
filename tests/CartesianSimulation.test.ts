import { describe, expect, it } from 'vitest';
import { Simulation } from '../src/core/Simulation';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { rpyToRotation } from '../src/kinematics/Transformation';
import { createLinePath } from '../src/trajectory/CartesianPath';

describe('Cartesian simulation integration', () => {
  it('plans incrementally without changing live joints, target, or joint waypoints', () => {
    const sim = new Simulation(createDefaultConfig());
    sim.setCollisionMode('off');
    const q = sim.q.slice();
    const start = sim.fk;
    const rotation = rpyToRotation(start.rpy);
    const path = createLinePath(start.position, [start.position[0], start.position[1] + 0.02, start.position[2]], {
      startRotation: rotation,
      currentPose: { position: start.position, rotation },
    });
    sim.planner.addWaypoint(q);
    sim.planner.addWaypoint(q.map((angle, index) => angle + (index === 0 ? 0.01 : 0)));
    const target = JSON.stringify(sim.ikTarget);
    const waypoints = JSON.stringify(sim.planner.waypoints);
    const settings = { ...sim.config.cartesian, spacing: 0.002, pointsPerFrame: 2 };
    const plan = sim.planCartesian(path, settings);

    expect(plan.status).toBe('planning');
    sim.tick(1 / 60);
    expect(plan.processedSamples).toBe(2);
    while (plan.status === 'planning') sim.tick(1 / 60);
    expect(plan.status).toBe('ok');
    expect(sim.q).toEqual(q);
    expect(JSON.stringify(sim.ikTarget)).toBe(target);
    expect(JSON.stringify(sim.planner.waypoints)).toBe(waypoints);
  });

  it('cancels an incremental plan without applying partial samples', () => {
    const sim = new Simulation(createDefaultConfig());
    sim.setCollisionMode('off');
    const q = sim.q.slice();
    const start = sim.fk;
    const rotation = rpyToRotation(start.rpy);
    const path = createLinePath(start.position, [start.position[0], start.position[1] + 0.02, start.position[2]], {
      startRotation: rotation,
      currentPose: { position: start.position, rotation },
    });
    const target = JSON.stringify(sim.ikTarget);
    const plan = sim.planCartesian(path, { ...sim.config.cartesian, spacing: 0.002, pointsPerFrame: 2 });
    sim.tick(1 / 60);
    expect(plan.processedSamples).toBe(2);
    sim.cancelCartesianPlan();
    sim.tick(1 / 60);
    expect(plan.status).toBe('cancelled');
    expect(sim.q).toEqual(q);
    expect(JSON.stringify(sim.ikTarget)).toBe(target);
  });

  it('keeps joint and Cartesian path playback mutually exclusive', () => {
    const sim = new Simulation(createDefaultConfig());
    sim.setCollisionMode('off');
    const q = sim.q.slice();
    const start = sim.fk;
    const rotation = rpyToRotation(start.rpy);
    const path = createLinePath(start.position, [start.position[0], start.position[1] + 0.01, start.position[2]], {
      startRotation: rotation,
      currentPose: { position: start.position, rotation },
    });
    const plan = sim.planCartesian(path);
    while (plan.status === 'planning') sim.tick(1 / 60);
    expect(plan.status).toBe('ok');

    sim.planner.addWaypoint(q);
    sim.planner.addWaypoint(q.map((angle, index) => angle + (index === 0 ? 0.01 : 0)));
    sim.playTrajectory();
    expect(sim.planner.state).toBe('playing');
    sim.playCartesian();
    expect(sim.planner.state).toBe('paused');
    expect(sim.cartesianPlaybackState?.state).toBe('playing');
    sim.playTrajectory();
    expect(sim.cartesianPlaybackState?.state).toBe('paused');
    expect(sim.planner.state).toBe('playing');
  });

  it('holds the final Cartesian configuration after timed playback finishes', () => {
    const sim = new Simulation(createDefaultConfig());
    sim.setCollisionMode('off');
    const start = sim.fk;
    const rotation = rpyToRotation(start.rpy);
    const end: [number, number, number] = [start.position[0], start.position[1] + 0.01, start.position[2]];
    const path = createLinePath(start.position, end, {
      startRotation: rotation,
      currentPose: { position: start.position, rotation },
    });
    const plan = sim.planCartesian(path);
    while (plan.status === 'planning') sim.tick(1 / 60);
    expect(plan.status).toBe('ok');
    sim.playCartesian();
    sim.tick((plan.quality?.totalDuration ?? 1) + 0.01);
    expect(sim.cartesianPlaybackState?.state).toBe('finished');
    expect(Math.abs(sim.fk.position[1] - end[1])).toBeLessThanOrEqual(sim.config.cartesian.positionTolerance);
    const finalQ = sim.q.slice();
    sim.tick(1 / 60);
    expect(sim.q).toEqual(finalQ);
  });

  it('refuses playback after a failed plan', () => {
    const sim = new Simulation(createDefaultConfig());
    sim.setCollisionMode('off');
    const start = sim.fk;
    const rotation = rpyToRotation(start.rpy);
    const path = createLinePath(start.position, [start.position[0] + 3, start.position[1], start.position[2]], {
      startRotation: rotation,
      currentPose: { position: start.position, rotation },
      orientationMode: 'free',
    });
    const plan = sim.planCartesian(path);
    while (plan.status === 'planning') sim.tick(1 / 60);
    expect(plan.status).toBe('unreachable');
    sim.playCartesian();
    expect(sim.cartesianPlaybackState).toBeNull();
    expect(sim.status.level).toBe('error');
  });
});
