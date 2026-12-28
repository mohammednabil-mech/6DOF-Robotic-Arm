import { describe, expect, it } from 'vitest';
import { CollisionBody, collides, collisionBodies, getObstacles, stopAtContact } from '../src/core/Collision';
import { filterIKCollisions, Simulation } from '../src/core/Simulation';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { IKResult, IKSolution } from '../src/kinematics/InverseKinematics';
import { formatLength } from '../src/visualization/Dimensions';

const config = createDefaultConfig();
const obstacles = getObstacles(config);
const free = (q: readonly number[]) => !collides(collisionBodies(config, q), obstacles).colliding;

function downwardPose(): number[] | undefined {
  const sweep = [-1.9, -1.5, -1.1, -0.7, -0.3, 0.3, 0.7, 1.1, 1.5, 1.9];
  for (const q2 of sweep) for (const q3 of sweep) {
    const q = [0, q2, q3, 0, 0, 0];
    const result = collides(collisionBodies(config, q), obstacles);
    if (result.hits.some((hit) => hit.jointIndex >= 3 && hit.obstacle === 'table top')) return q;
  }
  return undefined;
}

describe('table collision checking', () => {
  it('keeps the home and zero poses clear of the workbench', () => {
    expect(free(config.homeAngles)).toBe(true);
    expect(free([0, 0, 0, 0, 0, 0])).toBe(true);
  });

  it('detects a forearm or tool pushed down through the tabletop', () => {
    const q = downwardPose();
    expect(q).toBeDefined();
    expect(collides(collisionBodies(config, q!), obstacles).colliding).toBe(true);
  });

  it('leaves a capsule 5 mm above the table free and detects it below', () => {
    const body = (z: number): CollisionBody[] => [{
      jointIndex: 4, start: [0, 0, z], end: [0, 0, z], radius: 0.001,
    }];
    expect(collides(body(0.005), obstacles).colliding).toBe(false);
    expect(collides(body(-0.005), obstacles).colliding).toBe(true);
  });

  it('stops at the last free pose near the collision boundary', () => {
    const destination = downwardPose();
    expect(destination).toBeDefined();
    const boundary = stopAtContact([0, 0, 0, 0, 0, 0], destination!, free);
    expect(free(boundary)).toBe(true);
    const candidate = boundary.map((angle, i) => angle + (destination![i] - angle) * 1e-3);
    expect(free(candidate)).toBe(false);
  });

  it('filters colliding converged IK solutions and reports when all are rejected', () => {
    const solution = (q: number[]): IKSolution => ({
      q, converged: true, iterations: 3, positionError: 0, orientationError: 0, seedIndex: 0, atLimits: [],
    });
    const base: IKResult = {
      status: 'converged',
      solutions: [solution([0]), solution([1])],
      best: solution([0]),
      message: 'Converged',
      seedsTried: 2,
      maxReach: 1,
      targetDistance: 0.5,
      elapsedMs: 1,
    };
    const partial = filterIKCollisions(base, (q) => q[0] === 0);
    expect(partial.solutions).toHaveLength(1);
    expect(partial.best?.q).toEqual([0]);
    expect(partial.collisionRejected).toBe(1);
    const rejected = filterIKCollisions(base, () => false);
    expect(rejected.status).toBe('failed');
    expect(rejected.collisionRejected).toBe(2);
    expect(rejected.message).toBe('No valid solution: all 2 converged solutions collide with the table');
  });

  it('formats real lengths as millimetre labels', () => {
    expect(formatLength(1.5)).toBe('1500 mm');
    expect(formatLength(1)).toBe('1000 mm');
    expect(formatLength(0.75)).toBe('750 mm');
  });

  it('stops a direct move at contact, while warn and off preserve their modes', () => {
    const destination = downwardPose();
    expect(destination).toBeDefined();
    const sim = new Simulation(config);
    let hits = 0;
    sim.on('collision', (value) => { hits = value.length; });

    sim.setJoints(destination!);
    expect(free(sim.q)).toBe(true);
    expect(sim.status.label.startsWith('Collision:')).toBe(true);
    expect(hits).toBeGreaterThan(0);

    sim.setCollisionMode('warn');
    sim.setJoints(destination!);
    expect(sim.q).toEqual(destination);
    expect(sim.status.level).toBe('warn');

    sim.setCollisionMode('off');
    expect(hits).toBe(0);
    sim.setJoints(destination!);
    expect(sim.q).toEqual(destination);
  });

  it('includes configured work objects as collision obstacles', () => {
    const objectConfig = createDefaultConfig();
    objectConfig.environment.objects.push({
      id: 'fixture', shape: 'box', size: [0.1, 0.2, 0.3], position: [0.6, 0.3, 0.2], color: '#888888',
    });
    const objectObstacles = getObstacles(objectConfig);
    const fixture = objectObstacles.find((obstacle) => obstacle.name === 'work object fixture');
    expect(fixture?.type).toBe('aabb');
    if (fixture?.type !== 'aabb') throw new Error('Expected work-object AABB obstacle.');
    expect(fixture.min[0]).toBeCloseTo(0.55);
    expect(fixture.min[1]).toBeCloseTo(0.2);
    expect(fixture.min[2]).toBeCloseTo(0.05);
    expect(fixture.max[0]).toBeCloseTo(0.65);
    expect(fixture.max[1]).toBeCloseTo(0.4);
    expect(fixture.max[2]).toBeCloseTo(0.35);
    expect(collides([{
      jointIndex: 6, start: [0.6, 0.3, 0.2], end: [0.6, 0.3, 0.2], radius: 0.01,
    }], objectObstacles).hits).toContainEqual({ jointIndex: 6, obstacle: 'work object fixture' });
  });

  it('validates environment edits before rebuilding collision state', () => {
    const sim = new Simulation(createDefaultConfig());
    const invalid = JSON.parse(JSON.stringify(sim.config.environment));
    invalid.mount.backInset = 0.1;
    expect(sim.setEnvironment(invalid)).toContain('base plate must stay fully on the tabletop');
    expect(sim.config.environment.mount.backInset).toBe(0.3);

    const valid = JSON.parse(JSON.stringify(sim.config.environment));
    valid.table.width = 2.2;
    expect(sim.setEnvironment(valid)).toBeNull();
    expect(sim.config.environment.table.width).toBe(2.2);
  });

  it('refuses a trajectory containing a colliding segment', () => {
    const destination = downwardPose();
    expect(destination).toBeDefined();
    const sim = new Simulation(config);
    sim.planner.addWaypoint(sim.q);
    sim.planner.addWaypoint(destination!);
    sim.playTrajectory();
    expect(sim.planner.state).toBe('idle');
    expect(sim.status.label).toBe('Trajectory collision');
    expect(sim.logs[sim.logs.length - 1]?.message).toContain('segment 1, J');
  });
});
