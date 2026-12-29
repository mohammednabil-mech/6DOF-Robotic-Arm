import { describe, expect, it } from 'vitest';
import { CollisionBody, collides, collisionBodies, firstCollisionOnJointSegment, getObstacles, stopAtContact } from '../src/core/Collision';
import { filterIKCollisions, Simulation } from '../src/core/Simulation';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { IKResult, IKSolution } from '../src/kinematics/InverseKinematics';
import { formatLength } from '../src/visualization/Dimensions';
import { EnvironmentModel } from '../src/visualization/Environment';
import { analyzeGrasp } from '../src/manipulation/Grasp';
import { rotationOf, rotationToRPY } from '../src/kinematics/Transformation';
import { defaultIKOptions, solveIK } from '../src/kinematics/InverseKinematics';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { VISUAL_SETTINGS } from '../src/visualization/VisualSettings';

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
  it('configures and renders a collidable open-top bin with a clear entry above its walls', () => {
    const { bin } = config.environment;
    const binObstacles = obstacles.filter((obstacle) => obstacle.name.startsWith('collection bin'));
    expect(binObstacles.map((obstacle) => obstacle.name).sort()).toEqual([
      'collection bin back wall', 'collection bin bottom', 'collection bin front wall',
      'collection bin left wall', 'collection bin right wall',
    ]);
    const probe = (name: string, at: [number, number, number]): CollisionBody => ({
      jointIndex: 6, component: name, start: at, end: at, radius: 0.004,
    });
    expect(collides([probe('wall probe', [bin.position[0] - bin.width / 2, bin.position[1], 0.06])], binObstacles)
      .hits.some((hit) => hit.obstacle === 'collection bin left wall')).toBe(true);
    expect(collides([probe('bottom probe', [bin.position[0], bin.position[1], bin.bottomThickness / 2])], binObstacles)
      .hits.some((hit) => hit.obstacle === 'collection bin bottom')).toBe(true);
    expect(collides([probe('opening probe', [bin.position[0], bin.position[1], bin.wallHeight + bin.bottomThickness + 0.02])], binObstacles).colliding)
      .toBe(false);

    const rendered = new EnvironmentModel(config, []).root;
    const names: string[] = [];
    rendered.traverse((object) => names.push(object.name));
    expect(names).toContain('collection bin bottom');
    expect(names.filter((name) => name.startsWith('collection bin ') && name.endsWith(' wall'))).toHaveLength(4);
    rendered.clear();
  });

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
    expect(rejected.message).toBe('No valid solution: all 2 converged solutions collide with obstacles');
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

  it('rechecks the current pose when collision checking is re-enabled', () => {
    const destination = downwardPose();
    expect(destination).toBeDefined();
    const sim = new Simulation(config);
    let hits = 0;
    sim.on('collision', (value) => { hits = value.length; });
    sim.setCollisionMode('off');
    sim.setJoints(destination!);
    expect(hits).toBe(0);
    expect(sim.status.label).toBe('Ready');

    sim.setCollisionMode('stop');
    expect(hits).toBeGreaterThan(0);
    expect(sim.status.label.startsWith('Collision:')).toBe(true);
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
    }], objectObstacles).hits).toContainEqual(expect.objectContaining({ jointIndex: 6, obstacle: 'work object fixture' }));
  });

  it('uses runtime manipulation objects once and gives them precedence over configured duplicates', () => {
    const sim = new Simulation(createDefaultConfig());
    const objects = sim.manipulation.getObjects();
    const runtime = objects[0];
    const configWithDuplicate = createDefaultConfig();
    configWithDuplicate.environment.objects.push({
      id: runtime.id, shape: 'box', size: [0.9, 0.9, 0.9], position: [2, 2, 2], color: '#000000',
    });
    const objectObstacles = getObstacles(configWithDuplicate, objects);
    const matches = objectObstacles.filter((obstacle) => obstacle.name === `work object ${runtime.id}`);
    expect(matches).toHaveLength(1);
    expect(matches[0]).toMatchObject({
      type: 'aabb',
      min: runtime.position.map((value, axis) => value - runtime.size[axis] / 2),
      max: runtime.position.map((value, axis) => value + runtime.size[axis] / 2),
    });
    expect(objectObstacles.filter((obstacle) => obstacle.name.startsWith('work object '))).toHaveLength(objects.length);
  });

  it('keeps runtime collision and rendered mesh positions in sync after a committed object move', () => {
    const sim = new Simulation(createDefaultConfig());
    const objects = sim.manipulation.getObjects();
    const object = objects[0];
    const environment = new EnvironmentModel(sim.config, objects);
    object.position = [0.4, 0.2, 0.03];
    sim.manipulation.selectObject(object.id);
    environment.syncWorkObjects(objects, null, null);
    const mesh = environment.root.getObjectByName(`work object ${object.id}`);
    expect(mesh?.position.toArray()).toEqual(object.position);
    const obstacle = (sim as unknown as { collisionMap: ReturnType<typeof getObstacles> }).collisionMap
      .find((item) => item.name === `work object ${object.id}`);
    expect(obstacle?.type).toBe('aabb');
    if (obstacle?.type !== 'aabb') throw new Error('Expected runtime object AABB obstacle.');
    expect(obstacle.min).toEqual(object.position.map((value, axis) => value - object.size[axis] / 2));
    expect(obstacle.max).toEqual(object.position.map((value, axis) => value + object.size[axis] / 2));
    environment.dispose();
  });

  // Phase 2: a held object is a robot body (virtual link 7) rigidly fixed to the TCP instead of a
  // moving obstacle with per-finger exceptions. It is removed from the obstacle world.
  it('carries a held object as a robot body: finger contact allowed, palm and arm contact reported', () => {
    const q = [0.4117483603, -1.2323691952, 0.0768742998, 0.0756716632, -1.4354239282, 0];
    const tcp = forwardKinematics(config.dh, q).endEffector;
    // 60 mm cube centred 30 mm in front of the TCP along the tool axis, gripped at 60 mm jaw gap.
    const objectInTcp = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0.0], [0, 0, 0, 1]];
    const payload = { objectId: 'cube-1', objectInTcp, shape: 'box' as const, size: [0.06, 0.06, 0.06] as const };
    const opening = 100 * 0.06 / (2 * config.visual.gripperFingerMaxTravel);
    const bodies = collisionBodies(config, q, opening, payload);
    expect(bodies.some((body) => body.component === 'payload cube-1')).toBe(true);
    const world = getObstacles(config, [new Simulation().manipulation.getObject('cube-1')!], 'cube-1', null);
    expect(world.some((obstacle) => obstacle.name === 'work object cube-1')).toBe(false);
    const result = collides(bodies, world, undefined, config);
    // Centred on the TCP (fingertip plane) the cube spans tool z ±30 mm, clear of the palm face at
    // −40.2 mm; the finger faces touch it exactly, which the ACM allows ('touch').
    expect(result.hits.some((hit) => hit.component === 'payload cube-1' || hit.obstacle === 'payload cube-1')).toBe(false);
    const shifted = { ...payload, objectInTcp: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -0.04], [0, 0, 0, 1]] };
    const deep = collides(collisionBodies(config, q, opening, shifted), world, undefined, config);
    expect(deep.hits.some((hit) => hit.obstacle === 'gripper palm' || hit.component === 'gripper palm')).toBe(true);
  });

  it('does not report the old oversized J6 envelope against the selected cube', () => {
    // The actual grasp pose (Grasp.analyzeGrasp) with the jaws at the pre-open gap: no part of the
    // robot, J6 included, touches the cube before the fingers close.
    const sim = new Simulation(createDefaultConfig());
    const object = sim.manipulation.getObject('cube-1')!;
    const candidate = analyzeGrasp(object, sim.config).candidates[0];
    const T = candidate.graspTcp;
    const raw = solveIK(
      sim.robot.dh,
      sim.robot.limits,
      { position: [T[0][3], T[1][3], T[2][3]], rpy: rotationToRPY(rotationOf(T)) },
      sim.q,
      { ...defaultIKOptions(), mode: 'pose', positionTolerance: 1e-6, orientationTolerance: 1e-5 },
    );
    expect(raw.status).toBe('converged');
    const q = raw.solutions[0].q;
    const result = collides(collisionBodies(sim.config, q, candidate.preOpenPercent), sim.collisionWorld, undefined, sim.config);
    expect(result.hits.filter((hit) => hit.obstacle === 'work object cube-1')).toEqual([]);
  });

  it('matches the rendered terminal J6 link length, taper and end cap', () => {
    const q = [0.4117483603, -1.2323691952, 0.0768742998, 0.0756716632, -1.4354239282, 0];
    const fk = forwardKinematics(config.dh, q);
    const origin = fk.frames[5].slice(0, 3).map((row) => row[3]) as [number, number, number];
    const axis = [0, 1, 2].map((column) => fk.frames[5][column][2]);
    // The rendered J6 d-link ends d6 − gripperCollisionLength behind the TCP (120 − 83 = 37 mm from frame 5).
    const end = origin.map((value, i) => value + axis[i] * (config.dh[5].d - config.visual.gripperCollisionLength));
    const bodies = collisionBodies(config, q);
    const link = bodies.find((body) => body.component === 'J6 d-link')!;
    const cap = bodies.find((body) => body.component === 'J6 d-link end cap')!;
    expect(link.end).toEqual(end);
    expect(link.radius).toBeCloseTo(config.visual.linkRadius[5]);
    expect(link.endRadius).toBeCloseTo(config.visual.linkRadius[5] * VISUAL_SETTINGS.linkTaperEndRatio);
    expect(cap.start).toEqual(end);
    expect(cap.radius).toBeCloseTo(config.visual.linkRadius[5] * VISUAL_SETTINGS.linkTaperEndRatio);
  });

  it('builds gripper palm, fingers, and pads from rendered dimensions and current opening', () => {
    const q = [0.4117483603, -1.2323691952, 0.0768742998, 0.0756716632, -1.4354239282, 0];
    const closed = collisionBodies(config, q, 0);
    const open = collisionBodies(config, q, 100);
    const byPart = (bodies: CollisionBody[], name: string) => bodies.find((body) => body.component === name)!;
    const palm = byPart(open, 'gripper palm');
    const palmDepth = config.visual.gripperCollisionLength * VISUAL_SETTINGS.gripperPalmDepthRatio;
    expect(palm.shape).toBe('oriented-box');
    expect(palm.halfExtents).toEqual([
      palmDepth / 2,
      config.visual.gripperCollisionRadius * VISUAL_SETTINGS.gripperPalmWidthRatio,
      palmDepth * VISUAL_SETTINGS.gripperPalmHeightRatio / 2,
    ]);
    const left = byPart(open, 'gripper left finger');
    const right = byPart(open, 'gripper right finger');
    const fingerThickness = config.visual.gripperFingerWidth / 2;
    const fingerLength = Math.min(config.visual.gripperFingerLength, config.visual.gripperCollisionLength);
    expect(left.halfExtents).toEqual([
      config.visual.gripperFingerWidth / 2, fingerThickness / 2, fingerLength / 2,
    ]);
    const openCenterOffset = config.visual.gripperFingerWidth / 4 + config.visual.gripperFingerMaxTravel;
    const closedCenterOffset = config.visual.gripperFingerWidth / 4;
    expect(Math.hypot(...left.start.map((value, i) => value - right.start[i]))).toBeCloseTo(2 * openCenterOffset);
    expect(Math.hypot(...byPart(closed, 'gripper left finger').start
      .map((value, i) => value - byPart(closed, 'gripper right finger').start[i]))).toBeCloseTo(2 * closedCenterOffset);
    expect(byPart(open, 'gripper left pad').halfExtents).toEqual([
      config.visual.gripperFingerWidth * VISUAL_SETTINGS.gripperPadWidthRatio / 2,
      Math.min(config.visual.gripperPadThickness, fingerThickness) / 2,
      fingerLength * VISUAL_SETTINGS.gripperFingerPadInsetRatio / 2,
    ]);
    expect(open.some((body) => body.component === 'gripper')).toBe(false);
  });

  it('retains exact sphere/cylinder obstacles and checks other unheld spheres', () => {
    const sim = new Simulation(createDefaultConfig());
    const objects = sim.manipulation.getObjects();
    const obstacles = getObstacles(sim.config, objects);
    const sphere = obstacles.find((obstacle) => obstacle.name === 'work object sphere-1');
    const cylinder = obstacles.find((obstacle) => obstacle.name === 'work object cylinder-1');
    expect(sphere).toMatchObject({ type: 'sphere', center: objects[2].position, radius: objects[2].size[0] / 2 });
    expect(cylinder).toMatchObject({
      type: 'vertical-cylinder', center: objects[1].position.slice(0, 2), radius: objects[1].size[0] / 2,
      minZ: objects[1].position[2] - objects[1].size[2] / 2,
      maxZ: objects[1].position[2] + objects[1].size[2] / 2,
    });
    if (sphere?.type !== 'sphere') throw new Error('Expected the educational sphere to use a sphere obstacle.');

    const q = [-0.1088856351, -0.9943531833, -0.3881466682, 0.0201729870, -0.6432515844, 0];
    const bodies = collisionBodies(sim.config, q, 0, 'cube-1');
    expect(collides(bodies, [sphere]).hits.some((hit) => hit.component === 'gripper left finger')).toBe(false);
    const finger = bodies.find((body) => body.component === 'gripper left finger')!;
    const otherObjectContactProbe = { type: 'sphere' as const, name: 'work object other', center: finger.start, radius: 0.001 };
    expect(collides(bodies, [otherObjectContactProbe]).hits).toContainEqual(expect.objectContaining({
      jointIndex: 6, obstacle: 'work object other', component: 'gripper left finger',
    }));
  });

  it('allows only intended finger/pad contact with the attached object and keeps palm/link hits', () => {
    const q = [0.4117483603, -1.2323691952, 0.0768742998, 0.0756716632, -1.4354239282, 0];
    const objectObstacle = getObstacles(createDefaultConfig(), [new Simulation().manipulation.getObject('cube-1')!])
      .find((obstacle) => obstacle.name === 'work object cube-1')!;
    const closedBodies = collisionBodies(config, q, 0);
    const heldBodies = collisionBodies(config, q, 0, 'cube-1');
    const leftFinger = closedBodies.find((body) => body.component === 'gripper left finger')!;
    const fingerProbe = {
      type: 'aabb' as const, name: 'work object cube-1',
      min: leftFinger.start.map((value) => value - 0.001) as [number, number, number],
      max: leftFinger.start.map((value) => value + 0.001) as [number, number, number],
    };
    expect(collides(closedBodies, [fingerProbe]).hits.some((hit) => hit.component === 'gripper left finger')).toBe(true);
    const contactHits = collides(heldBodies, [fingerProbe]).hits;
    expect(contactHits.some((hit) => hit.component === 'gripper left finger')).toBe(false);
    expect(collides(heldBodies, [objectObstacle]).hits.some((hit) => hit.obstacle === 'work object cube-1'
      && hit.component !== 'gripper left finger' && hit.component !== 'gripper right finger'
      && hit.component !== 'gripper left pad' && hit.component !== 'gripper right pad')).toBe(false);

    const palm = heldBodies.find((body) => body.component === 'gripper palm')!;
    const palmBox = {
      type: 'aabb' as const, name: 'palm probe',
      min: palm.start.map((value) => value - 0.001) as [number, number, number],
      max: palm.start.map((value) => value + 0.001) as [number, number, number],
    };
    expect(collides([palm], [palmBox]).hits).toContainEqual(expect.objectContaining({ jointIndex: 6, obstacle: 'palm probe', component: 'gripper palm' }));
    const link = heldBodies.find((body) => body.component === 'J2 a-link')!;
    const midpoint = link.start.map((value, i) => (value + link.end[i]) / 2) as [number, number, number];
    const linkBox = {
      type: 'aabb' as const, name: 'link probe',
      min: midpoint.map((value) => value - 0.001) as [number, number, number],
      max: midpoint.map((value) => value + 0.001) as [number, number, number],
    };
    expect(collides([link], [linkBox]).hits).toContainEqual(expect.objectContaining({ jointIndex: 2, obstacle: 'link probe', component: 'J2 a-link' }));
  });

  // Phase 2: the old capsule base reached z ≈ 0.23 m, so a box at z = 0.2 m was reported against
  // 'base'. The rendered pedestal is 30 mm tall; at z = 0.2 m the box sits inside the J1 column.
  it('includes the static base, turret and column against nearby configured objects', () => {
    const objectConfig = createDefaultConfig();
    objectConfig.environment.objects.push(
      { id: 'column fixture', shape: 'box', size: [0.05, 0.05, 0.05], position: [0, 0, 0.2], color: '#888888' },
      { id: 'pedestal fixture', shape: 'box', size: [0.02, 0.02, 0.02], position: [0.205, 0, 0.02], color: '#888888' },
      { id: 'turret fixture', shape: 'box', size: [0.02, 0.02, 0.02], position: [0.125, 0, 0.12], color: '#888888' },
    );
    const result = collides(collisionBodies(objectConfig, [0, 0, 0, 0, 0, 0]), getObstacles(objectConfig));
    expect(result.hits.some((hit) => hit.component === 'J1 d-link' && hit.obstacle === 'work object column fixture')).toBe(true);
    expect(result.hits.some((hit) => hit.component === 'base' && hit.obstacle === 'work object pedestal fixture')).toBe(true);
    expect(result.hits.some((hit) => hit.component === 'J1 turret' && hit.obstacle === 'work object turret fixture')).toBe(true);
  });

  it('checks non-adjacent components and excludes intentional adjacent overlap', () => {
    const component = (jointIndex: number, chainIndex: number, start: [number, number, number], end: [number, number, number]): CollisionBody => ({
      jointIndex, chainIndex, component: `link ${jointIndex}`, start, end, radius: 0.02,
    });
    const obstaclesOnly: [] = [];
    const adjacent = collides([
      component(1, 1, [0, 0, 0], [0.1, 0, 0]),
      component(2, 2, [0.1, 0, 0], [0.2, 0, 0]),
    ], obstaclesOnly);
    expect(adjacent.colliding).toBe(false);
    const separated = collides([
      component(1, 1, [0, 0, 0], [0.1, 0, 0]),
      component(4, 4, [0.05, 0, 0], [0.15, 0, 0]),
    ], obstaclesOnly);
    expect(separated.hits).toContainEqual(expect.objectContaining({ jointIndex: 1, obstacle: 'link 4', component: 'link 1' }));
  });

  it('detects an obstacle crossed between clear joint-space endpoints', () => {
    const sweptConfig = createDefaultConfig();
    sweptConfig.environment.objects.push({
      id: 'sweep fixture', shape: 'box', size: [0.025, 0.025, 0.05], position: [0.56, 0, 0.85], color: '#888888',
    });
    const sweptObstacles = getObstacles(sweptConfig);
    const from = [0.5, 0, 0, 0, 0, 0], to = [-0.5, 0, 0, 0, 0, 0];
    expect(collides(collisionBodies(sweptConfig, from), sweptObstacles).colliding).toBe(false);
    expect(collides(collisionBodies(sweptConfig, to), sweptObstacles).colliding).toBe(false);
    expect(firstCollisionOnJointSegment(sweptConfig, from, to, sweptObstacles)?.hits.some((hit) => hit.obstacle === 'work object sweep fixture')).toBe(true);
  });

  it('applies Stop, Warn and Off to a between-sample collision', () => {
    const sweptConfig = createDefaultConfig();
    sweptConfig.environment.objects.push({
      id: 'sweep fixture', shape: 'box', size: [0.025, 0.025, 0.05], position: [0.56, 0, 0.85], color: '#888888',
    });
    const from = [0.5, 0, 0, 0, 0, 0], to = [-0.5, 0, 0, 0, 0, 0];
    const stopped = new Simulation(sweptConfig);
    stopped.setJoints(from);
    stopped.setJoints(to);
    expect(stopped.q[0]).toBeGreaterThan(to[0]);
    expect(stopped.status.label.startsWith('Collision:')).toBe(true);

    const warned = new Simulation(sweptConfig);
    warned.setCollisionMode('warn');
    warned.setJoints(from);
    warned.setJoints(to);
    expect(warned.q).toEqual(to);
    expect(warned.status.label.startsWith('Collision warning:')).toBe(true);

    const unchecked = new Simulation(sweptConfig);
    unchecked.setCollisionMode('off');
    unchecked.setJoints(from);
    unchecked.setJoints(to);
    expect(unchecked.q).toEqual(to);
    expect(unchecked.status.label).toBe('Ready');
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
