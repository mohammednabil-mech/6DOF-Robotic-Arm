import { describe, expect, it } from 'vitest';
import { Simulation } from '../src/core/Simulation';
import { CONTACT_TOLERANCE } from '../src/collision/CollisionChecker';
import { graspSettingsFor } from '../src/core/ManipulationObject';
import { heldObjectPose } from '../src/manipulation/Grasp';
import {
  BIN_SUPPORT_NAME, binContainment, binInterior, binPinchLimit, binPlacementCandidates, wristClearanceAboveTcp,
} from '../src/manipulation/ManipulationPlanner';

const OBJECTS = ['cube-1', 'cylinder-1', 'sphere-1'] as const;

function instantSim(): Simulation {
  const sim = new Simulation();
  sim.setMotionMode('instant');
  return sim;
}

/** Runs one object into the bin and records what the brief asks to verify, step by step. */
function pickIntoBin(sim: Simulation, id: string) {
  const c = sim.manipulation;
  const record = { executedHits: 0, attachedTicks: 0, maxAttachErrorM: 0, phases: [] as string[] };
  const offPhase = c.on('phase-change', (phase) => record.phases.push(phase));
  const offJoints = sim.on('joints', () => { if (sim.checkCollisionAt().hits.length) record.executedHits++; });
  c.selectObject(id);
  const destination = c.setBinDestination();
  expect(destination.ok, id).toBe(true);
  c.start();
  for (let ticks = 0; c.isRunningState() && ticks < 20000; ticks++) {
    sim.tick(1 / 60);
    const object = c.getObject(id)!;
    if (c.getAttachedObjectId() === id) {
      // Held: the object pose must be the TCP pose times the captured grasp transform.
      record.attachedTicks++;
      const expected = heldObjectPose(sim.fk.endEffector, object.graspTransform!);
      record.maxAttachErrorM = Math.max(record.maxAttachErrorM,
        Math.hypot(expected[0][3] - object.position[0], expected[1][3] - object.position[1], expected[2][3] - object.position[2]));
    }
  }
  offPhase(); offJoints?.();
  return record;
}

describe('collection bin geometry', () => {
  it('derives the interior from the bin configuration', () => {
    const sim = instantSim();
    const { bin } = sim.config.environment;
    const inside = binInterior(sim.config);
    expect(inside.bounds[1] - inside.bounds[0]).toBeCloseTo(bin.width - 2 * bin.wallThickness, 12);
    expect(inside.bounds[3] - inside.bounds[2]).toBeCloseTo(bin.depth - 2 * bin.wallThickness, 12);
    expect(inside.floorZ).toBeCloseTo(bin.position[2] + bin.bottomThickness, 12);
    expect(inside.rimZ).toBeCloseTo(bin.position[2] + bin.wallHeight, 12);
  });

  it('accepts only objects whose whole volume is between the walls, on the floor and below the rim', () => {
    const sim = instantSim();
    const sphere = sim.manipulation.getObject('sphere-1')!;
    const [x0, , y0] = binInterior(sim.config).bounds;
    const floorZ = binInterior(sim.config).floorZ;
    const at = (x: number, y: number, z: number) => ({ ...sphere, position: [x, y, z] as [number, number, number] });
    expect(binContainment(sim.config, at(0.62, 0.55, floorZ + 0.05), 1e-4).inside).toBe(true);
    // Centre inside the walls but the sphere crosses one: the commanded point alone is not enough.
    const throughWall = binContainment(sim.config, at(x0 + 0.03, 0.55, floorZ + 0.05), 1e-4);
    expect(throughWall.inside).toBe(false);
    expect(throughWall.wallClearanceM).toBeCloseTo(-0.02, 12);
    expect(binContainment(sim.config, at(0.62, 0.55, floorZ + 0.06), 1e-4).message).toMatch(/above the floor/);
    expect(binContainment(sim.config, at(0.62, y0 + 0.05, floorZ + 0.05), 1e-4).inside).toBe(true);
  });

  it('offers the outer positions first so later objects keep room, and reports when an object is too tall', () => {
    const sim = instantSim();
    const cube = sim.manipulation.getObject('cube-1')!;
    const found = binPlacementCandidates(sim.config, sim.manipulation.getObjects(), cube);
    expect('candidates' in found).toBe(true);
    if (!('candidates' in found)) return;
    const fromCentre = (xy: [number, number]) => Math.hypot(xy[0] - sim.config.environment.bin.position[0], xy[1] - sim.config.environment.bin.position[1]);
    const distances = found.candidates.map((k) => fromCentre(k.xy));
    expect(distances[0]).toBeCloseTo(Math.max(...distances), 9);
    const tall = { ...cube, size: [0.06, 0.06, 0.2] as [number, number, number] };
    expect(binPlacementCandidates(sim.config, sim.manipulation.getObjects(), tall)).toMatchObject({ message: expect.stringMatching(/above the/) });
  });

  it('limits the pinch so the wrist (J5 housing) stays 5 mm above the rim when the object reaches the floor', () => {
    const sim = instantSim();
    expect(wristClearanceAboveTcp(sim.config)).toBeCloseTo(0.12 - 0.05, 12);
    const { floorZ, rimZ } = binInterior(sim.config);
    for (const id of OBJECTS) {
      const object = sim.manipulation.getObject(id)!;
      const limit = binPinchLimit(sim.config, object, graspSettingsFor()).maxDepthM;
      const tcpZ = floorZ + object.size[2] - limit;
      expect(tcpZ + wristClearanceAboveTcp(sim.config) - rimZ).toBeCloseTo(0.005, 12);
    }
  });
});

describe('every catalog object is picked and deposited inside the collection bin', () => {
  for (const id of OBJECTS) {
    it(`${id}: grasped, carried attached, released, and wholly inside the bin with no collision`, () => {
      const sim = instantSim();
      const c = sim.manipulation;
      const others = c.getObjects().filter((o) => o.id !== id).map((o) => [...o.position]);
      const record = pickIntoBin(sim, id);
      const object = c.getObject(id)!;
      const plan = c.getPlan()!;

      expect(c.getStatus().error).toBeNull();
      expect(c.getPhase()).toBe('done');
      expect(record.phases).toEqual(expect.arrayContaining(['open', 'grasp', 'verify-grasp', 'lift', 'transport', 'place', 'release', 'verify-release', 'retreat', 'done']));
      expect(record.executedHits).toBe(0);
      // Gripper: pre-opened wider than the object, closed onto it, within the 0–100 % range.
      expect(plan.candidate.preOpenGapM).toBeGreaterThan(plan.candidate.widthM);
      expect(plan.candidate.preOpenPercent).toBeLessThanOrEqual(100);
      expect(plan.candidate.pinchDepthM).toBeLessThanOrEqual(binPinchLimit(sim.config, object, graspSettingsFor()).maxDepthM + 1e-12);
      // Attached for the whole carry, following the TCP exactly.
      expect(record.attachedTicks).toBeGreaterThan(0);
      expect(record.maxAttachErrorM).toBeLessThan(1e-9);
      // Released: not held, fingers clear, robot collision-free after the retreat.
      expect(object.grasped).toBe(false);
      expect(c.getAttachedObjectId()).toBeNull();
      const clear = sim.fingerDistancesTo(`work object ${id}`);
      expect(Math.min(clear.left, clear.right)).toBeGreaterThan(0.002);
      expect(sim.checkCollisionAt().colliding).toBe(false);
      // Actual final pose: the whole object inside the bin, resting on its floor, upright.
      expect(plan.support.name).toBe(BIN_SUPPORT_NAME);
      const inside = binContainment(sim.config, object, CONTACT_TOLERANCE);
      expect(inside.inside, inside.message).toBe(true);
      expect(Math.abs(inside.floorGapM)).toBeLessThanOrEqual(1e-9);
      expect(inside.rimClearanceM).toBeGreaterThanOrEqual(0);
      expect(object.orientation.roll).toBe(0);
      expect(object.orientation.pitch).toBe(0);
      expect(c.getBinContainment()!.inside).toBe(true);
      expect(c.getObjects().filter((o) => o.id !== id).map((o) => [...o.position])).toEqual(others);
    });
  }

  const ORDERS = OBJECTS.flatMap((a) => OBJECTS.filter((b) => b !== a).map((b) => [a, b, OBJECTS.find((x) => x !== a && x !== b)!]));
  it.each(ORDERS)('deposits all three, one after another, in the order %s, %s, %s', { timeout: 120000 }, (...order) => {
    const sim = instantSim();
    const c = sim.manipulation;
    for (const id of order) {
      const record = pickIntoBin(sim, id);
      expect(c.getStatus().error, id).toBeNull();
      expect(c.getPhase(), id).toBe('done');
      expect(record.executedHits, id).toBe(0);
    }
    const objects = c.getObjects();
    for (const object of objects) {
      const inside = binContainment(sim.config, object, CONTACT_TOLERANCE);
      expect(inside.inside, `${object.id}: ${inside.message}`).toBe(true);
    }
    for (let i = 0; i < objects.length; i++) {
      for (let j = i + 1; j < objects.length; j++) {
        const [a, b] = [objects[i], objects[j]];
        const gapX = Math.abs(a.position[0] - b.position[0]) - (a.size[0] + b.size[0]) / 2;
        const gapY = Math.abs(a.position[1] - b.position[1]) - (a.size[1] + b.size[1]) / 2;
        expect(Math.max(gapX, gapY), `${a.id} / ${b.id}`).toBeGreaterThan(0);
      }
    }
    expect(sim.checkCollisionAt().colliding).toBe(false);
  });
});
