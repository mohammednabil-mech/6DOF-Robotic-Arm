import { describe, expect, it } from 'vitest';
import { Simulation } from '../src/core/Simulation';
import { ManipulationPhase, TRANSITIONS } from '../src/core/ManipulationController';
import { CollisionHit } from '../src/core/Collision';
import { CONTACT_TOLERANCE } from '../src/collision/CollisionChecker';
import { fingerTouchAllowance, planPickAndPlace } from '../src/manipulation/ManipulationPlanner';
import { graspSettingsFor } from '../src/core/ManipulationObject';

/** Runs the simulation until the controller stops (bounded). */
function run(sim: Simulation, maxTicks = 20000, dt = 1 / 60): number {
  let ticks = 0;
  while (sim.manipulation.isRunningState() && ticks++ < maxTicks) sim.tick(dt);
  return ticks;
}

function instantSim(): Simulation {
  const sim = new Simulation();
  sim.setMotionMode('instant');
  return sim;
}

/** Records events and checks every executed configuration against the live collision world. */
function observe(sim: Simulation) {
  const phases: ManipulationPhase[] = [];
  const executedHits: Array<{ phase: ManipulationPhase; hits: CollisionHit[] }> = [];
  let completed = 0;
  const errors: string[] = [];
  sim.manipulation.on('phase-change', (phase) => phases.push(phase));
  sim.manipulation.on('complete', () => { completed++; });
  sim.manipulation.on('error', (message) => errors.push(message));
  sim.on('joints', () => {
    const hits = sim.checkCollisionAt().hits;
    if (hits.length) executedHits.push({ phase: sim.manipulation.getPhase(), hits });
  });
  return { phases, executedHits, errors, completed: () => completed };
}

const PICK_SEQUENCE: ManipulationPhase[] = [
  'selection', 'validation', 'feasibility', 'pre-grasp', 'open', 'approach', 'grasp', 'verify-grasp', 'lift',
  'transfer-planning', 'transport', 'pre-place', 'place', 'release', 'verify-release', 'retreat', 'done',
];

describe('pick-and-place state machine: transitions table', () => {
  it('documents trigger, prerequisites, success, failure and collision checks for every state', () => {
    const phases = Object.keys(TRANSITIONS) as ManipulationPhase[];
    expect(phases).toEqual(expect.arrayContaining([...PICK_SEQUENCE, 'idle', 'failed', 'recovery']));
    for (const phase of phases) {
      const spec = TRANSITIONS[phase];
      for (const field of ['trigger', 'prerequisites', 'success', 'failure', 'collision'] as const) {
        expect(spec[field].length, `${phase}.${field}`).toBeGreaterThan(0);
      }
      for (const next of spec.next) expect(phases).toContain(next);
    }
    // The nominal run is a chain of table transitions.
    for (let i = 0; i + 1 < PICK_SEQUENCE.length; i++) {
      expect(TRANSITIONS[PICK_SEQUENCE[i]].next, PICK_SEQUENCE[i]).toContain(PICK_SEQUENCE[i + 1]);
    }
  });
});

describe('pick-and-place: 60 mm cube', () => {
  for (const [label, destination, support, centreZ] of [
    ['tabletop', [0.4, -0.2, 0.03], 'table top', 0.03],
    ['collection bin', [0.62, 0.55, 0.03], 'collection bin bottom', 0.012 + 0.03],
  ] as const) {
    it(`picks and places it on the ${label} with verified contacts and no executed collision`, () => {
      const sim = instantSim();
      const c = sim.manipulation;
      const seen = observe(sim);
      const cube = c.getObject('cube-1')!;
      const others = c.getObjects().filter((o) => o.id !== cube.id).map((o) => [...o.position]);
      c.selectObject(cube.id);
      c.setDestination([...destination]);
      c.start();
      run(sim);

      expect(c.getStatus().error).toBeNull();
      expect(c.getPhase()).toBe('done');
      expect(seen.completed()).toBe(1);
      expect(seen.phases).toEqual(PICK_SEQUENCE);
      expect(seen.executedHits).toEqual([]);
      expect(c.getTransitionHistory().every(({ from, to }) => TRANSITIONS[from].next.includes(to) || to === 'selection')).toBe(true);

      // Final object pose: at the destination on the support, upright, yaw preserved, released.
      expect(cube.position[0]).toBeCloseTo(destination[0], 6);
      expect(cube.position[1]).toBeCloseTo(destination[1], 6);
      expect(cube.position[2]).toBeCloseTo(centreZ, 9);
      expect(cube.orientation.roll).toBe(0);
      expect(cube.orientation.pitch).toBe(0);
      expect(Math.abs(cube.orientation.yaw)).toBeLessThan(1e-4);
      expect(cube.grasped).toBe(false);
      expect(c.getAttachedObjectId()).toBeNull();
      expect(c.getPlan()!.support.name).toBe(support);
      // The robot retreated with the fingers clear of the object, and other objects did not move.
      const clear = sim.fingerDistancesTo('work object cube-1');
      expect(Math.min(clear.left, clear.right)).toBeGreaterThan(0.002);
      expect(c.getObjects().filter((o) => o.id !== cube.id).map((o) => [...o.position])).toEqual(others);
      expect(sim.checkCollisionAt().colliding).toBe(false);
    });
  }

  it('executes the same validated plan in realistic timing, and pause holds the robot still', () => {
    const sim = new Simulation();
    const c = sim.manipulation;
    c.selectObject('cube-1');
    c.setDestination([0.4, -0.2, 0.03]);
    c.start();
    while (c.getPhase() !== 'transport' && c.isRunningState()) sim.tick(1 / 60);
    for (let i = 0; i < 10; i++) sim.tick(1 / 60);
    c.pause();
    const held = sim.q.slice();
    const objectAt = [...c.getObject('cube-1')!.position];
    for (let i = 0; i < 30; i++) sim.tick(1 / 60);
    expect(sim.q).toEqual(held);
    expect(c.getObject('cube-1')!.position).toEqual(objectAt);
    expect(c.getAttachedObjectId()).toBe('cube-1');
    c.resume();
    run(sim);
    expect(c.getPhase()).toBe('done');
    expect(c.getObject('cube-1')!.position[0]).toBeCloseTo(0.4, 6);
  });

  it('verifies the grasp: both finger sides touch the cube faces within the contact tolerance', () => {
    const sim = instantSim();
    const c = sim.manipulation;
    let distances: { left: number; right: number } | null = null;
    let opening = Number.NaN;
    c.on('phase-change', (phase) => {
      // Entered right after closing, before the object is attached (it is still an obstacle here).
      if (phase === 'verify-grasp') {
        distances = sim.fingerDistancesTo('work object cube-1', fingerTouchAllowance('work object cube-1'));
        opening = sim.gripper;
      }
    });
    c.selectObject('cube-1');
    c.setDestination([0.4, -0.2, 0.03]);
    c.start();
    run(sim);
    expect(c.getPhase()).toBe('done');
    expect(Math.abs(distances!.left)).toBeLessThanOrEqual(CONTACT_TOLERANCE);
    expect(Math.abs(distances!.right)).toBeLessThanOrEqual(CONTACT_TOLERANCE);
    // 60 mm cube in a 105 mm jaw: contact opening = 60 / 105, pre-open = 65 / 105.
    expect(opening).toBeCloseTo(100 * 0.06 / 0.105, 9);
    expect(c.getPlan()!.candidate.preOpenPercent).toBeCloseTo(100 * 0.065 / 0.105, 9);
  });
});

describe('pick-and-place: rejected requests never move anything', () => {
  // The catalog objects all fit the default 105 mm jaw; a narrower 80 mm jaw (40 mm travel) rejects two of them.
  for (const [id, code] of [['cylinder-1', /80\.0 mm exceeds 75\.0 mm/], ['sphere-1', /100\.0 mm exceeds 75\.0 mm/]] as const) {
    it(`rejects ${id} at feasibility with the geometric reason when the jaw is too narrow`, () => {
      const sim = instantSim();
      sim.config.visual.gripperFingerMaxTravel = 0.04;
      const c = sim.manipulation;
      const seen = observe(sim);
      const q = sim.q.slice();
      const before = c.getObjects().map((o) => [...o.position]);
      c.selectObject(id);
      c.setDestination([0.4, 0.1, 0]);
      c.start();
      run(sim);
      expect(c.getPhase()).toBe('failed');
      expect(c.getFailure()!.phase).toBe('feasibility');
      expect(c.getStatus().error).toMatch(code);
      expect(seen.completed()).toBe(0);
      expect(sim.q).toEqual(q);
      expect(c.getObjects().map((o) => [...o.position])).toEqual(before);
    });
  }

  for (const [label, xy, pattern] of [
    ['off the table', [1.2, 0], /not fully on the tabletop/],
    ['on the bin wall', [0.62, 0.55 - 0.17], /bin walls/],
    ['onto another object', [0.55, -0.25], /overlaps object "cylinder-1"/],
  ] as const) {
    it(`rejects a destination ${label} at validation`, () => {
      const sim = instantSim();
      const c = sim.manipulation;
      const q = sim.q.slice();
      c.selectObject('cube-1');
      c.setDestination([xy[0], xy[1], 0.03]);
      c.start();
      run(sim);
      expect(c.getPhase()).toBe('failed');
      expect(c.getFailure()!.phase).toBe('validation');
      expect(c.getStatus().error).toMatch(pattern);
      expect(sim.q).toEqual(q);
      expect(c.getObject('cube-1')!.position).toEqual([0.55, 0.25, 0.03]);
    });
  }

  it('rejects an on-table destination the arm cannot reach, before any motion', () => {
    const sim = instantSim();
    const c = sim.manipulation;
    const q = sim.q.slice();
    c.selectObject('cube-1');
    c.setDestination([0.95, 0.95, 0.03]);
    c.start();
    run(sim);
    expect(c.getPhase()).toBe('failed');
    expect(c.getFailure()!.message).toMatch(/No IK solution for the pre-place pose/);
    expect(sim.q).toEqual(q);
  });
});

describe('pick-and-place: collision handling', () => {
  it('uses the other closing direction when a neighbour blocks one, and fails when both are blocked', () => {
    const sim = instantSim();
    const c = sim.manipulation;
    const cube = c.getObject('cube-1')!;
    const cylinder = c.getObject('cylinder-1')!;
    cylinder.position = [cube.position[0] + 0.03 + 0.003 + 0.04, cube.position[1], 0.04];
    c.selectObject(cube.id);
    c.setDestination([0.4, -0.2, 0.03]);
    c.start();
    run(sim);
    expect(c.getPhase()).toBe('done');
    expect(Math.abs(Math.sin(c.getPlan()!.candidate.closingYaw))).toBeCloseTo(1, 9);

    const blocked = instantSim();
    const b = blocked.manipulation;
    const cube2 = b.getObject('cube-1')!;
    b.getObject('cylinder-1')!.position = [cube2.position[0] + 0.03 + 0.003 + 0.04, cube2.position[1], 0.04];
    b.getObject('sphere-1')!.position = [cube2.position[0], cube2.position[1] - 0.03 - 0.003 - 0.05, 0.05];
    const q = blocked.q.slice();
    b.selectObject(cube2.id);
    b.setDestination([0.4, -0.2, 0.03]);
    b.start();
    run(blocked);
    expect(b.getPhase()).toBe('failed');
    expect(b.getFailure()!.hits.length).toBeGreaterThan(0);
    expect(b.getFailure()!.hits.some((hit) => /work object (cylinder|sphere)-1/.test(hit.obstacle))).toBe(true);
    expect(blocked.q).toEqual(q);
  });

  it('stops before an obstacle that appears during the approach and reports it as predicted', () => {
    const sim = new Simulation();
    const c = sim.manipulation;
    const seen = observe(sim);
    const cube = c.getObject('cube-1')!;
    const cylinder = c.getObject('cylinder-1')!;
    let inserted = false;
    c.on('phase-change', (phase) => {
      if (phase !== 'approach' || inserted) return;
      inserted = true;
      const yaw = c.getPlan()!.candidate.closingYaw, r = 0.03 + 0.003 + 0.04;
      cylinder.position = [cube.position[0] + r * Math.cos(yaw), cube.position[1] + r * Math.sin(yaw), 0.04];
      sim.refreshManipulationObjects();
    });
    c.selectObject(cube.id);
    c.setDestination([0.4, -0.2, 0.03]);
    c.start();
    run(sim);
    expect(c.getPhase()).toBe('failed');
    expect(c.getFailure()!.phase).toBe('approach');
    const hit = c.getFailure()!.hits[0];
    expect(hit.obstacle).toBe('work object cylinder-1');
    expect(hit.predicted).toBe(true);
    expect(seen.executedHits).toEqual([]);
    expect(seen.completed()).toBe(0);
    expect(cube.position).toEqual([0.55, 0.25, 0.03]);
    expect(c.getAttachedObjectId()).toBeNull();
    // Recovery with an empty gripper retreats without touching anything.
    c.recover();
    run(sim);
    expect(c.getPhase()).toBe('idle');
    expect(seen.executedHits).toEqual([]);
  });

  it('detects a destination that became invalid during transfer, keeps holding, and recovers to the pick location', () => {
    const sim = instantSim();
    const c = sim.manipulation;
    const seen = observe(sim);
    const cube = c.getObject('cube-1')!;
    const sphere = c.getObject('sphere-1')!;
    c.on('phase-change', (phase) => {
      if (phase === 'transport') { sphere.position = [0.4, -0.2 - 0.03 - 0.04, 0.05]; sim.refreshManipulationObjects(); }
    });
    c.selectObject(cube.id);
    c.setDestination([0.4, -0.2, 0.03]);
    c.start();
    run(sim);
    expect(['failed']).toContain(c.getPhase());
    expect(seen.completed()).toBe(0);
    expect(c.getAttachedObjectId()).toBe('cube-1');
    expect(cube.grasped).toBe(true);
    // Held object follows the TCP; it was not teleported or dropped.
    const atTcp = c.getAttachedObjectPosition()!;
    expect(cube.position.map((v, i) => Math.abs(v - atTcp[i]) < 1e-12)).toEqual([true, true, true]);

    c.recover();
    run(sim);
    expect(c.getPhase()).toBe('idle');
    expect(c.getAttachedObjectId()).toBeNull();
    expect(cube.position[0]).toBeCloseTo(0.55, 6);
    expect(cube.position[1]).toBeCloseTo(0.25, 6);
    expect(cube.position[2]).toBeCloseTo(0.03, 9);
    expect(seen.executedHits).toEqual([]);
  });

  it('enforces collision checks even when the UI collision mode is off', () => {
    const sim = new Simulation();
    sim.setCollisionMode('off');
    const c = sim.manipulation;
    const cube = c.getObject('cube-1')!;
    const cylinder = c.getObject('cylinder-1')!;
    c.on('phase-change', (phase) => {
      if (phase !== 'approach') return;
      const yaw = c.getPlan()!.candidate.closingYaw, r = 0.03 + 0.003 + 0.04;
      cylinder.position = [cube.position[0] + r * Math.cos(yaw), cube.position[1] + r * Math.sin(yaw), 0.04];
      sim.refreshManipulationObjects();
    });
    c.selectObject(cube.id);
    c.setDestination([0.4, -0.2, 0.03]);
    c.start();
    run(sim);
    expect(c.getPhase()).toBe('failed');
    expect(c.getFailure()!.hits[0].obstacle).toBe('work object cylinder-1');
  });
});

describe('pick-and-place: interruption', () => {
  it('cancel before the grasp stops in place and leaves the object untouched', () => {
    const sim = new Simulation();
    const c = sim.manipulation;
    c.selectObject('cube-1');
    c.setDestination([0.4, -0.2, 0.03]);
    c.start();
    while (c.getPhase() !== 'pre-grasp' && c.isRunningState()) sim.tick(1 / 60);
    for (let i = 0; i < 20; i++) sim.tick(1 / 60);
    c.cancel();
    const q = sim.q.slice();
    for (let i = 0; i < 20; i++) sim.tick(1 / 60);
    expect(c.getPhase()).toBe('idle');
    expect(c.isRunningState()).toBe(false);
    expect(sim.q).toEqual(q);
    expect(c.getObject('cube-1')!.position).toEqual([0.55, 0.25, 0.03]);
  });

  it('cancel while holding keeps the object in the gripper (no teleport) and reports failure, not success', () => {
    const sim = new Simulation();
    const c = sim.manipulation;
    const seen = observe(sim);
    c.selectObject('cube-1');
    c.setDestination([0.4, -0.2, 0.03]);
    c.start();
    while (c.getPhase() !== 'transport' && c.isRunningState()) sim.tick(1 / 60);
    for (let i = 0; i < 15; i++) sim.tick(1 / 60);
    c.cancel();
    const cube = c.getObject('cube-1')!;
    expect(c.getPhase()).toBe('failed');
    expect(c.getStatus().error).toMatch(/Cancelled while holding cube-1/);
    expect(c.getAttachedObjectId()).toBe('cube-1');
    expect(cube.position[2]).toBeGreaterThan(0.1);
    expect(seen.completed()).toBe(0);
  });

  it('a manual motion command interrupts the scripted motion and fails the run', () => {
    const sim = new Simulation();
    const c = sim.manipulation;
    c.selectObject('cube-1');
    c.setDestination([0.4, -0.2, 0.03]);
    c.start();
    while (c.getPhase() !== 'pre-grasp' && c.isRunningState()) sim.tick(1 / 60);
    sim.tick(1 / 60);
    sim.glideTo(sim.config.homeAngles);
    sim.tick(1 / 60);
    expect(c.getPhase()).toBe('failed');
    expect(c.getStatus().error).toMatch(/Manual move command interrupted/);
  });
});

describe('pick-and-place planner', () => {
  it('plans with tight pose tolerances so the planned contacts sit far inside the contact tolerance', () => {
    const sim = new Simulation();
    const result = planPickAndPlace({
      config: sim.config, objects: sim.manipulation.getObjects(), objectId: 'cube-1', destinationXY: [0.4, -0.2],
      startQ: sim.q, startOpening: sim.gripper, settings: graspSettingsFor(),
    });
    expect(result.ok).toBe(true);
    if (!result.ok) return;
    const { plan } = result;
    expect(plan.pick.map((s) => s.phase)).toEqual(['pre-grasp', 'open', 'approach', 'grasp', 'lift']);
    expect(plan.place.map((s) => s.phase)).toEqual(['transport', 'place', 'release', 'retreat']);
    // Planned held pose at the place configuration rests on the table within 1 µm.
    expect(CONTACT_TOLERANCE).toBe(1e-4);
    expect(plan.destinationPose[2][3]).toBeCloseTo(0.03, 12);
  });
});
