import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { collides, collisionBodies, getObstacles } from '../src/core/Collision';
import { Simulation } from '../src/core/Simulation';
import {
  CollisionQuery, checkJointSegment, environmentAllowance, environmentBodies, pointLinks, selfAllowance,
} from '../src/collision/CollisionChecker';
import {
  aLinkRootTrim, axisLeverBounds, baseEnvelope, housingEnvelope, robotBodies,
} from '../src/collision/RobotGeometry';
import { Vec3, support } from '../src/collision/ConvexShapes';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { mulberry32 } from '../src/math/LinearAlgebra';
import { VISUAL_SETTINGS } from '../src/visualization/VisualSettings';

const config = createDefaultConfig();
const env = environmentBodies(getObstacles(config));
const randomQ = (rand: () => number) => config.limits.map((l) => l.min + (l.max - l.min) * rand());
/** A pose whose forearm or tool goes through the table top (same search as Collision.test). */
function tablePose(): number[] {
  const sweep = [-1.9, -1.5, -1.1, -0.7, -0.3, 0.3, 0.7, 1.1, 1.5, 1.9];
  for (const q2 of sweep) for (const q3 of sweep) {
    const q = [0, q2, q3, 0, 0, 0];
    const hits = collides(collisionBodies(config, q), getObstacles(config), undefined, config).hits;
    if (hits.some((hit) => hit.obstacle === 'table top' && hit.jointIndex >= 3)) return q;
  }
  throw new Error('no table pose');
}

describe('robot collision geometry encloses the rendered model', () => {
  it('sizes each housing cylinder to cover the lathe body, motor cap, flanges and wrist spheres', () => {
    config.dh.forEach((_, i) => {
      const R = config.visual.jointRadius[i], L = config.visual.jointLength[i];
      const env = housingEnvelope(config, i);
      const centerZ = i === 0 ? L / 2 : 0;
      expect(env.radius).toBeCloseTo(R, 12); // all decorations stay within the housing radius
      expect(env.zMin).toBeLessThanOrEqual(centerZ - L / 2 + 1e-12);
      expect(env.zMax).toBeGreaterThanOrEqual(centerZ + L / 2 - 1e-12);
      const motorTop = centerZ + L * VISUAL_SETTINGS.jointMotorAxialRatio + R * VISUAL_SETTINGS.jointMotorRadiusRatio;
      expect(env.zMax).toBeGreaterThanOrEqual(motorTop - 1e-12);
      if (i >= 3) expect(env.zMax).toBeGreaterThanOrEqual(R * VISUAL_SETTINGS.wristHousingRadiusRatio - 1e-12);
    });
    // Turret: motor cap reaches 10 mm above the 160 mm lathe body; the flange torus 9 mm below z = 0.
    expect(housingEnvelope(config, 0).zMax).toBeCloseTo(0.17, 6);
    expect(housingEnvelope(config, 0).zMin).toBeCloseTo(-0.009, 6);
    expect(baseEnvelope(config)).toMatchObject({ zMin: 0 });
    expect(baseEnvelope(config).radius).toBeCloseTo(0.215, 9); // pedestal flange torus
  });

  it('trims only the upper-arm root that lies inside the J2 housing', () => {
    expect(config.dh.map((_, i) => aLinkRootTrim(config, i)).map((v) => +v.toFixed(6)))
      .toEqual([0, +Math.sqrt(0.085 ** 2 - 0.07 ** 2).toFixed(6), 0, 0, 0, 0]);
    // Every point of the removed piece is inside the housing cylinder (radius R, |z| ≤ L/2).
    const t0 = aLinkRootTrim(config, 1), r = config.visual.linkRadius[1];
    const R = config.visual.jointRadius[1], halfL = config.visual.jointLength[1] / 2;
    for (let k = 0; k <= 20; k++) for (let a = 0; a < 16; a++) {
      const t = (t0 * k) / 20, angle = (2 * Math.PI * a) / 16;
      const radialInPlane = r * Math.cos(angle), alongHousingAxis = r * Math.sin(angle);
      expect(Math.hypot(t, radialInPlane)).toBeLessThanOrEqual(R + 1e-12);
      expect(Math.abs(alongHousingAxis)).toBeLessThanOrEqual(halfL + 1e-12);
    }
  });

  it('assigns link indices so axisymmetric parts do not depend on the next joint', () => {
    const a = robotBodies(config, [0.3, 0.2, -0.4, 0.5, 0.6, 0.7]);
    const b = robotBodies(config, [0.3, 0.2, -0.4, 0.5, 0.6, -1.2]); // only q6 differs
    a.forEach((body, index) => {
      if (body.link <= 5) expect(b[index].shape).toEqual(body.shape);
    });
    const c = robotBodies(config, [1.1, 0.2, -0.4, 0.5, 0.6, 0.7]); // only q1 differs
    a.forEach((body, index) => { if (body.link === 0) expect(c[index].shape).toEqual(body.shape); });
  });
});

describe('allowed-collision matrix', () => {
  it('derives exactly one point link (the spherical-wrist centre) and justifies every exclusion', () => {
    expect([...pointLinks(config)]).toEqual([4]);
    const bodies = robotBodies(config, config.homeAngles, 70, {
      objectId: 'p', objectInTcp: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], shape: 'box', size: [0.06, 0.06, 0.06],
    });
    const excluded = new Map<string, string>();
    for (let i = 0; i < bodies.length; i++) for (let j = i + 1; j < bodies.length; j++) {
      const rule = selfAllowance(config, bodies[i], bodies[j]);
      if (rule) {
        expect(rule.reason.length).toBeGreaterThan(20);
        excluded.set(`${bodies[i].link}-${bodies[j].link}:${rule.mode}`, rule.reason);
      }
    }
    const linkPairs = [...excluded.keys()];
    // Same-link, adjacent (|Δ| = 1) and the wrist bridge 3–5 only; payload touches fingers/pads only.
    for (const key of linkPairs) {
      const [pair, mode] = key.split(':');
      const [x, y] = pair.split('-').map(Number);
      if (mode === 'touch') expect(Math.max(x, y)).toBe(7);
      else expect(x === y || Math.abs(x - y) === 1 || (Math.min(x, y) === 3 && Math.max(x, y) === 5)).toBe(true);
    }
    const palm = bodies.find((b) => b.component === 'gripper palm')!;
    const payload = bodies.find((b) => b.kind === 'payload')!;
    expect(selfAllowance(config, palm, payload)).toBeNull();
    const base = bodies.find((b) => b.component === 'base')!;
    const table = env.find((e) => e.name === 'table top')!;
    expect(environmentAllowance(base, table)?.mode).toBe('ignore');
    const finger = bodies.find((b) => b.component === 'gripper left finger')!;
    expect(environmentAllowance(finger, table)).toBeNull();
  });

  it('proves the excluded wrist pair always overlaps and no checked pair is in collision in every sample', () => {
    const rand = mulberry32(2024);
    const template = robotBodies(config, config.homeAngles);
    const query = new CollisionQuery(config, template, env, { margin: 0 });
    const N = 400;
    const counts = new Map<string, number>();
    let wristOverlap = 0;
    for (let s = 0; s < N; s++) {
      const bodies = robotBodies(config, randomQ(rand));
      const d = query.distances(bodies);
      query.pairs.forEach((pair, k) => {
        if (pair.b >= 0 && d[k] <= 0) {
          const key = `${bodies[pair.a].component}~${bodies[pair.b].component}`;
          counts.set(key, (counts.get(key) ?? 0) + 1);
        }
      });
      const forearmCap = bodies.find((b) => b.component === 'J4 d-link end cap')!;
      const j6 = bodies.find((b) => b.component === 'J6 housing')!;
      const towardJ6 = support(forearmCap.shape, [0, 0, 0]); // centre (sphere core)
      const c = (j6.shape as { center: Vec3 }).center;
      if (Math.hypot(towardJ6[0] - c[0], towardJ6[1] - c[1], towardJ6[2] - c[2]) < 1e-9) wristOverlap++;
    }
    expect(wristOverlap).toBe(N); // links 3 and 5 share the wrist centre in every configuration
    for (const [pair, count] of counts) expect(count, pair).toBeLessThan(N);
  });

  it('keeps the home and zero poses free of self- and environment collision', () => {
    for (const q of [config.homeAngles, [0, 0, 0, 0, 0, 0]]) {
      const result = collides(collisionBodies(config, q), getObstacles(config), undefined, config);
      expect(result.colliding, JSON.stringify(result.hits)).toBe(false);
    }
  });

  it('reports the rendered upper arm reaching the J1 column when tilted backwards (finding)', () => {
    const q = [...config.homeAngles]; q[1] = 30 * Math.PI / 180; q[2] = 0;
    const result = collides(collisionBodies(config, q), getObstacles(config), undefined, config);
    const hit = result.report!.contacts.find((c) => c.componentA === 'J1 d-link end cap' && c.componentB === 'J2 a-link');
    expect(hit?.category).toBe('self');
    expect(hit!.distance).toBeLessThan(0);
  });
});

describe('collision reports', () => {
  it('gives category, components, witness points and exact depth for a link through the table', () => {
    const report = collides(collisionBodies(config, tablePose()), getObstacles(config), undefined, config).report!;
    const table = report.contacts.find((c) => c.componentB === 'table top')!;
    expect(table).toBeDefined();
    expect(table.category).toBe('environment');
    expect(table.linkA).toBeGreaterThanOrEqual(2);
    expect(table.point.every(Number.isFinite)).toBe(true);
    if (!table.depthUnknown) expect(table.penetrationDepth).toBeCloseTo(-table.distance, 12);
    expect(report.minClearance).toBeLessThanOrEqual(table.distance);
  });

  it('reports floor contact with the exact plane clearance', () => {
    const probe = [{ jointIndex: 6, component: 'probe', start: [0, 0, -0.745] as Vec3, end: [0, 0, -0.745] as Vec3, radius: 0.01 }];
    const result = collides(probe, [{ type: 'plane', name: 'floor', z: -0.75 }]);
    expect(result.hits[0]).toMatchObject({ category: 'floor', obstacle: 'floor', penetrationDepth: expect.closeTo(0.005, 12) });
  });

  it('marks Stop-mode hits as predicted (halted before contact) and Warn-mode hits as occurring', () => {
    const fixture = createDefaultConfig();
    fixture.environment.objects.push({ id: 'sweep', shape: 'box', size: [0.025, 0.025, 0.05], position: [0.56, 0, 0.85], color: '#888' });
    const from = [0.5, 0, 0, 0, 0, 0], to = [-0.5, 0, 0, 0, 0, 0];
    const stop = new Simulation(fixture);
    stop.setJoints(from);
    let hits: { predicted?: boolean }[] = [];
    stop.on('collision', (h) => { hits = h; });
    stop.setJoints(to);
    expect(hits.length).toBeGreaterThan(0);
    expect(hits.every((h) => h.predicted === true)).toBe(true);
    expect(stop.checkCollisionAt().colliding).toBe(false);
    const warn = new Simulation(fixture);
    warn.setCollisionMode('warn');
    warn.setJoints(from);
    warn.on('collision', (h) => { hits = h; });
    warn.setJoints(to);
    expect(hits.length).toBeGreaterThan(0);
    expect(hits.every((h) => h.predicted === false)).toBe(true);
  });
});

describe('continuous checking by conservative advancement', () => {
  it('bounds the true displacement of every body by Σ|Δq_j|·ρ_j', () => {
    const rand = mulberry32(5);
    for (let trial = 0; trial < 50; trial++) {
      const q0 = randomQ(rand);
      const q1 = q0.map((v) => v + (rand() - 0.5) * 0.3);
      const b0 = robotBodies(config, q0), b1 = robotBodies(config, q1);
      const fk = forwardKinematics(config.dh, q0);
      b0.forEach((body, index) => {
        const lever = axisLeverBounds(config, body, fk.frames[body.refFrame].slice(0, 3).map((r) => r[3]) as Vec3);
        const bound = lever.reduce((sum, rho, j) => sum + Math.abs(q1[j] - q0[j]) * rho, 0);
        for (let k = 0; k < 12; k++) {
          const dir: Vec3 = [rand() - 0.5, rand() - 0.5, rand() - 0.5];
          const p0 = support(body.shape, dir), p1 = support(b1[index].shape, dir);
          // Same material direction for rotation-invariant parts is not guaranteed, so compare via
          // support values: |h1(d) − h0(d)| ≤ max displacement for unit d.
          const n = Math.hypot(...dir);
          const h0 = (p0[0] * dir[0] + p0[1] * dir[1] + p0[2] * dir[2]) / n;
          const h1 = (p1[0] * dir[0] + p1[1] * dir[1] + p1[2] * dir[2]) / n;
          expect(Math.abs(h1 - h0)).toBeLessThanOrEqual(bound + 1e-12);
        }
      });
    }
  });

  it('never misses a collision that dense sampling finds, and locates the first contact no later', () => {
    const rand = mulberry32(11);
    const bodiesAt = (q: readonly number[]) => robotBodies(config, q);
    const query = new CollisionQuery(config, bodiesAt(config.homeAngles), env);
    const collidingAt = (q: readonly number[]) => {
      const b = bodiesAt(q); const d = query.distances(b);
      for (let k = 0; k < d.length; k++) if (query.violates(k, d[k])) return true;
      return false;
    };
    let compared = 0, hits = 0;
    for (let trial = 0; trial < 200 && compared < 18; trial++) {
      const q0 = randomQ(rand);
      if (collidingAt(q0)) continue;
      const q1 = q0.map((v, j) => Math.min(config.limits[j].max, Math.max(config.limits[j].min, v + (rand() - 0.5) * 1.2)));
      const ca = checkJointSegment(config, q0, q1, bodiesAt, env);
      let firstDense: number | null = null;
      const steps = 150;
      for (let s = 1; s <= steps; s++) if (collidingAt(q0.map((v, j) => v + (q1[j] - v) * (s / steps)))) { firstDense = s / steps; break; }
      if (firstDense !== null) {
        hits++;
        expect(ca.free).toBe(false);
        if (ca.t! > firstDense + 1e-9) {
          // Allowed only within the documented resolution: the earlier dense violation is a graze no
          // deeper than resolution / 2 (0.05 mm) below the 1 mm margin.
          const q = q0.map((v, j) => v + (q1[j] - v) * firstDense!);
          const b = bodiesAt(q); const d = query.distances(b);
          for (let k = 0; k < d.length; k++) if (query.active[k]) expect(d[k]).toBeGreaterThanOrEqual(query.pairs[k].threshold - 5e-5 - 1e-9);
        }
      }
      if (!ca.free) expect(collidingAt(ca.q!)).toBe(true);
      compared++;
    }
    expect(compared).toBe(18);
    expect(hits).toBeGreaterThan(3);
  });

  it('certifies a free servo-sized step with two evaluations and lets a move leave a start contact', () => {
    const bodiesAt = (q: readonly number[]) => robotBodies(config, q);
    const small = config.homeAngles.map((v) => v + 0.002);
    expect(checkJointSegment(config, config.homeAngles, small, bodiesAt, env)).toMatchObject({ free: true, evaluations: 2 });

    const into = tablePose(); // forearm or tool through the table
    const away = config.homeAngles;
    expect(checkJointSegment(config, into, away, bodiesAt, env).free).toBe(false);
    expect(checkJointSegment(config, into, away, bodiesAt, env, { allowEscapeFromStart: true }).free).toBe(true);
  });
});
