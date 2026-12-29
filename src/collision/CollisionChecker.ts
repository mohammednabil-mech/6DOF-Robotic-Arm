import type { RobotConfig } from '../core/RobotConfig';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { position } from '../kinematics/Transformation';
import {
  Aabb, ConvexShape, Vec3, aabbGap, aabbOf, add, clearanceAbovePlane, scale,
} from './ConvexShapes';
import { shapeDistance } from './Gjk';
import { RobotBody, axisLeverBounds } from './RobotGeometry';

/* ------------------------------------------------------------------ environment */

export type EnvironmentCategory = 'fixture' | 'object' | 'floor';

export interface EnvironmentBody {
  name: string;
  category: EnvironmentCategory;
  /** Convex solid, or null for the floor half-space z ≤ planeZ. */
  shape: ConvexShape | null;
  planeZ?: number;
  aabb: Aabb | null;
  /** Object id for work objects. */
  objectId?: string;
}

/** Legacy obstacle description accepted by the engine (structurally typed to avoid an import cycle). */
export type ObstacleLike =
  | { type: 'aabb'; name: string; min: Vec3; max: Vec3 }
  | { type: 'plane'; name: string; z: number }
  | { type: 'sphere'; name: string; center: Vec3; radius: number }
  | { type: 'vertical-cylinder'; name: string; center: [number, number]; radius: number; minZ: number; maxZ: number }
  | { type: 'obb'; name: string; center: Vec3; axes: [Vec3, Vec3, Vec3]; halfExtents: Vec3 }
  | { type: 'cylinder'; name: string; center: Vec3; axis: Vec3; radius: number; halfHeight: number };

export const OBJECT_OBSTACLE_PREFIX = 'work object ';

function toEnvironmentBody(obstacle: ObstacleLike): EnvironmentBody {
  const objectId = obstacle.name.startsWith(OBJECT_OBSTACLE_PREFIX) ? obstacle.name.slice(OBJECT_OBSTACLE_PREFIX.length) : undefined;
  const category: EnvironmentCategory = obstacle.type === 'plane' ? 'floor' : objectId ? 'object' : 'fixture';
  let shape: ConvexShape | null = null;
  switch (obstacle.type) {
    case 'plane':
      return { name: obstacle.name, category, shape: null, planeZ: obstacle.z, aabb: null };
    case 'aabb':
      shape = {
        kind: 'box',
        center: scale(add(obstacle.min, obstacle.max), 0.5),
        axes: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
        half: [(obstacle.max[0] - obstacle.min[0]) / 2, (obstacle.max[1] - obstacle.min[1]) / 2, (obstacle.max[2] - obstacle.min[2]) / 2],
      };
      break;
    case 'sphere':
      shape = { kind: 'sphere', center: obstacle.center, radius: obstacle.radius };
      break;
    case 'vertical-cylinder':
      shape = {
        kind: 'cylinder', center: [obstacle.center[0], obstacle.center[1], (obstacle.minZ + obstacle.maxZ) / 2],
        axis: [0, 0, 1], radius: obstacle.radius, halfHeight: (obstacle.maxZ - obstacle.minZ) / 2,
      };
      break;
    case 'obb':
      shape = { kind: 'box', center: obstacle.center, axes: obstacle.axes, half: obstacle.halfExtents };
      break;
    case 'cylinder':
      shape = { kind: 'cylinder', center: obstacle.center, axis: obstacle.axis, radius: obstacle.radius, halfHeight: obstacle.halfHeight };
      break;
  }
  return { name: obstacle.name, category, shape, aabb: aabbOf(shape), objectId };
}

const environmentCache = new WeakMap<readonly ObstacleLike[], EnvironmentBody[]>();

/** Converts (and caches per array instance) obstacle descriptions to engine bodies. */
export function environmentBodies(obstacles: readonly ObstacleLike[]): EnvironmentBody[] {
  let cached = environmentCache.get(obstacles);
  if (!cached) {
    cached = obstacles.map(toEnvironmentBody);
    environmentCache.set(obstacles, cached);
  }
  return cached;
}

/* ------------------------------------------------------------------ allowed-collision matrix */

/**
 * 'ignore': pair is never checked. 'touch': surface contact (distance ≥ −CONTACT_TOLERANCE) is
 * allowed but penetration is still reported.
 */
export type AllowanceMode = 'ignore' | 'touch';
export interface Allowance { mode: AllowanceMode; reason: string }

/** Runtime ACM entry (MoveIt-style "touch links"), e.g. finger pads against the object being grasped. */
export interface ExtraAllowance extends Allowance {
  /** Robot component name, or a predicate over the robot body. */
  robot: string | ((body: RobotBody) => boolean);
  /** Robot component or environment body name. */
  other: string;
}

/**
 * Penetration tolerated for allowed surface contact (m). Poses are reproduced only to the IK position
 * tolerance (defaultIKOptions().positionTolerance = 1e-4 m, InverseKinematics.ts), so a held object that
 * rests on a support or a pad that touches a face cannot be resolved more finely than this.
 */
export const CONTACT_TOLERANCE = 1e-4;

/**
 * Link m is a zero-length "point link" when its incoming a-length and its own d-offset are both 0:
 * the joint axes m and m+1 then intersect at one point (o_{m-1} = o_m for the body origins used here),
 * so links m − 1 and m + 1 are both built around that same point.
 */
export function pointLinks(config: RobotConfig): Set<number> {
  const result = new Set<number>();
  for (let m = 1; m < config.dh.length; m++) {
    if (Math.abs(config.dh[m - 1].a) < 1e-12 && Math.abs(config.dh[m].d) < 1e-12) result.add(m);
  }
  return result;
}

const MOUNTED_COMPONENTS = new Set(['base', 'J1 turret']);
const SUPPORT_SURFACES = new Set(['table top', 'collection bin bottom']);

/** Robot–robot allowance with its engineering justification, or null when the pair is checked. */
export function selfAllowance(config: RobotConfig, a: RobotBody, b: RobotBody): Allowance | null {
  const n = config.dh.length;
  const payload = a.kind === 'payload' ? a : b.kind === 'payload' ? b : null;
  if (payload) {
    const other = payload === a ? b : a;
    if (other.kind === 'finger' || other.kind === 'pad') {
      return { mode: 'touch', reason: 'Held object vs finger/pad: intentional grasp contact; penetration is still reported.' };
    }
    return null; // payload vs palm and every arm link is checked
  }
  if (a.link === b.link) {
    return { mode: 'ignore', reason: `Same rigid link ${a.link}: relative pose is fixed and the parts are joined by construction.` };
  }
  const lo = Math.min(a.link, b.link), hi = Math.max(a.link, b.link);
  if (hi - lo === 1 && hi <= n) {
    return { mode: 'ignore', reason: `Adjacent links ${lo}–${hi} joined by joint J${hi}: the housing of J${hi} encloses the joint, so their envelopes meet at every configuration.` };
  }
  if (hi - lo === 2 && pointLinks(config).has(lo + 1)) {
    return { mode: 'ignore', reason: `Links ${lo} and ${hi} are joined through zero-length link ${lo + 1} (a${lo} = 0, d${lo + 2} = 0): both are built around the same joint centre, so their envelopes intersect at every configuration.` };
  }
  return null;
}

/** Robot–environment allowance, or null when checked. */
export function environmentAllowance(body: RobotBody, env: EnvironmentBody): Allowance | null {
  if (MOUNTED_COMPONENTS.has(body.component) && env.name === 'table top') {
    return { mode: 'ignore', reason: 'Robot base and J1 turret are bolted to the table top (mounting contact).' };
  }
  if (body.kind === 'payload' && SUPPORT_SURFACES.has(env.name)) {
    return { mode: 'touch', reason: 'Held object resting on a support surface at grasp and release; penetration is still reported.' };
  }
  return null;
}

/* ------------------------------------------------------------------ pairs and distances */

export type ContactCategory =
  | 'self' | 'environment' | 'object' | 'floor'
  | 'payload-self' | 'payload-environment' | 'payload-object' | 'payload-floor';

interface Pair {
  a: number;
  /** Robot body index, or −1 − envIndex for environment bodies. */
  b: number;
  threshold: number;
  category: ContactCategory;
  allowance: Allowance | null;
}

export interface CollisionContact {
  category: ContactCategory;
  componentA: string;
  componentB: string;
  linkA: number;
  linkB: number | null;
  jointIndex: number;
  /** Signed separation (m); ≤ 0 means touching or penetrating. */
  distance: number;
  /** Penetration depth (m) when it is known exactly, else null. */
  penetrationDepth: number | null;
  /** True when both cores intersect: the shapes penetrate but the depth is not computed. */
  depthUnknown: boolean;
  pointA: Vec3;
  pointB: Vec3;
  /** Contact location: midpoint of the witness points (m, robot frame). */
  point: Vec3;
  allowance?: string;
}

export interface CollisionReport {
  colliding: boolean;
  contacts: CollisionContact[];
  /** Smallest separation over all checked pairs (lower bound for pairs culled by the broad phase). */
  minClearance: number;
  closest: { componentA: string; componentB: string; distance: number } | null;
}

export interface CheckOptions {
  /** Safety margin (m): a checked pair with separation ≤ margin is reported as a collision. */
  margin?: number;
  extraAllowances?: readonly ExtraAllowance[];
  /** Exact narrow phase is skipped when the AABB gap exceeds this (m); the gap is then used as a lower bound. */
  broadPhaseCutoff?: number;
  /** Pairs to leave out of the decision (used to let a move leave a contact it starts in). */
  excludePairKeys?: ReadonlySet<string>;
}

const DEFAULT_MARGIN = 0.001;
const DEFAULT_CUTOFF = 0.08;

function matchExtra(extra: readonly ExtraAllowance[] | undefined, body: RobotBody, otherName: string): Allowance | null {
  if (!extra) return null;
  for (const entry of extra) {
    const robotMatch = typeof entry.robot === 'string' ? entry.robot === body.component : entry.robot(body);
    if (robotMatch && entry.other === otherName) return { mode: entry.mode, reason: entry.reason };
  }
  return null;
}

function buildPairs(config: RobotConfig, bodies: readonly RobotBody[], env: readonly EnvironmentBody[], options: CheckOptions): Pair[] {
  const margin = options.margin ?? DEFAULT_MARGIN;
  const pairs: Pair[] = [];
  const thresholdFor = (allowance: Allowance | null) => allowance?.mode === 'touch' ? -CONTACT_TOLERANCE : margin;
  for (let i = 0; i < bodies.length; i++) {
    const a = bodies[i];
    const isPayload = a.kind === 'payload';
    for (let j = i + 1; j < bodies.length; j++) {
      const b = bodies[j];
      const allowance = matchExtra(options.extraAllowances, a, b.component)
        ?? matchExtra(options.extraAllowances, b, a.component)
        ?? selfAllowance(config, a, b);
      if (allowance?.mode === 'ignore') continue;
      // Both static: their relation never changes and they are mounted together.
      if (a.link === 0 && b.link === 0) continue;
      const payloadPair = isPayload || b.kind === 'payload';
      pairs.push({ a: i, b: j, threshold: thresholdFor(allowance), category: payloadPair ? 'payload-self' : 'self', allowance });
    }
    for (let e = 0; e < env.length; e++) {
      const obstacle = env[e];
      if (isPayload && obstacle.objectId === a.objectId) continue; // the held object itself
      const allowance = matchExtra(options.extraAllowances, a, obstacle.name) ?? environmentAllowance(a, obstacle);
      if (allowance?.mode === 'ignore') continue;
      const base: ContactCategory = obstacle.category === 'floor' ? 'floor' : obstacle.category === 'object' ? 'object' : 'environment';
      const category = (isPayload ? `payload-${base === 'environment' ? 'environment' : base}` : base) as ContactCategory;
      pairs.push({ a: i, b: -1 - e, threshold: thresholdFor(allowance), category, allowance });
    }
  }
  return pairs;
}

export const pairKey = (componentA: string, componentB: string): string => `${componentA}|${componentB}`;

interface PairEvaluation { distance: number; exact: boolean }

function evaluate(
  pair: Pair, bodies: readonly RobotBody[], env: readonly EnvironmentBody[], aabbs: readonly Aabb[], cutoff: number,
  withWitness: boolean,
): PairEvaluation & { contact?: Omit<CollisionContact, 'category' | 'componentA' | 'componentB' | 'linkA' | 'linkB' | 'jointIndex'> } {
  const A = bodies[pair.a];
  if (pair.b < 0) {
    const obstacle = env[-1 - pair.b];
    if (!obstacle.shape) {
      const plane = clearanceAbovePlane(A.shape, obstacle.planeZ!);
      if (!withWitness) return { distance: plane.distance, exact: true };
      const onPlane: Vec3 = [plane.point[0], plane.point[1], obstacle.planeZ!];
      return {
        distance: plane.distance, exact: true,
        contact: {
          distance: plane.distance, penetrationDepth: plane.distance < 0 ? -plane.distance : null, depthUnknown: false,
          pointA: plane.point, pointB: onPlane, point: scale(add(plane.point, onPlane), 0.5),
        },
      };
    }
    const gap = aabbGap(aabbs[pair.a], obstacle.aabb!);
    if (gap > cutoff && !withWitness) return { distance: gap, exact: false };
    return narrow(A.shape, obstacle.shape, withWitness);
  }
  const gap = aabbGap(aabbs[pair.a], aabbs[pair.b]);
  if (gap > cutoff && !withWitness) return { distance: gap, exact: false };
  return narrow(A.shape, bodies[pair.b].shape, withWitness);
}

function narrow(a: ConvexShape, b: ConvexShape, withWitness: boolean) {
  const result = shapeDistance(a, b);
  // Deep (core) overlap: `distance` is a conservative lower bound (see axisSeparationBound).
  const distance = result.distance;
  if (!withWitness) return { distance, exact: true };
  return {
    distance, exact: true,
    contact: {
      distance,
      penetrationDepth: !result.deep && distance < 0 ? -distance : null,
      depthUnknown: result.deep,
      pointA: result.pointA, pointB: result.pointB, point: scale(add(result.pointA, result.pointB), 0.5),
    },
  };
}

function names(pair: Pair, bodies: readonly RobotBody[], env: readonly EnvironmentBody[]) {
  const A = bodies[pair.a];
  if (pair.b < 0) {
    return { componentA: A.component, componentB: env[-1 - pair.b].name, linkA: A.link, linkB: null, jointIndex: A.jointIndex };
  }
  const B = bodies[pair.b];
  return { componentA: A.component, componentB: B.component, linkA: A.link, linkB: B.link, jointIndex: A.jointIndex };
}

/** Pair distances at one configuration; `exact[k]` = 0 when d[k] is only the AABB-gap lower bound. */
export interface PairSample {
  bodies: readonly RobotBody[];
  aabbs: Aabb[];
  d: Float64Array;
  exact: Uint8Array;
}

function sameShapes(a: readonly RobotBody[], b: readonly RobotBody[]): boolean {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) {
    if (a[i].component !== b[i].component) return false;
    const x = a[i].shape as unknown as Record<string, unknown>, y = b[i].shape as unknown as Record<string, unknown>;
    for (const key in x) {
      const u = x[key], v = y[key];
      if (Array.isArray(u)) {
        const w = v as unknown[];
        for (let j = 0; j < u.length; j++) {
          const uj = u[j], wj = w[j];
          if (Array.isArray(uj)) { for (let m = 0; m < uj.length; m++) if (uj[m] !== (wj as number[])[m]) return false; }
          else if (uj !== wj) return false;
        }
      } else if (u !== v) return false;
    }
  }
  return true;
}

/**
 * Prepared query: pairs and broad-phase data for one body/environment structure. Reuse it for many
 * configurations of the same robot (same payload and gripper opening).
 */
export class CollisionQuery {
  readonly pairs: Pair[];
  /** False for pairs removed by `excludePairKeys`; they are neither evaluated nor used to decide. */
  readonly active: boolean[];
  private readonly margin: number;
  private readonly cutoff: number;
  /** Exact distances of q-independent pairs (static base parts vs the environment). */
  private readonly staticDistance: Float64Array;
  private readonly isStatic: Uint8Array;
  /** Last segment end, reused as the next segment start (servo steps chain end to start). */
  memo: PairSample | null = null;

  constructor(
    readonly config: RobotConfig,
    templateBodies: readonly RobotBody[],
    readonly env: readonly EnvironmentBody[],
    options: CheckOptions = {},
  ) {
    this.pairs = buildPairs(config, templateBodies, env, options);
    this.margin = options.margin ?? DEFAULT_MARGIN;
    this.cutoff = options.broadPhaseCutoff ?? DEFAULT_CUTOFF;
    const exclude = options.excludePairKeys;
    this.active = this.pairs.map((pair) => {
      if (!exclude || exclude.size === 0) return true;
      const n = names(pair, templateBodies, env);
      return !exclude.has(pairKey(n.componentA, n.componentB));
    });
    this.staticDistance = new Float64Array(this.pairs.length);
    this.isStatic = new Uint8Array(this.pairs.length);
    const aabbs = templateBodies.map((body) => aabbOf(body.shape));
    this.pairs.forEach((pair, k) => {
      if (pair.b < 0 && templateBodies[pair.a].link === 0) {
        this.isStatic[k] = 1;
        this.staticDistance[k] = evaluate(pair, templateBodies, env, aabbs, Number.POSITIVE_INFINITY, false).distance;
      }
    });
  }

  /**
   * Per-pair distances at a configuration. Pairs whose AABB gap exceeds `exactWithin` keep the gap
   * as a lower bound (exact flag 0); refine() makes a pair exact on demand.
   */
  sample(bodies: readonly RobotBody[], exactWithin = this.cutoff): PairSample {
    const aabbs = bodies.map((body) => aabbOf(body.shape));
    const d = new Float64Array(this.pairs.length);
    const exact = new Uint8Array(this.pairs.length);
    for (let k = 0; k < this.pairs.length; k++) {
      if (!this.active[k]) { d[k] = Number.POSITIVE_INFINITY; exact[k] = 1; continue; }
      if (this.isStatic[k]) { d[k] = this.staticDistance[k]; exact[k] = 1; continue; }
      const result = evaluate(this.pairs[k], bodies, this.env, aabbs, exactWithin, false);
      d[k] = result.distance;
      exact[k] = result.exact ? 1 : 0;
    }
    return { bodies, aabbs, d, exact };
  }

  /** Replaces a lower bound by the exact distance of pair k. */
  refine(sample: PairSample, k: number): number {
    if (!sample.exact[k]) {
      sample.d[k] = evaluate(this.pairs[k], sample.bodies, this.env, sample.aabbs, Number.POSITIVE_INFINITY, false).distance;
      sample.exact[k] = 1;
    }
    return sample.d[k];
  }

  /** Per-pair distance lower bounds (exact when within the broad-phase cutoff). */
  distances(bodies: readonly RobotBody[]): Float64Array {
    return this.sample(bodies).d;
  }

  /** True if pair k counts as colliding at the given distance. */
  violates(k: number, distance: number, _bodies?: readonly RobotBody[]): boolean {
    return this.active[k] && distance <= this.pairs[k].threshold;
  }

  /** True when any active pair violates its threshold (exact decision: gaps above it are lower bounds). */
  sampleViolates(sample: PairSample): boolean {
    for (let k = 0; k < sample.d.length; k++) if (this.violates(k, sample.d[k])) return true;
    return false;
  }

  /** Decision-only sample: exact narrow phase only where the AABB gap is within the threshold. */
  decisionSample(bodies: readonly RobotBody[]): PairSample {
    return this.sample(bodies, Math.max(this.margin, CONTACT_TOLERANCE));
  }

  /** Full report with categories, witness points and penetration depths. */
  report(bodies: readonly RobotBody[]): CollisionReport {
    const quick = this.sample(bodies);
    const contacts: CollisionContact[] = [];
    let minClearance = Number.POSITIVE_INFINITY;
    let closest: CollisionReport['closest'] = null;
    for (let k = 0; k < this.pairs.length; k++) {
      if (!this.active[k]) continue;
      const pair = this.pairs[k];
      const distance = quick.d[k];
      if (pair.allowance?.mode !== 'touch' && distance < minClearance) {
        minClearance = distance;
        const n = names(pair, bodies, this.env);
        closest = { componentA: n.componentA, componentB: n.componentB, distance };
      }
      if (distance > pair.threshold) continue;
      const full = evaluate(pair, bodies, this.env, quick.aabbs, Number.POSITIVE_INFINITY, true);
      contacts.push({ category: pair.category, ...names(pair, bodies, this.env), ...full.contact!, allowance: pair.allowance?.reason });
    }
    contacts.sort((x, y) => x.distance - y.distance);
    return { colliding: contacts.length > 0, contacts, minClearance, closest };
  }

  get safetyMargin(): number { return this.margin; }

  /** Exact signed distances of the active pairs selected by component names (diagnostics, verification). */
  exactDistances(
    bodies: readonly RobotBody[],
    select: (componentA: string, componentB: string) => boolean,
  ): Array<{ componentA: string; componentB: string; distance: number }> {
    const aabbs = bodies.map((body) => aabbOf(body.shape));
    const out: Array<{ componentA: string; componentB: string; distance: number }> = [];
    for (let k = 0; k < this.pairs.length; k++) {
      if (!this.active[k]) continue;
      const n = names(this.pairs[k], bodies, this.env);
      if (!select(n.componentA, n.componentB)) continue;
      out.push({ componentA: n.componentA, componentB: n.componentB,
        distance: evaluate(this.pairs[k], bodies, this.env, aabbs, Number.POSITIVE_INFINITY, false).distance });
    }
    return out;
  }
}

/* ------------------------------------------------------------------ continuous (segment) checking */

export interface SegmentCheckResult {
  /** True when every configuration on the straight joint segment is certified collision-free. */
  free: boolean;
  /** Earliest colliding parameter t ∈ [0, 1] found (resolution ≤ `resolution` of workspace motion). */
  t: number | null;
  q: number[] | null;
  /** Last parameter known to be collision-free before `t` (0 when the start already collides). */
  tFree: number | null;
  qFree: number[] | null;
  report: CollisionReport | null;
  /** Number of configurations evaluated. */
  evaluations: number;
  /** Pairs left out because they were in contact at the start (allowEscapeFromStart). */
  escapedPairs: string[];
}

export interface SegmentOptions extends CheckOptions {
  /** Workspace motion (m) below which an uncertified interval is resolved by its endpoints. */
  resolution?: number;
  /** Pairs in contact at t = 0 are not allowed to block the move (lets a move leave a contact). */
  allowEscapeFromStart?: boolean;
  /** Prepared query for this body structure (reuses pairs, static distances and the end memo). */
  query?: CollisionQuery;
}

/**
 * Conservative advancement on a straight joint-space segment q(t) = q0 + t(q1 − q0).
 *
 * Reference: F. Schwarzer, M. Saha, J.-C. Latombe, "Adaptive dynamic collision checking for single
 * and multiple articulated robots in complex environments", IEEE Trans. Robotics 21(3), 2005.
 *
 * For a body on link k, no point moves farther than λ = Σ_{j ≤ k} |Δq_j| · ρ_j over the interval,
 * where ρ_j bounds its distance from joint axis j (axisLeverBounds). For two robot bodies on links
 * k < l only joints k+1..l change their relative pose. A pair with distance lower bounds d0, d1 at
 * the interval ends is certified free over the whole interval when λ < (d0 − m) + (d1 − m);
 * otherwise its bounds are made exact and, if still uncertified, the interval is bisected. The method
 * never misses a collision deeper than `resolution` / 2 below the margin. A free servo-sized step
 * costs one evaluation when the previous step's end is reused.
 */
export function checkJointSegment(
  config: RobotConfig,
  q0: readonly number[],
  q1: readonly number[],
  bodiesAt: (q: readonly number[]) => RobotBody[],
  env: readonly EnvironmentBody[],
  options: SegmentOptions = {},
): SegmentCheckResult {
  const resolution = options.resolution ?? 1e-4;
  const bodies0 = bodiesAt(q0);
  let query = options.query ?? new CollisionQuery(config, bodies0, env, options);
  let evaluations = 0;
  const memo = query.memo;
  let s0: PairSample;
  if (memo && sameShapes(memo.bodies, bodies0)) s0 = memo;
  else { s0 = query.decisionSample(bodies0); evaluations++; }
  const escapedPairs: string[] = [];
  if (options.allowEscapeFromStart && query.sampleViolates(s0)) {
    const exclude = new Set(options.excludePairKeys ?? []);
    for (let k = 0; k < query.pairs.length; k++) {
      if (query.violates(k, s0.d[k])) {
        const n = names(query.pairs[k], bodies0, env);
        exclude.add(pairKey(n.componentA, n.componentB));
        escapedPairs.push(pairKey(n.componentA, n.componentB));
      }
    }
    query = new CollisionQuery(config, bodies0, env, { ...options, excludePairKeys: exclude });
    s0 = query.decisionSample(bodies0);
    evaluations++;
  }

  // Lever bounds, computed once (rigid-body invariant).
  const fk = forwardKinematics(config.dh, q0);
  const levers = bodies0.map((body) => axisLeverBounds(config, body, position(fk.frames[body.refFrame]) as Vec3));
  const n = config.dh.length;
  const pairJointRange = query.pairs.map((pair) => {
    const A = bodies0[pair.a];
    if (pair.b < 0) return { lo: 0, hi: Math.min(A.link, n), body: pair.a };
    const B = bodies0[pair.b];
    // Relative motion of the higher link in the frame of the lower one: joints lower+1 .. higher.
    const [low, high] = A.link <= B.link ? [pair.a, pair.b] : [pair.b, pair.a];
    return { lo: bodies0[low].link, hi: Math.min(bodies0[high].link, n), body: high };
  });
  const dq = q0.map((value, j) => q1[j] - value);
  const unitBound = query.pairs.map((_, k) => {
    const range = pairJointRange[k];
    let total = 0;
    for (let j = range.lo; j < range.hi; j++) total += Math.abs(dq[j]) * levers[range.body][j];
    return total;
  });
  const qAt = (t: number) => q0.map((value, j) => value + dq[j] * t);
  const outcome = sweep(query, s0, (t) => { evaluations++; return query.decisionSample(bodiesAt(qAt(t))); }, unitBound, resolution);
  if (!options.query || query === options.query) query.memo = outcome.s1;
  const report = outcome.hit === null ? null : query.report(bodiesAt(qAt(outcome.hit)));
  return {
    free: outcome.hit === null, t: outcome.hit, q: outcome.hit === null ? null : qAt(outcome.hit),
    tFree: outcome.lastFree, qFree: qAt(outcome.lastFree), report, evaluations, escapedPairs,
  };
}

/**
 * Conservative advancement over a one-parameter motion t ∈ [0, 1] (shared by joint segments and
 * gripper sweeps). `unitBound[k]` bounds how far pair k's relative geometry moves over the whole
 * motion; over a sub-interval of length Δt it moves at most unitBound[k]·Δt.
 */
export function sweep(
  query: CollisionQuery,
  s0: PairSample,
  sampleAt: (t: number) => PairSample,
  unitBound: readonly number[],
  resolution = 1e-4,
): { hit: number | null; lastFree: number; s1: PairSample } {
  if (query.sampleViolates(s0)) return { hit: 0, lastFree: 0, s1: s0 };
  const s1 = sampleAt(1);
  /** Pair k certified free on [a, b]? Refines lower bounds to exact values before giving up. */
  const certified = (k: number, span: number, a: PairSample, b: PairSample): boolean => {
    const bound = unitBound[k] * span, threshold = query.pairs[k].threshold;
    if (bound < (a.d[k] - threshold) + (b.d[k] - threshold)) return true;
    if (a.exact[k] && b.exact[k]) return false;
    return bound < (query.refine(a, k) - threshold) + (query.refine(b, k) - threshold);
  };
  let lastFree = 0;
  // Depth-first bisection, earliest interval first. Returns the first colliding t, or null.
  const solve = (ta: number, a: PairSample, tb: number, b: PairSample, depth: number): number | null => {
    const span = tb - ta;
    let worst = 0;
    for (let k = 0; k < query.pairs.length; k++) {
      if (!query.active[k] || certified(k, span, a, b)) continue;
      worst = Math.max(worst, unitBound[k] * span);
    }
    if (worst === 0) { lastFree = Math.max(lastFree, tb); return null; }
    if (worst <= resolution || depth > 48) {
      // Grazing within the resolution: accepted only when both ends are free.
      if (!query.sampleViolates(b)) { lastFree = Math.max(lastFree, tb); return null; }
      return tb;
    }
    const tm = (ta + tb) / 2;
    const m = sampleAt(tm);
    if (query.sampleViolates(m)) return solve(ta, a, tm, m, depth + 1) ?? tm;
    return solve(ta, a, tm, m, depth + 1) ?? solve(tm, m, tb, b, depth + 1);
  };
  const hit = solve(0, s0, 1, s1, 0);
  return { hit, lastFree: hit === null ? 1 : Math.min(lastFree, hit), s1 };
}

/**
 * Checks a gripper opening change at a fixed arm configuration. Fingers and pads translate along the
 * closing axis by at most |Δopening| · travel; no other body moves.
 */
export function checkGripperSweep(
  query: CollisionQuery,
  bodiesAtOpening: (percent: number) => RobotBody[],
  fromPercent: number,
  toPercent: number,
  travelPerFingerM: number,
  resolution = 1e-4,
): { free: boolean; hitPercent: number | null; report: CollisionReport | null } {
  const at = (t: number) => fromPercent + (toPercent - fromPercent) * t;
  const s0 = query.decisionSample(bodiesAtOpening(fromPercent));
  const move = (Math.abs(toPercent - fromPercent) / 100) * travelPerFingerM;
  const unitBound = query.pairs.map((pair) => {
    const a = s0.bodies[pair.a], b = pair.b >= 0 ? s0.bodies[pair.b] : null;
    const moves = (body: RobotBody | null) => !!body && (body.kind === 'finger' || body.kind === 'pad');
    // Finger vs payload/other fingers: both may move (opposite fingers approach each other).
    return (moves(a) ? move : 0) + (moves(b) ? move : 0);
  });
  const outcome = sweep(query, s0, (t) => query.decisionSample(bodiesAtOpening(at(t))), unitBound, resolution);
  if (outcome.hit === null) return { free: true, hitPercent: null, report: null };
  return { free: false, hitPercent: at(outcome.hit), report: query.report(bodiesAtOpening(at(outcome.hit))) };
}
