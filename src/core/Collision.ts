import { RobotConfig, WorkObject, tableCenter } from './RobotConfig';
import type { ManipulationObject } from './ManipulationObject';
import { Vec3, rpyToRotation } from '../kinematics/Transformation';
import { ConvexShape } from '../collision/ConvexShapes';
import {
  CollisionContact, CollisionQuery, CollisionReport, ContactCategory, ExtraAllowance, checkJointSegment, environmentBodies,
} from '../collision/CollisionChecker';
import { AttachedPayload, RobotBody, robotBodies } from '../collision/RobotGeometry';

/**
 * Compatibility façade over the convex collision engine in src/collision/.
 *
 * Narrow phase: GJK distance on the rendered convex parts (Gjk.ts). Broad phase: AABB culling.
 * Self-collision: every pair except those the allowed-collision matrix excludes with a stated reason
 * (CollisionChecker.selfAllowance). Swept checks: conservative advancement (checkJointSegment).
 */

/** Legacy body view; `body` carries the exact engine geometry. */
export interface CollisionBody {
  jointIndex: number;
  start: Vec3;
  end: Vec3;
  radius: number;
  component?: string;
  /** Link index of the body (legacy name). */
  chainIndex?: number;
  endRadius?: number;
  shape?: 'capsule' | 'vertical-cylinder' | 'oriented-box' | 'cylinder' | 'frustum' | 'sphere';
  axes?: [Vec3, Vec3, Vec3];
  halfExtents?: Vec3;
  /** Obstacle names this body may not be tested against (legacy per-body ACM). */
  ignoreObstacles?: readonly string[];
  /** Exact engine body. */
  body?: RobotBody;
}

export interface AabbObstacle { type: 'aabb'; name: string; min: Vec3; max: Vec3 }
export interface PlaneObstacle { type: 'plane'; name: string; z: number }
export interface SphereObstacle { type: 'sphere'; name: string; center: Vec3; radius: number }
export interface VerticalCylinderObstacle {
  type: 'vertical-cylinder'; name: string; center: [number, number]; radius: number; minZ: number; maxZ: number;
}
/** Rotated box (work object with a non-identity orientation). */
export interface OrientedBoxObstacle { type: 'obb'; name: string; center: Vec3; axes: [Vec3, Vec3, Vec3]; halfExtents: Vec3 }
/** Tilted cylinder (work object with roll or pitch). */
export interface CylinderObstacle { type: 'cylinder'; name: string; center: Vec3; axis: Vec3; radius: number; halfHeight: number }

export type CollisionObstacle =
  | AabbObstacle | PlaneObstacle | SphereObstacle | VerticalCylinderObstacle | OrientedBoxObstacle | CylinderObstacle;

/** One colliding pair. `obstacle` is the other component or obstacle name (legacy field). */
export interface CollisionHit {
  jointIndex: number;
  obstacle: string;
  component?: string;
  category?: ContactCategory;
  /** Signed separation (m); negative = penetration. */
  distance?: number;
  penetrationDepth?: number | null;
  depthUnknown?: boolean;
  /** Contact location (m, robot frame). */
  point?: Vec3;
  /** True when the contact was found ahead of the motion (the robot was stopped before it). */
  predicted?: boolean;
  /** 1-based trajectory segment, when the hit comes from trajectory validation. */
  segment?: number;
}
export interface CollisionResult {
  colliding: boolean;
  hits: CollisionHit[];
  minClearance: number;
  report?: CollisionReport;
}
/** Safety margin (m): separations at or below it count as collisions. */
export const COLLISION_MARGIN = 0.001;

function legacyView(body: RobotBody): CollisionBody {
  const base = { jointIndex: body.jointIndex, component: body.component, chainIndex: body.link, body };
  const s = body.shape;
  switch (s.kind) {
    case 'box': return { ...base, shape: 'oriented-box', start: s.center, end: s.center, radius: 0, axes: s.axes, halfExtents: s.half };
    case 'sphere': return { ...base, shape: 'sphere', start: s.center, end: s.center, radius: s.radius, endRadius: s.radius };
    case 'capsule': return { ...base, shape: 'capsule', start: s.a, end: s.b, radius: s.radius, endRadius: s.radius };
    case 'frustum': return { ...base, shape: 'frustum', start: s.a, end: s.b, radius: s.radiusA, endRadius: s.radiusB };
    case 'cylinder': {
      const lo: Vec3 = [0, 1, 2].map((k) => s.center[k] - s.axis[k] * s.halfHeight) as Vec3;
      const hi: Vec3 = [0, 1, 2].map((k) => s.center[k] + s.axis[k] * s.halfHeight) as Vec3;
      return { ...base, shape: 'cylinder', start: lo, end: hi, radius: s.radius, endRadius: s.radius };
    }
  }
}

/** Engine body for a legacy body built by hand (no `body` field). */
function engineBody(body: CollisionBody): RobotBody {
  if (body.body) return body.body;
  const link = body.chainIndex ?? body.jointIndex;
  let shape: ConvexShape;
  if (body.shape === 'oriented-box') {
    shape = { kind: 'box', center: body.start, axes: body.axes!, half: body.halfExtents! };
  } else if (body.shape === 'vertical-cylinder' || body.shape === 'cylinder') {
    const axis = [0, 1, 2].map((k) => body.end[k] - body.start[k]) as Vec3;
    const h = Math.hypot(...axis);
    shape = { kind: 'cylinder', center: [0, 1, 2].map((k) => (body.start[k] + body.end[k]) / 2) as Vec3,
      axis: axis.map((v) => v / h) as Vec3, radius: body.radius, halfHeight: h / 2 };
  } else if (body.shape === 'frustum') {
    shape = { kind: 'frustum', a: body.start, b: body.end, radiusA: body.radius, radiusB: body.endRadius ?? body.radius };
  } else {
    // Legacy tapered capsule: enclose with the larger radius (conservative).
    shape = { kind: 'capsule', a: body.start, b: body.end, radius: Math.max(body.radius, body.endRadius ?? body.radius) };
  }
  return { component: body.component ?? `J${body.jointIndex} body`, kind: 'link', link, jointIndex: body.jointIndex, refFrame: link, shape };
}

/**
 * Collision bodies of the rendered robot at q (see collision/RobotGeometry.ts).
 * @param attached held object: an AttachedPayload makes it a robot body; a bare id keeps the legacy
 *   behaviour of letting the fingers and pads ignore that obstacle.
 */
export function collisionBodies(
  config: RobotConfig,
  q: readonly number[],
  gripperOpeningPercent = 70,
  attached: string | AttachedPayload | null = null,
): CollisionBody[] {
  const payload = attached && typeof attached === 'object' ? attached : null;
  const bodies = tagBodies(robotBodies(config, q, gripperOpeningPercent, payload).map(legacyView), config);
  if (typeof attached === 'string') {
    const ignore = [`work object ${attached}`];
    for (const body of bodies) if (body.body!.kind === 'finger' || body.body!.kind === 'pad') body.ignoreObstacles = ignore;
  }
  return bodies;
}

/**
 * Collision world for the configured workbench, collection bin, work objects and floor plane.
 * A held object is a robot body (see AttachedPayload), so callers normally pass its id with a null
 * position to leave it out here; passing a position keeps the legacy "moving obstacle" behaviour.
 */
export function getObstacles(
  config: RobotConfig,
  manipulationObjects: readonly ManipulationObject[] = [],
  attachedObjectId: string | null = null,
  attachedObjectPosition: Vec3 | null = null,
): CollisionObstacle[] {
  const { table, mount } = config.environment;
  const [cx, cy] = tableCenter(table, mount);
  const xmin = cx - table.depth / 2, xmax = cx + table.depth / 2;
  const ymin = cy - table.width / 2, ymax = cy + table.width / 2;
  const obstacles: CollisionObstacle[] = [{
    type: 'aabb', name: 'table top',
    min: [xmin, ymin, -table.topThickness], max: [xmax, ymax, 0],
  }];
  const { bin } = config.environment;
  const [binX, binY, binZ] = bin.position;
  const binBottomTop = binZ + bin.bottomThickness;
  const binWallTop = binBottomTop + bin.wallHeight;
  obstacles.push({ type: 'aabb', name: 'collection bin bottom',
    min: [binX - bin.width / 2, binY - bin.depth / 2, binZ],
    max: [binX + bin.width / 2, binY + bin.depth / 2, binBottomTop] });
  obstacles.push(
    { type: 'aabb', name: 'collection bin front wall', min: [binX - bin.width / 2, binY - bin.depth / 2, binBottomTop], max: [binX + bin.width / 2, binY - bin.depth / 2 + bin.wallThickness, binWallTop] },
    { type: 'aabb', name: 'collection bin back wall', min: [binX - bin.width / 2, binY + bin.depth / 2 - bin.wallThickness, binBottomTop], max: [binX + bin.width / 2, binY + bin.depth / 2, binWallTop] },
    { type: 'aabb', name: 'collection bin left wall', min: [binX - bin.width / 2, binY - bin.depth / 2 + bin.wallThickness, binBottomTop], max: [binX - bin.width / 2 + bin.wallThickness, binY + bin.depth / 2 - bin.wallThickness, binWallTop] },
    { type: 'aabb', name: 'collection bin right wall', min: [binX + bin.width / 2 - bin.wallThickness, binY - bin.depth / 2 + bin.wallThickness, binBottomTop], max: [binX + bin.width / 2, binY + bin.depth / 2 - bin.wallThickness, binWallTop] },
  );
  const legTop = -table.topThickness;
  const legBottom = -table.height;
  const legHeight = Math.max(0, legTop - legBottom);
  const legOffsetX = table.depth / 2 - table.legSize / 2;
  const legOffsetY = table.width / 2 - table.legSize / 2;
  for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
    const x = cx + sx * legOffsetX, y = cy + sy * legOffsetY;
    obstacles.push({
      type: 'aabb', name: 'table leg',
      min: [x - table.legSize / 2, y - table.legSize / 2, legBottom],
      max: [x + table.legSize / 2, y + table.legSize / 2, legBottom + legHeight],
    });
  }

  const railZ = -table.height / 2;
  const railHalfLength = Math.max(0, table.depth / 2 - table.railInset);
  const railHalfWidth = Math.max(0, table.width / 2 - table.railInset);
  const railHalfHeight = table.railHeight / 2;
  const railHalfThickness = table.legSize / 2;
  for (const sy of [-1, 1]) {
    const y = cy + sy * (table.width / 2 - table.railInset - railHalfThickness);
    obstacles.push({
      type: 'aabb', name: 'table rail',
      min: [cx - railHalfLength, y - railHalfThickness, railZ - railHalfHeight],
      max: [cx + railHalfLength, y + railHalfThickness, railZ + railHalfHeight],
    });
  }
  for (const sx of [-1, 1]) {
    const x = cx + sx * (table.depth / 2 - table.railInset - railHalfThickness);
    obstacles.push({
      type: 'aabb', name: 'table rail',
      min: [x - railHalfThickness, cy - railHalfWidth, railZ - railHalfHeight],
      max: [x + railHalfThickness, cy + railHalfWidth, railZ + railHalfHeight],
    });
  }
  const runtimeById = new Map<string, ManipulationObject>();
  for (const object of manipulationObjects) {
    if (!runtimeById.has(object.id)) runtimeById.set(object.id, object);
  }
  const includedObjectIds = new Set<string>();
  const appendObject = (object: WorkObject): void => {
    if (includedObjectIds.has(object.id) || (object.id === attachedObjectId && !attachedObjectPosition)) return;
    includedObjectIds.add(object.id);
    const [sx, sy, sz] = object.size;
    const objectPosition = object.id === attachedObjectId && attachedObjectPosition
      ? attachedObjectPosition
      : object.position;
    const name = `work object ${object.id}`;
    const orientation = (object as Partial<ManipulationObject>).orientation;
    const rotated = !!orientation && (orientation.roll !== 0 || orientation.pitch !== 0 || orientation.yaw !== 0);
    const tilted = !!orientation && (orientation.roll !== 0 || orientation.pitch !== 0);
    if (object.shape === 'sphere') {
      obstacles.push({ type: 'sphere', name, center: objectPosition, radius: sx / 2 });
    } else if (object.shape === 'cylinder' && tilted) {
      const R = rpyToRotation(orientation!);
      obstacles.push({ type: 'cylinder', name, center: objectPosition, axis: [R[0][2], R[1][2], R[2][2]], radius: sx / 2, halfHeight: sz / 2 });
    } else if (object.shape === 'box' && rotated) {
      const R = rpyToRotation(orientation!);
      obstacles.push({
        type: 'obb', name, center: objectPosition, halfExtents: [sx / 2, sy / 2, sz / 2],
        axes: [[R[0][0], R[1][0], R[2][0]], [R[0][1], R[1][1], R[2][1]], [R[0][2], R[1][2], R[2][2]]],
      });
    } else if (object.shape === 'cylinder') {
      obstacles.push({
        type: 'vertical-cylinder', name, center: [objectPosition[0], objectPosition[1]], radius: sx / 2,
        minZ: objectPosition[2] - sz / 2, maxZ: objectPosition[2] + sz / 2,
      });
    } else {
      obstacles.push({
        type: 'aabb', name,
        min: [objectPosition[0] - sx / 2, objectPosition[1] - sy / 2, objectPosition[2] - sz / 2],
        max: [objectPosition[0] + sx / 2, objectPosition[1] + sy / 2, objectPosition[2] + sz / 2],
      });
    }
  };
  // A runtime manipulation object is authoritative when a configured fixture shares its ID.
  for (const object of config.environment.objects) {
    appendObject(runtimeById.get(object.id) ?? object);
  }
  for (const object of runtimeById.values()) appendObject(object);
  obstacles.push({ type: 'plane', name: 'floor', z: -table.height });
  return obstacles;
}


/** Backwards-compatible name; all obstacle sources are handled by getObstacles. */
export const collisionObstacles = getObstacles;

const queryCache = new WeakMap<readonly CollisionObstacle[], Map<string, CollisionQuery>>();

function ignoreAllowances(bodies: readonly CollisionBody[]): ExtraAllowance[] {
  const extra: ExtraAllowance[] = [];
  for (const body of bodies) for (const name of body.ignoreObstacles ?? []) {
    extra.push({ robot: engineBody(body).component, other: name, mode: 'ignore', reason: 'Caller-supplied exclusion.' });
  }
  return extra;
}

/** Prepared (cached) query for this body structure and obstacle list. */
export function collisionQuery(
  config: RobotConfig | null,
  bodies: readonly CollisionBody[],
  obstacles: readonly CollisionObstacle[],
  margin = COLLISION_MARGIN,
  extraAllowances: readonly ExtraAllowance[] = [],
): CollisionQuery {
  const engine = bodies.map(engineBody);
  const extra = [...ignoreAllowances(bodies), ...extraAllowances];
  const key = `${margin}|${engine.map((b) => `${b.component}:${b.link}`).join(',')}|${extra.map((e) => `${String(e.robot)}>${e.other}:${e.mode}`).join(',')}`;
  let perObstacles = queryCache.get(obstacles);
  if (!perObstacles) { perObstacles = new Map(); queryCache.set(obstacles, perObstacles); }
  let query = perObstacles.get(key);
  if (!query) {
    query = new CollisionQuery(config ?? MINIMAL_CONFIG(engine), engine, environmentBodies(obstacles), { margin, extraAllowances: extra });
    if (perObstacles.size > 64) perObstacles.clear();
    perObstacles.set(key, query);
  }
  return query;
}

/** ACM decisions need only the DH rows; hand-built legacy bodies use a chain with no point links. */
function MINIMAL_CONFIG(bodies: readonly RobotBody[]): RobotConfig {
  const links = Math.max(1, ...bodies.map((b) => b.link));
  return { dh: Array.from({ length: links }, () => ({ name: '', thetaOffset: 0, d: 1, a: 1, alpha: 0 })) } as unknown as RobotConfig;
}

export function toHits(contacts: readonly CollisionContact[]): CollisionHit[] {
  return contacts.map((contact) => ({
    jointIndex: contact.jointIndex, obstacle: contact.componentB, component: contact.componentA, category: contact.category,
    distance: contact.distance, penetrationDepth: contact.penetrationDepth, depthUnknown: contact.depthUnknown, point: contact.point,
  }));
}

/**
 * Static check of one configuration: robot vs environment, objects, floor and itself.
 * @param config supplies the DH chain for the allowed-collision matrix (optional for legacy callers).
 */
export function collides(
  bodies: readonly CollisionBody[],
  obstacles: readonly CollisionObstacle[],
  margin = COLLISION_MARGIN,
  config: RobotConfig | null = null,
): CollisionResult {
  const engine = bodies.map(engineBody);
  const report = collisionQuery(config ?? configFromBodies(bodies), bodies, obstacles, margin).report(engine);
  return { colliding: report.colliding, hits: toHits(report.contacts), minClearance: report.minClearance, report };
}

const configRegistry = new WeakMap<RobotBody, RobotConfig>();
function configFromBodies(bodies: readonly CollisionBody[]): RobotConfig | null {
  for (const body of bodies) {
    const config = body.body && configRegistry.get(body.body);
    if (config) return config;
  }
  return null;
}
/** Remembers which configuration produced a body list so `collides` can apply the full ACM. */
export function tagBodies<T extends CollisionBody[]>(bodies: T, config: RobotConfig): T {
  for (const body of bodies) if (body.body) configRegistry.set(body.body, config);
  return bodies;
}

/** Bisects a joint-space segment and returns its last free point (16 bisections). */
export function stopAtContact(
  qFrom: readonly number[],
  qTo: readonly number[],
  isFree: (q: readonly number[]) => boolean,
): number[] {
  let low = 0, high = 1;
  for (let i = 0; i < 16; i++) {
    const mid = (low + high) / 2;
    const q = qFrom.map((v, j) => v + (qTo[j] - v) * mid);
    if (isFree(q)) low = mid;
    else high = mid;
  }
  return qFrom.map((v, j) => v + (qTo[j] - v) * low);
}

/**
 * First collision along the straight joint segment qFrom → qTo, by conservative advancement
 * (collision/CollisionChecker.checkJointSegment). Contacts present at qFrom do not block the move,
 * so a robot can always back out of a contact. Returns null when the whole segment is certified free.
 */
export function firstCollisionOnJointSegment(
  config: RobotConfig, qFrom: readonly number[], qTo: readonly number[],
  obstacles: readonly CollisionObstacle[] | ((q: readonly number[]) => readonly CollisionObstacle[]),
  bodiesAt: (q: readonly number[]) => CollisionBody[] = (q) => collisionBodies(config, q),
  margin = COLLISION_MARGIN,
): { q: number[]; t: number; qFree: number[]; hits: CollisionHit[]; report: CollisionReport } | null {
  const staticObstacles = typeof obstacles === 'function' ? obstacles(qFrom) : obstacles;
  const template = bodiesAt(qFrom);
  const query = collisionQuery(config, template, staticObstacles, margin);
  const result = checkJointSegment(
    config, qFrom, qTo, (q) => bodiesAt(q).map(engineBody), environmentBodies(staticObstacles),
    { margin, extraAllowances: ignoreAllowances(template), allowEscapeFromStart: true, query },
  );
  if (result.free || !result.q || !result.report) return null;
  return { q: result.q, t: result.t!, qFree: result.qFree ?? [...qFrom], hits: toHits(result.report.contacts), report: result.report };
}
