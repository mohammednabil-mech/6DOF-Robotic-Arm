import { RobotConfig, tableCenter } from './RobotConfig';
import { FKResult, forwardKinematics } from '../kinematics/ForwardKinematics';
import { Vec3, add3, column, position, scale3 } from '../kinematics/Transformation';

export interface CollisionBody {
  jointIndex: number;
  start: Vec3;
  end: Vec3;
  radius: number;
}

export interface AabbObstacle {
  type: 'aabb';
  name: string;
  min: Vec3;
  max: Vec3;
}

export interface PlaneObstacle {
  type: 'plane';
  name: string;
  z: number;
}

export type CollisionObstacle = AabbObstacle | PlaneObstacle;
export interface CollisionHit { jointIndex: number; obstacle: string }
export interface CollisionResult { colliding: boolean; hits: CollisionHit[]; minClearance: number }
export const COLLISION_MARGIN = 0.001;

const pointAt = (fk: FKResult, frame: number): Vec3 => position(fk.frames[frame]);
const addBody = (bodies: CollisionBody[], jointIndex: number, start: Vec3, end: Vec3, radius: number): void => {
  if (Math.hypot(end[0] - start[0], end[1] - start[1], end[2] - start[2]) > 1e-9) {
    bodies.push({ jointIndex, start, end, radius });
  }
};

/** Builds capsule approximations of the moving links; the static base/turret is intentionally omitted. */
export function collisionBodies(config: RobotConfig, q: readonly number[]): CollisionBody[] {
  const fk = forwardKinematics(config.dh, q);
  const bodies: CollisionBody[] = [];

  config.dh.forEach((row, i) => {
    const jointIndex = i + 1;
    const origin = pointAt(fk, i);
    const zAxis = column(fk.frames[i], 2);

    if (i > 0) {
      const half = config.visual.jointLength[i] / 2;
      addBody(bodies, jointIndex,
        add3(origin, scale3(zAxis, -half)),
        add3(origin, scale3(zAxis, half)),
        config.visual.jointRadius[i]);
    }

    // The last link stops where the gripper begins, as in the 3D model; the gripper has its own capsule below.
    const d = i === config.dh.length - 1 ? Math.max(0, row.d - config.visual.gripperCollisionLength) : row.d;
    const dEnd = add3(origin, scale3(zAxis, d));
    const dStart = i === 0
      ? [0, 0, config.visual.baseHeight + config.visual.linkRadius[i]] as Vec3
      : origin;
    addBody(bodies, jointIndex, dStart, dEnd, config.visual.linkRadius[i]);

    const frameEnd = pointAt(fk, i + 1);
    if (i < config.dh.length - 1) addBody(bodies, jointIndex, dEnd, frameEnd, config.visual.linkRadius[i]);
  });

  const tcp = pointAt(fk, config.dh.length);
  const toolAxis = column(fk.frames[config.dh.length], 2);
  // The capsule's rounded end stops at the TCP (not one radius beyond it), so the fingertips can reach objects
  // resting on the table.
  const { gripperCollisionLength: length, gripperCollisionRadius: radius } = config.visual;
  addBody(bodies, config.dh.length,
    add3(tcp, scale3(toolAxis, -Math.max(length, radius + 0.01))),
    add3(tcp, scale3(toolAxis, -radius)),
    radius);
  return bodies;
}

/** Axis-aligned collision boxes for the configured workbench, work objects and floor plane. */
export function getObstacles(config: RobotConfig): CollisionObstacle[] {
  const { table, mount } = config.environment;
  const [cx, cy] = tableCenter(table, mount);
  const xmin = cx - table.depth / 2, xmax = cx + table.depth / 2;
  const ymin = cy - table.width / 2, ymax = cy + table.width / 2;
  const obstacles: CollisionObstacle[] = [{
    type: 'aabb', name: 'table top',
    min: [xmin, ymin, -table.topThickness], max: [xmax, ymax, 0],
  }];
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
  for (const object of config.environment.objects) {
    const [sx, sy, sz] = object.size;
    obstacles.push({
      type: 'aabb',
      name: `work object ${object.id}`,
      min: [object.position[0] - sx / 2, object.position[1] - sy / 2, object.position[2] - sz / 2],
      max: [object.position[0] + sx / 2, object.position[1] + sy / 2, object.position[2] + sz / 2],
    });
  }
  obstacles.push({ type: 'plane', name: 'floor', z: -table.height });
  return obstacles;
}

/** Backwards-compatible name; all obstacle sources are handled by getObstacles. */
export const collisionObstacles = getObstacles;

function pointAabbDistance(p: Vec3, box: AabbObstacle): number {
  const dx = Math.max(box.min[0] - p[0], 0, p[0] - box.max[0]);
  const dy = Math.max(box.min[1] - p[1], 0, p[1] - box.max[1]);
  const dz = Math.max(box.min[2] - p[2], 0, p[2] - box.max[2]);
  return Math.hypot(dx, dy, dz);
}

/** Tests sampled capsule axes against table AABBs and the floor; this is approximate and has no self-collision. */
export function collides(bodies: readonly CollisionBody[], obstacles: readonly CollisionObstacle[], margin = COLLISION_MARGIN): CollisionResult {
  let minClearance = Number.POSITIVE_INFINITY;
  const hits: CollisionHit[] = [];
  const seen = new Set<string>();
  for (const body of bodies) {
    const length = Math.hypot(
      body.end[0] - body.start[0],
      body.end[1] - body.start[1],
      body.end[2] - body.start[2],
    );
    const intervals = Math.max(1, Math.ceil(length / Math.max(body.radius, 1e-4)));
    for (const obstacle of obstacles) {
      for (let i = 0; i <= intervals; i++) {
        const t = i / intervals;
        const p: Vec3 = [
          body.start[0] + (body.end[0] - body.start[0]) * t,
          body.start[1] + (body.end[1] - body.start[1]) * t,
          body.start[2] + (body.end[2] - body.start[2]) * t,
        ];
        const clearance = (obstacle.type === 'aabb' ? pointAabbDistance(p, obstacle) : p[2] - obstacle.z) - body.radius;
        minClearance = Math.min(minClearance, clearance);
        if (clearance <= margin) {
          const key = `${body.jointIndex}:${obstacle.name}`;
          if (!seen.has(key)) {
            hits.push({ jointIndex: body.jointIndex, obstacle: obstacle.name });
            seen.add(key);
          }
        }
      }
    }
  }
  return { colliding: hits.length > 0, hits, minClearance };
}

/** Bisects a joint-space segment and returns its last free point (at least 12 iterations). */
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
