/**
 * Up-front pick-and-place planning.
 *
 * A plan is produced only when every motion it contains has been proven collision-free against the
 * phase's collision world (GJK distances + conservative advancement, src/collision) with the gripper
 * opening and held payload that phase actually uses:
 *
 *   pre-grasp   joint move   current q → IK(pre-grasp TCP)          world: all objects, opening: current
 *   open        gripper      current → pre-open                      world: all objects
 *   approach    TCP line     pre-grasp → grasp (orientation held)    world: all objects, opening: pre-open
 *   grasp       gripper      pre-open → contact, fingers/pads may touch the target (ACM "touch")
 *   lift        TCP line     grasp → lift                            world: target removed, payload attached
 *   transport   joint move   lift → IK(pre-place TCP)                world: target removed, payload attached
 *   place       TCP line     pre-place → place                       world: target removed, payload attached
 *   release     gripper      contact → pre-open, fingers may touch the released object
 *   retreat     TCP line     place → retreat                         world: target at its destination
 *
 * The payload transform used for planning is the one the grasp will capture (inv(T_tcp(q_grasp))·T_obj);
 * execution re-captures it from the actual FK and re-plans the place chain if it differs.
 * Nothing here moves the simulation; plans are executed by ManipulationController.
 */
import { RobotConfig } from '../core/RobotConfig';
import { tableCenter } from '../core/RobotConfig';
import { CollisionBody, CollisionHit, CollisionObstacle, collides, collisionBodies, collisionQuery, firstCollisionOnJointSegment, getObstacles, toHits } from '../core/Collision';
import { ManipulationObject } from '../core/ManipulationObject';
import { manipulationObjectsOverlap } from '../core/ManipulationValidation';
import { ExtraAllowance } from '../collision/CollisionChecker';
import { AttachedPayload, housingEnvelope } from '../collision/RobotGeometry';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { solveIK } from '../kinematics/InverseKinematics';
import { Mat4, Vec3, invertRigid, mul4, poseToMatrix, rotationOf, rotationToRPY } from '../kinematics/Transformation';
import { createLinePath } from '../trajectory/CartesianPath';
import { CartesianPlanner } from '../trajectory/CartesianPlanner';
import { planMove } from '../trajectory/MotionProfile';
import { TimedJointPath } from '../trajectory/TimedJointPath';
import { GraspCandidate, GraspSettings, SupportSurface, analyzeGrasp, attachTransform, footprintHalfExtents } from './Grasp';

/**
 * Pose tolerances used for planned key poses and Cartesian samples. They are tighter than the
 * interactive defaults (1e-4 m, 1e-3 rad) so that planned contacts (pads on faces, payload on the
 * support) are reproduced far inside CONTACT_TOLERANCE (1e-4 m); the solver converges quadratically
 * near a solution, so the tighter values cost a few iterations only.
 */
export const PLAN_POSITION_TOLERANCE_M = 1e-6;
export const PLAN_ORIENTATION_TOLERANCE_RAD = 1e-5;
/** IK solutions tried per key pose (closest to the seed first). */
const MAX_SOLUTIONS_PER_POSE = 4;
/** Random IK restarts per key pose (besides current, centre-of-limits and home seeds); bounds one planning step. */
const IK_RANDOM_SEEDS = 8;
/** Place-side failures after which an alternative destination is dropped (see planWithCandidate). */
const MAX_PLACE_FAILURES_PER_DESTINATION = 2;

export type MotionPhase = 'pre-grasp' | 'approach' | 'lift' | 'transport' | 'place' | 'retreat';

export interface MotionStep { kind: 'motion'; phase: MotionPhase; path: TimedJointPath }
export interface GripperStep { kind: 'gripper'; phase: 'open' | 'grasp' | 'release'; fromPercent: number; toPercent: number }

export interface PickPlan {
  objectId: string;
  candidate: GraspCandidate;
  support: SupportSurface;
  /** World pose of the object at the destination (yaw preserved). */
  destinationPose: Mat4;
  /** Planned ^tcp T_object (from FK at the planned grasp configuration). */
  objectInTcp: Mat4;
  pick: Array<MotionStep | GripperStep>;
  place: Array<MotionStep | GripperStep>;
  /** Joint configurations at the key poses. */
  q: { preGrasp: number[]; grasp: number[]; lift: number[]; prePlace: number[]; place: number[]; retreat: number[] };
}

export interface PlanFailure {
  phase: 'validation' | 'feasibility' | MotionPhase | 'open' | 'grasp' | 'release';
  message: string;
  hits: CollisionHit[];
}

export type PlanResult = { ok: true; plan: PickPlan } | { ok: false; failure: PlanFailure };

/**
 * Planning runs as a generator that yields after every bounded unit of work (one IK solve, a few
 * Cartesian samples, one swept check), so the controller can spread it over animation frames.
 */
export type PlanSteps<T> = Generator<void, T, void>;

/** Runs a planning generator to completion (tests, scripts). */
export function runToCompletion<T>(steps: PlanSteps<T>): T {
  for (;;) { const next = steps.next(); if (next.done) return next.value; }
}

/* ------------------------------------------------------------------ destination */

/** Where an object of this footprint can rest at (x, y): the bin floor, the tabletop, or nowhere. */
export function supportAt(
  config: RobotConfig,
  object: Pick<ManipulationObject, 'shape' | 'size'>,
  xy: [number, number],
  yaw: number,
): { support: SupportSurface | null; message: string | null } {
  const { table, mount, bin } = config.environment;
  const [hx, hy] = footprintHalfExtents(object, yaw);
  const [x, y] = xy;
  const [bx, by, bz] = bin.position;
  const outer: [number, number, number, number] = [bx - bin.width / 2, bx + bin.width / 2, by - bin.depth / 2, by + bin.depth / 2];
  const inner: [number, number, number, number] = [outer[0] + bin.wallThickness, outer[1] - bin.wallThickness, outer[2] + bin.wallThickness, outer[3] - bin.wallThickness];
  const overlaps = (r: [number, number, number, number]) => x + hx > r[0] && x - hx < r[1] && y + hy > r[2] && y - hy < r[3];
  const inside = (r: [number, number, number, number]) => x - hx >= r[0] && x + hx <= r[1] && y - hy >= r[2] && y + hy <= r[3];
  if (overlaps(outer)) {
    if (inside(inner)) return { support: { name: BIN_SUPPORT_NAME, z: bz + bin.bottomThickness, bounds: inner }, message: null };
    return { support: null, message: 'The object footprint at the destination overlaps the collection bin walls.' };
  }
  const [cx, cy] = tableCenter(table, mount);
  const top: [number, number, number, number] = [cx - table.depth / 2, cx + table.depth / 2, cy - table.width / 2, cy + table.width / 2];
  if (!inside(top)) return { support: null, message: 'The object footprint at the destination is not fully on the tabletop.' };
  return { support: { name: 'table top', z: 0, bounds: top }, message: null };
}

/** Name of the bin-floor support returned by supportAt. */
export const BIN_SUPPORT_NAME = 'collection bin bottom';

/** Open-top bin interior in the robot frame: inner wall faces (x0, x1, y0, y1), floor top and rim height (m). */
export interface BinInterior { bounds: [number, number, number, number]; floorZ: number; rimZ: number }

export function binInterior(config: RobotConfig): BinInterior {
  const { bin } = config.environment;
  const [bx, by, bz] = bin.position;
  const t = bin.wallThickness;
  return {
    bounds: [bx - bin.width / 2 + t, bx + bin.width / 2 - t, by - bin.depth / 2 + t, by + bin.depth / 2 - t],
    floorZ: bz + bin.bottomThickness,
    rimZ: bz + bin.wallHeight,
  };
}

/** Axis-aligned extents of an upright object at its current pose (sphere: its bounding cube). */
function objectExtents(object: Pick<ManipulationObject, 'shape' | 'size' | 'position' | 'orientation'>) {
  const [hx, hy] = footprintHalfExtents(object, object.orientation.yaw);
  const [x, y, z] = object.position;
  const hz = object.size[2] / 2;
  return { x0: x - hx, x1: x + hx, y0: y - hy, y1: y + hy, z0: z - hz, z1: z + hz };
}

export interface BinContainment {
  inside: boolean;
  /** Smallest horizontal distance from the object's extents to an inner wall face (m); negative = through a wall. */
  wallClearanceM: number;
  /** Object bottom minus floor top (m): 0 = resting on the floor. */
  floorGapM: number;
  /** Rim height minus object top (m); negative = the object sticks out above the rim. */
  rimClearanceM: number;
  message: string;
}

/**
 * Checks the whole object volume against the bin interior: the axis-aligned extents must lie between the
 * inner wall faces, the bottom must rest on the floor within `floorToleranceM`, and the top must be at or
 * below the rim. Used on the object's actual pose after release, not on the commanded target.
 */
export function binContainment(
  config: RobotConfig,
  object: Pick<ManipulationObject, 'shape' | 'size' | 'position' | 'orientation'>,
  floorToleranceM: number,
): BinContainment {
  const { bounds: [x0, x1, y0, y1], floorZ, rimZ } = binInterior(config);
  const e = objectExtents(object);
  const wall = Math.min(e.x0 - x0, x1 - e.x1, e.y0 - y0, y1 - e.y1);
  const floorGap = e.z0 - floorZ;
  const rim = rimZ - e.z1;
  const problems: string[] = [];
  if (wall < 0) problems.push(`${(-wall * 1000).toFixed(2)} mm through a wall`);
  if (floorGap < -floorToleranceM) problems.push(`${(-floorGap * 1000).toFixed(2)} mm into the floor`);
  if (floorGap > floorToleranceM) problems.push(`${(floorGap * 1000).toFixed(2)} mm above the floor`);
  if (rim < 0) problems.push(`${(-rim * 1000).toFixed(2)} mm above the rim`);
  const mm = (v: number, digits = 1) => (Math.abs(v) < 0.5e-3 * 10 ** -digits ? 0 : v * 1000).toFixed(digits);
  return {
    inside: problems.length === 0, wallClearanceM: wall, floorGapM: floorGap, rimClearanceM: rim,
    message: problems.length
      ? `Object is not inside the collection bin: ${problems.join(', ')}.`
      : `Object entirely inside the collection bin: ${mm(wall)} mm from the nearest wall, on the floor (gap ${mm(floorGap, 3)} mm), top ${mm(rim)} mm below the rim.`,
  };
}

/**
 * Lowest wrist point above the TCP for a top-down tool: the J5 housing, whose axis is perpendicular to
 * the tool axis, reaches d_n − r_J5 above the TCP (70 mm for the default robot: 120 − 50 mm).
 */
export function wristClearanceAboveTcp(config: RobotConfig): number {
  const n = config.dh.length;
  return config.dh[n - 1].d - housingEnvelope(config, n - 2).radius;
}

/**
 * Pinch-depth limit for placing `object` on the bin floor: the deeper the fingers hold it, the lower
 * the wrist goes when the object reaches the floor. Keeping the J5 housing verticalClearance above the
 * rim means the wrist never enters the bin, so any free floor position is reachable without the wrist
 * touching a wall. The grasp stays a valid face/line/equator contact (Grasp.analyzeGrasp).
 */
export function binPinchLimit(
  config: RobotConfig, object: Pick<ManipulationObject, 'size'>, settings: GraspSettings,
): { maxDepthM: number; reason: string } {
  const { floorZ, rimZ } = binInterior(config);
  const lowestTcpZ = rimZ + settings.verticalClearanceM - wristClearanceAboveTcp(config);
  return {
    maxDepthM: floorZ + object.size[2] - lowestTcpZ,
    reason: `Keeping the wrist ${(settings.verticalClearanceM * 1000).toFixed(1)} mm above the bin rim`,
  };
}

/** Grid step used to search the bin floor for a free object position (m). */
const BIN_SEARCH_STEP_M = 0.005;

/**
 * Bin positions offered to the planner, and their minimum mutual spacing (m). The list has to span the
 * whole floor: the open gripper is wider than the object, so the positions nearest the walls cannot
 * be reached and are rejected by the planner.
 */
const BIN_CANDIDATE_COUNT = 80;
const BIN_CANDIDATE_SPACING_M = 0.02;

/**
 * Object-centre (x, y) positions inside the bin for `object`, best first: farthest from the objects
 * already in the bin, then farthest from the bin centre. Filling from the outside in keeps room for the
 * objects placed later (an object set down in the middle of an empty bin blocks the other two). The
 * planner uses the first position whose whole place chain is collision-free.
 */
export function binPlacementCandidates(
  config: RobotConfig, objects: readonly ManipulationObject[], object: ManipulationObject,
): { candidates: Array<{ xy: [number, number]; clearanceM: number }> } | { message: string } {
  const { bounds: [x0, x1, y0, y1], rimZ, floorZ } = binInterior(config);
  if (floorZ + object.size[2] > rimZ + 1e-12) return { message: `The ${object.id} is ${(object.size[2] * 1000).toFixed(1)} mm tall and would stick out above the ${((rimZ - floorZ) * 1000).toFixed(1)} mm deep bin.` };
  const [hx, hy] = footprintHalfExtents(object, object.orientation.yaw);
  const { bin } = config.environment;
  const [bx, by] = bin.position;
  const outer = [bx - bin.width / 2, bx + bin.width / 2, by - bin.depth / 2, by + bin.depth / 2];
  const others = objects.filter((o) => o.id !== object.id && !o.grasped).map(objectExtents)
    .filter((e) => e.x1 > outer[0] && e.x0 < outer[1] && e.y1 > outer[2] && e.y0 < outer[3]);
  const points: Array<{ xy: [number, number]; clearanceM: number; gapM: number; centre: number }> = [];
  const nx = Math.floor((x1 - x0 - 2 * hx) / BIN_SEARCH_STEP_M), ny = Math.floor((y1 - y0 - 2 * hy) / BIN_SEARCH_STEP_M);
  if (nx < 0 || ny < 0) return { message: `The ${object.id} footprint does not fit between the bin walls.` };
  const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  for (let i = -Math.floor(nx / 2); i <= Math.ceil(nx / 2); i++) {
    for (let j = -Math.floor(ny / 2); j <= Math.ceil(ny / 2); j++) {
      const x = cx + i * BIN_SEARCH_STEP_M, y = cy + j * BIN_SEARCH_STEP_M;
      let clearance = Math.min(x - hx - x0, x1 - x - hx, y - hy - y0, y1 - y - hy);
      if (clearance < 0) continue;
      let gap = Number.POSITIVE_INFINITY;
      for (const e of others) {
        const dx = Math.max(e.x0 - (x + hx), (x - hx) - e.x1, 0), dy = Math.max(e.y0 - (y + hy), (y - hy) - e.y1, 0);
        gap = Math.min(gap, Math.hypot(dx, dy));
      }
      clearance = Math.min(clearance, gap);
      if (clearance > 0) points.push({ xy: [x, y], clearanceM: clearance, gapM: gap, centre: Math.hypot(x - cx, y - cy) });
    }
  }
  // With an empty bin both gaps are infinite, so the distance from the centre decides.
  points.sort((a, b) => (a.gapM !== b.gapM && Math.abs(a.gapM - b.gapM) > 1e-9 ? b.gapM - a.gapM : b.centre - a.centre));
  const chosen: Array<{ xy: [number, number]; clearanceM: number }> = [];
  for (const p of points) {
    if (chosen.length >= BIN_CANDIDATE_COUNT) break;
    if (chosen.every((c) => Math.hypot(c.xy[0] - p.xy[0], c.xy[1] - p.xy[1]) >= BIN_CANDIDATE_SPACING_M)) chosen.push({ xy: p.xy, clearanceM: p.clearanceM });
  }
  if (!chosen.length) return { message: `No free space on the bin floor for the ${object.id}.` };
  return { candidates: chosen };
}

/* ------------------------------------------------------------------ helpers */

const rpyOf = (T: Mat4) => rotationToRPY(rotationOf(T));
const translated = (T: Mat4, dz: number): Mat4 => T.map((row, i) => row.map((v, j) => (i === 2 && j === 3 ? v + dz : v)));
const positionOf = (T: Mat4): Vec3 => [T[0][3], T[1][3], T[2][3]];

function ikSolutions(config: RobotConfig, target: Mat4, seed: readonly number[]): number[][] {
  const result = solveIK(config.dh, config.limits, { position: positionOf(target), rpy: rpyOf(target) }, seed, {
    mode: 'pose', positionTolerance: PLAN_POSITION_TOLERANCE_M, orientationTolerance: PLAN_ORIENTATION_TOLERANCE_RAD,
    extraSeeds: [config.homeAngles], randomSeeds: IK_RANDOM_SEEDS,
  });
  return result.solutions.filter((s) => s.converged).slice(0, MAX_SOLUTIONS_PER_POSE).map((s) => s.q);
}

export interface World { obstacles: CollisionObstacle[]; opening: number; payload: AttachedPayload | null }

const bodiesFor = (config: RobotConfig, world: World) =>
  (q: readonly number[]): CollisionBody[] => collisionBodies(config, q, world.opening, world.payload);

export function jointMove(config: RobotConfig, q0: readonly number[], q1: readonly number[], world: World): { path: TimedJointPath | null; hits: CollisionHit[]; message: string | null } {
  const staticHits = collides(bodiesFor(config, world)(q1), world.obstacles, undefined, config).hits;
  if (staticHits.length) return { path: null, hits: staticHits, message: `goal configuration collides (${describe(staticHits)})` };
  const swept = firstCollisionOnJointSegment(config, q0, q1, world.obstacles, bodiesFor(config, world));
  if (swept) return { path: null, hits: swept.hits, message: `joint move collides at ${(swept.t * 100).toFixed(1)} % (${describe(swept.hits)})` };
  const profile = planMove(q0, q1, config.dynamics, config.speedOverride);
  const duration = Math.max(profile.duration, 1e-3);
  return { path: new TimedJointPath([0, duration], [[...q0], [...q1]], [profile]), hits: [], message: null };
}

/** Straight TCP line from FK(q0) to FK(q0) shifted by dz, orientation held, collision-checked by the Cartesian planner. */
export function* verticalLine(config: RobotConfig, q0: readonly number[], dz: number, world: World): PlanSteps<{ path: TimedJointPath | null; end: number[] | null; hits: CollisionHit[]; message: string | null }> {
  const start = forwardKinematics(config.dh, q0).endEffector;
  const from = positionOf(start);
  const to: Vec3 = [from[0], from[1], from[2] + dz];
  const planner = new CartesianPlanner(config, createLinePath(from, to, { orientationMode: 'hold', startRotation: rotationOf(start) }), q0, {
    obstacles: world.obstacles, bodiesAt: bodiesFor(config, world),
    settings: { ...config.cartesian, positionTolerance: PLAN_POSITION_TOLERANCE_M, orientationTolerance: PLAN_ORIENTATION_TOLERANCE_RAD },
  });
  while (planner.step(4) === 'planning') yield;
  const path = planner.timedPath;
  if (planner.status !== 'ok' || !path) {
    return { path: null, end: null, hits: planner.collisionHits ?? [], message: planner.failureMessage ?? `Cartesian planning ${planner.status}` };
  }
  if (path.q[0].some((v, j) => Math.abs(v - q0[j]) > 1e-9)) {
    // The first sample re-solves the start pose; keep the executed path anchored at the real start.
    const times = [0, ...path.times.map((t) => t + 1e-3)];
    const qs = [[...q0], ...path.q];
    return { path: new TimedJointPath(times, qs), end: path.q[path.q.length - 1], hits: [], message: null };
  }
  return { path, end: path.q[path.q.length - 1], hits: [], message: null };
}

function describe(hits: readonly CollisionHit[]): string {
  const first = hits[0];
  return first ? `${first.component ?? `J${first.jointIndex}`} vs ${first.obstacle}` : 'collision';
}

/** Fingers and pads may touch `obstacleName` (the grasped object) up to CONTACT_TOLERANCE. */
export function fingerTouchAllowance(obstacleName: string): ExtraAllowance[] {
  return [{
    robot: (body) => body.kind === 'finger' || body.kind === 'pad',
    other: obstacleName, mode: 'touch',
    reason: 'Grasp contact: finger pads are closed onto (or opened from) the grasped object faces.',
  }];
}

function gripperStateClear(config: RobotConfig, q: readonly number[], world: World, extra: readonly ExtraAllowance[]): CollisionHit[] {
  const bodies = bodiesFor(config, world)(q);
  const query = collisionQuery(config, bodies, world.obstacles, undefined, extra);
  const report = query.report(bodies.map((b) => b.body!));
  return report.colliding ? toHits(report.contacts).map((hit) => ({ ...hit, predicted: true })) : [];
}

const objectObstacleName = (id: string) => `work object ${id}`;

/* ------------------------------------------------------------------ planning */

export interface PlanRequest {
  config: RobotConfig;
  objects: readonly ManipulationObject[];
  objectId: string;
  /** Desired object centre (x, y); z is set by the support surface found there. */
  destinationXY: [number, number];
  /** Further destinations tried, in order, when no place chain to destinationXY is collision-free. */
  alternativeDestinationsXY?: ReadonlyArray<[number, number]>;
  startQ: readonly number[];
  startOpening: number;
  settings: GraspSettings;
}

/** Validates the request and plans the complete pick-and-place, trying grasp candidates and IK branches. */
export function planPickAndPlace(request: PlanRequest): PlanResult {
  return runToCompletion(planPickAndPlaceSteps(request));
}

export function* planPickAndPlaceSteps(request: PlanRequest): PlanSteps<PlanResult> {
  const { config, objects, objectId, settings } = request;
  const object = objects.find((o) => o.id === objectId);
  const fail = (phase: PlanFailure['phase'], message: string, hits: CollisionHit[] = []): PlanResult => ({ ok: false, failure: { phase, message, hits } });
  if (!object) return fail('validation', `Object "${objectId}" does not exist.`);
  if (object.grasped) return fail('validation', `Object "${objectId}" is already held.`);

  const destination = destinationFor(request, object);
  if ('message' in destination) return fail('validation', destination.message);
  const destinations = [destination, ...(request.alternativeDestinationsXY ?? [])
    .map((xy) => destinationFor({ ...request, destinationXY: xy }, object))
    .filter((d): d is { support: SupportSurface; pose: Mat4 } => !('message' in d))];

  const analysis = analyzeGrasp(object, config, settings,
    destination.support.name === BIN_SUPPORT_NAME ? binPinchLimit(config, object, settings) : undefined);
  if (!analysis.feasible) return fail('feasibility', analysis.issues.map((i) => i.message).join(' '));

  let lastFailure: PlanFailure | null = null;
  // Place-side failures per alternative destination (index → count), shared across grasp candidates.
  const placeFailures = new Map<number, number>();
  for (const candidate of analysis.candidates) {
    const result = yield* planWithCandidate(request, object, candidate, destinations, placeFailures);
    if (result.ok) return result;
    lastFailure = result.failure;
  }
  return { ok: false, failure: lastFailure ?? { phase: 'feasibility', message: 'No grasp candidate.', hits: [] } };
}

/** Support surface and object pose for a destination (x, y), or the reason it is invalid. */
export function resolveDestination(
  config: RobotConfig, objects: readonly ManipulationObject[], object: ManipulationObject, destinationXY: [number, number],
): { support: SupportSurface; pose: Mat4 } | { message: string } {
  return destinationFor({ config, objects, destinationXY }, object);
}

function destinationFor(request: Pick<PlanRequest, 'config' | 'objects' | 'destinationXY'>, object: ManipulationObject): { support: SupportSurface; pose: Mat4 } | { message: string } {
  const { config, objects, destinationXY } = request;
  if (!destinationXY.every(Number.isFinite)) return { message: 'Destination must be finite.' };
  const yaw = object.orientation.yaw;
  const found = supportAt(config, object, destinationXY, yaw);
  if (!found.support) return { message: found.message! };
  const z = found.support.z + object.size[2] / 2;
  const placed: ManipulationObject = { ...object, position: [destinationXY[0], destinationXY[1], z], grasped: false };
  const blocking = objects.find((other) => other.id !== object.id && manipulationObjectsOverlap(placed, other));
  if (blocking) return { message: `The destination footprint overlaps object "${blocking.id}".` };
  return { support: found.support, pose: poseToMatrix(placed.position, { roll: 0, pitch: 0, yaw }) };
}

function* planWithCandidate(
  request: PlanRequest, object: ManipulationObject, candidate: GraspCandidate,
  destinations: ReadonlyArray<{ support: SupportSurface; pose: Mat4 }>,
  placeFailures: Map<number, number>,
): PlanSteps<PlanResult> {
  const { config, objects, startQ, startOpening } = request;
  const fail = (phase: PlanFailure['phase'], message: string, hits: CollisionHit[] = []): PlanResult => ({ ok: false, failure: { phase, message, hits } });
  const pickWorld = getObstacles(config, [...objects]);
  const heldWorld = getObstacles(config, [...objects], object.id, null);

  yield;
  const preGraspQs = ikSolutions(config, candidate.preGraspTcp, startQ);
  yield;
  if (!preGraspQs.length) return fail('pre-grasp', 'No IK solution for the pre-grasp pose.');
  let failure: PlanFailure | null = null;
  for (const qPre of preGraspQs) {
    yield;
    const toPre = jointMove(config, startQ, qPre, { obstacles: pickWorld, opening: startOpening, payload: null });
    if (!toPre.path) { failure = { phase: 'pre-grasp', message: `Pre-grasp: ${toPre.message}.`, hits: toPre.hits }; continue; }
    // Open at the pre-grasp pose: checked statically at the larger of the two openings' sweep end.
    const openHits = gripperStateClear(config, qPre, { obstacles: pickWorld, opening: candidate.preOpenPercent, payload: null }, []);
    if (openHits.length) { failure = { phase: 'open', message: `Opening at pre-grasp collides (${describe(openHits)}).`, hits: openHits }; continue; }
    const approach = yield* verticalLine(config, qPre, -(candidate.preGraspTcp[2][3] - candidate.graspTcp[2][3]), { obstacles: pickWorld, opening: candidate.preOpenPercent, payload: null });
    if (!approach.path || !approach.end) { failure = { phase: 'approach', message: `Approach: ${approach.message}`, hits: approach.hits }; continue; }
    const qGrasp = approach.end;
    const touch = fingerTouchAllowance(objectObstacleName(object.id));
    const graspHits = gripperStateClear(config, qGrasp, { obstacles: pickWorld, opening: candidate.contactPercent, payload: null }, touch);
    if (graspHits.length) { failure = { phase: 'grasp', message: `Closed gripper collides (${describe(graspHits)}).`, hits: graspHits }; continue; }
    const tcpAtGrasp = forwardKinematics(config.dh, qGrasp).endEffector;
    const objectInTcp = attachTransform(tcpAtGrasp, poseToMatrix([...object.position], object.orientation));
    const payload: AttachedPayload = { objectId: object.id, objectInTcp, shape: object.shape, size: object.size };
    const lift = yield* verticalLine(config, qGrasp, request.settings.liftHeightM, { obstacles: heldWorld, opening: candidate.contactPercent, payload });
    if (!lift.path || !lift.end) { failure = { phase: 'lift', message: `Lift: ${lift.message}`, hits: lift.hits }; continue; }

    let place: PlaceChain | null = null, chosen = destinations[0];
    for (const [index, destination] of destinations.entries()) {
      // With alternatives, a destination whose descent, release or retreat failed twice is not retried:
      // those phases depend on the destination, and each failed attempt plans a full descent.
      if (destinations.length > 1 && (placeFailures.get(index) ?? 0) >= MAX_PLACE_FAILURES_PER_DESTINATION) continue;
      // Cheap screen first: can the open gripper stand at this spot without touching a wall or an object?
      if (destinations.length > 1 && !(yield* releasePoseClear(request, object, candidate, destination.pose, objectInTcp, lift.end))) continue;
      const chain = yield* planPlaceChain(request, object, candidate, destination.support, destination.pose, objectInTcp, lift.end);
      if (chain.ok) { place = chain; chosen = destination; break; }
      failure = chain.failure;
      if (chain.failure.phase !== 'transport') placeFailures.set(index, (placeFailures.get(index) ?? 0) + 1);
    }
    if (!place) {
      failure ??= { phase: 'place', message: 'Every destination was ruled out by earlier place failures.', hits: [] };
      continue;
    }
    const { support, pose: destinationPose } = chosen;
    return {
      ok: true,
      plan: {
        objectId: object.id, candidate, support, destinationPose, objectInTcp,
        pick: [
          { kind: 'motion', phase: 'pre-grasp', path: toPre.path },
          { kind: 'gripper', phase: 'open', fromPercent: startOpening, toPercent: candidate.preOpenPercent },
          { kind: 'motion', phase: 'approach', path: approach.path },
          { kind: 'gripper', phase: 'grasp', fromPercent: candidate.preOpenPercent, toPercent: candidate.contactPercent },
          { kind: 'motion', phase: 'lift', path: lift.path },
        ],
        place: place.steps,
        q: { preGrasp: qPre, grasp: qGrasp, lift: lift.end, ...place.q },
      },
    };
  }
  return { ok: false, failure: failure! };
}

/** Whether some IK solution of the set-down pose leaves the opened gripper clear of the whole world. */
function* releasePoseClear(
  request: Pick<PlanRequest, 'config' | 'objects'>,
  object: ManipulationObject,
  candidate: Pick<GraspCandidate, 'preOpenPercent'>,
  destinationPose: Mat4,
  objectInTcp: Mat4,
  seedQ: readonly number[],
): PlanSteps<boolean> {
  const { config, objects } = request;
  const placed: ManipulationObject = {
    ...object, grasped: false,
    position: [destinationPose[0][3], destinationPose[1][3], destinationPose[2][3]],
    orientation: rpyOf(destinationPose),
  };
  const world: World = { obstacles: getObstacles(config, objects.map((o) => (o.id === object.id ? placed : o))), opening: candidate.preOpenPercent, payload: null };
  yield;
  return ikSolutions(config, mul4(destinationPose, invertRigid(objectInTcp)), seedQ)
    .some((q) => gripperStateClear(config, q, world, []).length === 0);
}

export interface PlaceChain {
  ok: true;
  steps: Array<MotionStep | GripperStep>;
  q: { prePlace: number[]; place: number[]; retreat: number[] };
}

/** Transport → place → release → retreat from `startQ` while holding with `objectInTcp`. */
export function* planPlaceChain(
  request: Pick<PlanRequest, 'config' | 'objects' | 'settings'>,
  object: ManipulationObject,
  candidate: Pick<GraspCandidate, 'preOpenPercent' | 'contactPercent'>,
  support: SupportSurface,
  destinationPose: Mat4,
  objectInTcp: Mat4,
  startQ: readonly number[],
): PlanSteps<PlaceChain | { ok: false; failure: PlanFailure }> {
  const { config, objects, settings } = request;
  const heldWorld = getObstacles(config, [...objects], object.id, null);
  const placedObject: ManipulationObject = {
    ...object, grasped: false,
    position: [destinationPose[0][3], destinationPose[1][3], destinationPose[2][3]],
    orientation: rpyOf(destinationPose),
  };
  const placedWorld = getObstacles(config, objects.map((o) => (o.id === object.id ? placedObject : o)));
  const payload: AttachedPayload = { objectId: object.id, objectInTcp, shape: object.shape, size: object.size };
  const placeTcp = mul4(destinationPose, invertRigid(objectInTcp));
  // Open-top bin: the pre-place pose holds the payload bottom liftHeight above the rim (not above the
  // floor), so the joint-space transport arrives above the walls and only the vertical line descends into the bin.
  const rimRise = support.name === BIN_SUPPORT_NAME ? Math.max(0, binInterior(config).rimZ - support.z) : 0;
  const prePlaceTcp = translated(placeTcp, settings.liftHeightM + rimRise);
  const held: World = { obstacles: heldWorld, opening: candidate.contactPercent, payload };
  let failure: PlanFailure = { phase: 'transport', message: 'No IK solution for the pre-place pose.', hits: [] };
  yield;
  for (const qPrePlace of ikSolutions(config, prePlaceTcp, startQ)) {
    yield;
    const transport = jointMove(config, startQ, qPrePlace, held);
    if (!transport.path) { failure = { phase: 'transport', message: `Transport: ${transport.message}.`, hits: transport.hits }; continue; }
    const descend = yield* verticalLine(config, qPrePlace, placeTcp[2][3] - forwardKinematics(config.dh, qPrePlace).endEffector[2][3], held);
    if (!descend.path || !descend.end) { failure = { phase: 'place', message: `Place: ${descend.message}`, hits: descend.hits }; continue; }
    const qPlace = descend.end;
    const releaseHits = gripperStateClear(config, qPlace, { obstacles: placedWorld, opening: candidate.preOpenPercent, payload: null }, []);
    if (releaseHits.length) { failure = { phase: 'release', message: `Opened gripper collides after release (${describe(releaseHits)}).`, hits: releaseHits }; continue; }
    const retreat = yield* verticalLine(config, qPlace, settings.retreatHeightM, { obstacles: placedWorld, opening: candidate.preOpenPercent, payload: null });
    if (!retreat.path || !retreat.end) { failure = { phase: 'retreat', message: `Retreat: ${retreat.message}`, hits: retreat.hits }; continue; }
    return {
      ok: true,
      steps: [
        { kind: 'motion', phase: 'transport', path: transport.path },
        { kind: 'motion', phase: 'place', path: descend.path },
        { kind: 'gripper', phase: 'release', fromPercent: candidate.contactPercent, toPercent: candidate.preOpenPercent },
        { kind: 'motion', phase: 'retreat', path: retreat.path },
      ],
      q: { prePlace: qPrePlace, place: qPlace, retreat: retreat.end },
    };
  }
  return { ok: false, failure };
}
