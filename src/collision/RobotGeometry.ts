import type { RobotConfig } from '../core/RobotConfig';
import type { DHRow } from '../kinematics/DHParameters';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { Mat4, column, mul4, position } from '../kinematics/Transformation';
import { VISUAL_SETTINGS } from '../visualization/VisualSettings';
import { BoxShape, ConvexShape, Vec3, add, boundingSphere, length, scale, sub } from './ConvexShapes';

/**
 * Collision geometry of the robot, built to enclose the rendered model (RobotModel.ts) rather than
 * approximate it with capsules. Every rendered part is covered by exactly one convex primitive:
 *
 *  - joint housing i (lathe body plus motor cap, flanges, gland, seam, wrist/shoulder sphere):
 *    one finite cylinder about z_i whose radius and axial range enclose all those parts
 *    (see housingEnvelope); the excess over the bare lathe body is reported in `housingEnvelope`.
 *  - d- and a-links: truncated cones (CylinderGeometry r → linkTaperEndRatio·r) plus the rendered
 *    end-cap sphere.
 *  - base pedestal + flange torus: one cylinder.
 *  - gripper palm, fingers and pads: the rendered oriented boxes.
 * The visual TCP marker sphere is not physical and is omitted.
 *
 * Link numbering follows the DH chain: link k moves with joints 1..k. Bodies that are rotationally
 * symmetric about z_i (housing i, d-link i) occupy a volume that does not depend on joint i+1, so
 * they belong to link i. The a-link of DH row i belongs to link i+1, the gripper to link n, and an
 * attached payload to the virtual link n+1, rigidly fixed to link n.
 *
 * Radii and lengths come from the project's visual configuration (RobotConfig.visual and
 * VISUAL_SETTINGS). They describe the simulator model, not manufacturer CAD data.
 */
export type RobotBodyKind = 'base' | 'housing' | 'link' | 'link-cap' | 'palm' | 'finger' | 'pad' | 'payload';

export interface RobotBody {
  /** Stable component name used in reports and the allowed-collision matrix. */
  component: string;
  kind: RobotBodyKind;
  /** Link index (0 = static base, n = gripper, n + 1 = attached payload). */
  link: number;
  /** 1-based joint whose output carries this body (legacy reporting key; 1 for the static base). */
  jointIndex: number;
  /** Frame index f such that the body is rigid in frame f (used for motion bounds). */
  refFrame: number;
  shape: ConvexShape;
  /** Present on the payload: the object id. */
  objectId?: string;
}

/** Held object described in the TCP frame, so its world pose follows FK exactly. */
export interface AttachedPayload {
  objectId: string;
  /** Object pose relative to the TCP: T_tcp_obj = inv(T_tcp) · T_obj at the moment of grasp. */
  objectInTcp: Mat4;
  shape: 'box' | 'cylinder' | 'sphere';
  /** Full dimensions [x, y, z] in metres (cylinder: diameter, diameter, height). */
  size: readonly [number, number, number];
}

export interface HousingEnvelope { radius: number; zMin: number; zMax: number; bareHalfLength: number }

/** Axial range (frame-i local z) and radius enclosing every rendered part of joint housing i. */
export function housingEnvelope(config: RobotConfig, i: number): HousingEnvelope {
  const R = config.visual.jointRadius[i];
  const L = config.visual.jointLength[i];
  const V = VISUAL_SETTINGS;
  const centerZ = i === 0 ? L / 2 : 0;
  const ranges: Array<[number, number, number]> = []; // [zMin, zMax, radial reach]
  ranges.push([centerZ - L / 2, centerZ + L / 2, R]);
  const motorZ = centerZ + L * V.jointMotorAxialRatio, motorR = R * V.jointMotorRadiusRatio;
  ranges.push([motorZ - motorR, motorZ + motorR, R * V.jointMotorCenterRatio + motorR]);
  const tube = R * V.jointFlangeTubeRatio;
  const flangeOffset = Math.max(0, L / 2 - tube);
  for (const z of i === 0 ? [0, L] : [-flangeOffset, flangeOffset]) {
    ranges.push([z - tube, z + tube, R * V.jointFlangeRadiusRatio]);
    const boltHalf = (L * V.jointBoltHeightRatio) / 2;
    ranges.push([z - boltHalf, z + boltHalf, R * (V.jointBoltCircleRatio + V.jointBoltRadiusRatio)]);
  }
  const glandZ = centerZ - L * V.jointConnectorAxialRatio, glandR = R * V.jointConnectorRadiusRatio;
  ranges.push([glandZ - glandR, glandZ + glandR, R * V.jointConnectorCenterRatio + (R * V.jointConnectorLengthRatio) / 2]);
  const seamZ = centerZ + L * V.jointSeamAxialRatio, seamTube = R * V.jointSeamTubeRatio;
  ranges.push([seamZ - seamTube, seamZ + seamTube, R * V.jointSeamRadiusRatio + seamTube]);
  if (i === 1 || i === 2) {
    const s = R * V.shoulderBulgeRadiusRatio;
    ranges.push([-s, s, s]);
  } else if (i >= 3) {
    const s = R * V.wristHousingRadiusRatio;
    ranges.push([-s, s, s]);
  }
  return {
    radius: Math.max(...ranges.map((r) => r[2])),
    zMin: Math.min(...ranges.map((r) => r[0])),
    zMax: Math.max(...ranges.map((r) => r[1])),
    bareHalfLength: L / 2,
  };
}

/** Base pedestal plus its flange torus and bolts, as one cylinder about the base z axis. */
export function baseEnvelope(config: RobotConfig): { radius: number; zMin: number; zMax: number } {
  const V = VISUAL_SETTINGS;
  const r = config.visual.baseRadius, h = config.visual.baseHeight;
  const tube = r * V.jointFlangeTubeRatio;
  const flangeZ = h * V.baseFlangeAxialRatio;
  const boltZ = h * V.baseBoltAxialRatio;
  return {
    radius: Math.max(r, r * V.basePedestalTopRadiusRatio + tube, r * (V.baseBoltCircleRatio + V.baseBoltRadiusRatio)),
    zMin: Math.min(0, flangeZ - tube, boltZ - V.baseBoltHeight / 2),
    zMax: Math.max(h, flangeZ + tube, boltZ + V.baseBoltHeight / 2),
  };
}

const transformPoint = (T: Mat4, p: Vec3): Vec3 => [
  T[0][0] * p[0] + T[0][1] * p[1] + T[0][2] * p[2] + T[0][3],
  T[1][0] * p[0] + T[1][1] * p[1] + T[1][2] * p[2] + T[1][3],
  T[2][0] * p[0] + T[2][1] * p[1] + T[2][2] * p[2] + T[2][3],
];
const rotateVector = (T: Mat4, v: Vec3): Vec3 => [
  T[0][0] * v[0] + T[0][1] * v[1] + T[0][2] * v[2],
  T[1][0] * v[0] + T[1][1] * v[1] + T[1][2] * v[2],
  T[2][0] * v[0] + T[2][1] * v[1] + T[2][2] * v[2],
];
const axesOf = (T: Mat4): [Vec3, Vec3, Vec3] => [column(T, 0) as Vec3, column(T, 1) as Vec3, column(T, 2) as Vec3];

function cylinderAlong(origin: Vec3, axis: Vec3, zMin: number, zMax: number, radius: number): ConvexShape {
  return {
    kind: 'cylinder', center: add(origin, scale(axis, (zMin + zMax) / 2)), axis, radius, halfHeight: (zMax - zMin) / 2,
  };
}

/**
 * Root trim for an a-link that leaves a joint housing perpendicular to its axis.
 * A cone point at distance t along the link and radial offset ≤ r lies within √(t² + r²) of the
 * housing axis and within r of the housing mid-plane, so the first t0 = √(R² − r²) of the link is
 * inside the rendered housing whenever |d| + r ≤ L/2. Removing that piece leaves the union of
 * robot volume unchanged; it only stops the hidden root from being reported as a separate part.
 */
export function aLinkRootTrim(config: RobotConfig, row: number): number {
  const r = config.visual.linkRadius[row];
  const R = config.visual.jointRadius[row];
  const halfL = config.visual.jointLength[row] / 2;
  const d = config.dh[row].d;
  // Housing 0 spans z ∈ [0, L] rather than ±L/2; the test below handles both via the center.
  const centerZ = row === 0 ? halfL : 0;
  if (R <= r || Math.abs(d - centerZ) + r > halfL) return 0;
  return Math.min(Math.sqrt(R * R - r * r), Math.abs(config.dh[row].a));
}

/** Number of moving links for this DH chain (gripper link index). */
export const gripperLink = (config: RobotConfig): number => config.dh.length;

/** World pose of the gripper/dNode frame of the last row (o_{n-1} + d_n z_{n-1}, rotated by θ_n). */
function gripperFrame(dh: readonly DHRow[], framePrev: Mat4, qLast: number): Mat4 {
  const row = dh[dh.length - 1];
  const theta = qLast + row.thetaOffset;
  const c = Math.cos(theta), s = Math.sin(theta);
  const local: Mat4 = [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, row.d], [0, 0, 0, 1]];
  return mul4(framePrev, local);
}

/** World TCP frame (the FK end-effector frame). */
export function tcpFrame(config: RobotConfig, q: readonly number[]): Mat4 {
  return forwardKinematics(config.dh, q).endEffector;
}

function payloadShape(payload: AttachedPayload, tcp: Mat4): ConvexShape {
  const T = mul4(tcp, payload.objectInTcp);
  const center = position(T) as Vec3;
  const [sx, sy, sz] = payload.size;
  if (payload.shape === 'sphere') return { kind: 'sphere', center, radius: sx / 2 };
  if (payload.shape === 'cylinder') {
    return { kind: 'cylinder', center, axis: column(T, 2) as Vec3, radius: sx / 2, halfHeight: sz / 2 };
  }
  return { kind: 'box', center, axes: axesOf(T), half: [sx / 2, sy / 2, sz / 2] } as BoxShape;
}

/**
 * Robot collision bodies at joint vector q.
 * @param gripperOpeningPercent finger opening 0–100 % (jaw gap = 2·travel·opening).
 * @param payload held object, carried as a robot body (virtual link n + 1).
 */
export function robotBodies(
  config: RobotConfig,
  q: readonly number[],
  gripperOpeningPercent = 70,
  payload: AttachedPayload | null = null,
): RobotBody[] {
  const fk = forwardKinematics(config.dh, q);
  const n = config.dh.length;
  const visual = config.visual;
  const taper = VISUAL_SETTINGS.linkTaperEndRatio;
  const bodies: RobotBody[] = [];

  const base = baseEnvelope(config);
  bodies.push({
    component: 'base', kind: 'base', link: 0, jointIndex: 1, refFrame: 0,
    shape: cylinderAlong([0, 0, 0], [0, 0, 1], base.zMin, base.zMax, base.radius),
  });

  config.dh.forEach((row, i) => {
    const frame = fk.frames[i];
    const origin = position(frame) as Vec3;
    const z = column(frame, 2) as Vec3;
    const jointIndex = i + 1;

    const housing = housingEnvelope(config, i);
    bodies.push({
      component: i === 0 ? 'J1 turret' : `J${jointIndex} housing`, kind: 'housing', link: i, jointIndex, refFrame: i,
      shape: cylinderAlong(origin, z, housing.zMin, housing.zMax, housing.radius),
    });

    const r = visual.linkRadius[i];
    const isLast = i === n - 1;
    const dEnd = isLast ? Math.max(0, row.d - visual.gripperCollisionLength) : row.d;
    const dStart = i === 0 ? visual.baseHeight + r : 0;
    if (Math.abs(dEnd - dStart) > 1e-6) {
      const a = add(origin, scale(z, dStart)), b = add(origin, scale(z, dEnd));
      bodies.push({ component: `J${jointIndex} d-link`, kind: 'link', link: i, jointIndex, refFrame: i,
        shape: { kind: 'frustum', a, b, radiusA: r, radiusB: r * taper } });
      bodies.push({ component: `J${jointIndex} d-link end cap`, kind: 'link-cap', link: i, jointIndex, refFrame: i,
        shape: { kind: 'sphere', center: b, radius: r * taper } });
    }

    if (Math.abs(row.a) > 1e-6) {
      const start = add(origin, scale(z, row.d));
      const end = position(fk.frames[i + 1]) as Vec3;
      const direction = sub(end, start);
      const span = length(direction);
      const trim = aLinkRootTrim(config, i);
      const rootRadius = r + (r * taper - r) * (trim / span);
      bodies.push({ component: `J${jointIndex} a-link`, kind: 'link', link: i + 1, jointIndex, refFrame: i + 1,
        shape: { kind: 'frustum', a: add(start, scale(direction, trim / span)), b: end, radiusA: rootRadius, radiusB: r * taper } });
      bodies.push({ component: `J${jointIndex} a-link end cap`, kind: 'link-cap', link: i + 1, jointIndex, refFrame: i + 1,
        shape: { kind: 'sphere', center: end, radius: r * taper } });
    }
  });

  // Gripper, as built by RobotModel.addGripper on the last row's dNode.
  const G = gripperFrame(config.dh, fk.frames[n - 1], q[n - 1]);
  const gAxes = axesOf(G);
  const box = (center: Vec3, half: Vec3): ConvexShape => ({ kind: 'box', center: transformPoint(G, center), axes: gAxes, half });
  const fingerLength = Math.min(visual.gripperFingerLength, visual.gripperCollisionLength);
  const fingerThickness = visual.gripperFingerWidth / 2;
  const padThickness = Math.min(visual.gripperPadThickness, fingerThickness);
  const opening = Math.max(0, Math.min(100, gripperOpeningPercent)) / 100;
  const fingerOffset = fingerThickness / 2 + opening * visual.gripperFingerMaxTravel;
  const palmDepth = visual.gripperCollisionLength * VISUAL_SETTINGS.gripperPalmDepthRatio;
  bodies.push({ component: 'gripper palm', kind: 'palm', link: n, jointIndex: n, refFrame: n, shape: box(
    [0, 0, -visual.gripperCollisionLength * VISUAL_SETTINGS.gripperPalmAxialRatio],
    [palmDepth / 2, visual.gripperCollisionRadius * VISUAL_SETTINGS.gripperPalmWidthRatio,
      (palmDepth * VISUAL_SETTINGS.gripperPalmHeightRatio) / 2],
  ) });
  for (const side of [-1, 1]) {
    const name = side < 0 ? 'left' : 'right';
    bodies.push({ component: `gripper ${name} finger`, kind: 'finger', link: n, jointIndex: n, refFrame: n, shape: box(
      [0, side * fingerOffset, -fingerLength / 2],
      [visual.gripperFingerWidth / 2, fingerThickness / 2, fingerLength / 2],
    ) });
    bodies.push({ component: `gripper ${name} pad`, kind: 'pad', link: n, jointIndex: n, refFrame: n, shape: box(
      [0, side * (fingerOffset + fingerThickness / 2 - padThickness / 2),
        -fingerLength / 2 - fingerLength * VISUAL_SETTINGS.gripperPadAxialOffsetRatio],
      [(visual.gripperFingerWidth * VISUAL_SETTINGS.gripperPadWidthRatio) / 2, padThickness / 2,
        (fingerLength * VISUAL_SETTINGS.gripperFingerPadInsetRatio) / 2],
    ) });
  }

  if (payload) {
    bodies.push({
      component: `payload ${payload.objectId}`, kind: 'payload', link: n + 1, jointIndex: n, refFrame: n,
      objectId: payload.objectId, shape: payloadShape(payload, fk.endEffector),
    });
  }
  return bodies;
}

/** Distance between consecutive frame origins o_{m} and o_{m+1}: |translation of A_{m+1}| = hypot(a, d). */
export function rowLengths(config: RobotConfig): number[] {
  return config.dh.map((row) => Math.hypot(row.a, row.d));
}

/**
 * Upper bound on the distance from joint axis j (1-based, through o_{j-1}) to any point of the body,
 * valid at every configuration: Σ_{m=j}^{f} hypot(a_m, d_m) + max_{x∈body} |x − o_f|.
 * The second term is rigid-body invariant, so it is computed from the body at any configuration.
 */
export function axisLeverBounds(config: RobotConfig, body: RobotBody, frameOrigin: Vec3): number[] {
  const lengths = rowLengths(config);
  const sphere = boundingSphere(body.shape);
  const extent = length(sub(sphere.center, frameOrigin)) + sphere.radius;
  return config.dh.map((_, index) => {
    const j = index + 1;
    if (j > body.refFrame) return 0;
    let chain = 0;
    for (let m = j - 1; m < body.refFrame; m++) chain += lengths[m];
    return chain + extent;
  });
}

/** Rigid transform of a point helper for tests and reports. */
export const transformPointBy = transformPoint;
export const rotateVectorBy = rotateVector;
