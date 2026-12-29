import type { RobotConfig, WorkObject } from '../core/RobotConfig';
import { Mat4, RPY, Vec3, invertRigid, mul4, poseToMatrix, position, rotationToRPY } from '../kinematics/Transformation';
import { VISUAL_SETTINGS } from '../visualization/VisualSettings';

/**
 * Geometric parallel-jaw grasp model for the simulator's two-finger gripper.
 *
 * Scope: kinematic/geometric feasibility only. A grasp is accepted when an antipodal contact set
 * exists on both finger faces (Nguyen, "Constructing force-closure grasps", IJRR 7(3), 1988: two
 * contacts whose normals are opposite and collinear), the jaw can open wider than the object with
 * the configured clearance, and the fingers can reach the contact without the palm touching the
 * object top or the fingertips touching the support. No friction, force or stability model is used,
 * so no claim is made that a grasp would hold a real object.
 *
 * Gripper geometry is read from RobotConfig.visual / VISUAL_SETTINGS, i.e. the rendered model:
 *  - gripper frame: origin on the fingertip plane, z toward the fingertips, fingers close along y;
 *  - finger inner faces at y = ±gap/2, gap = 2 · gripperFingerMaxTravel · opening;
 *  - finger face: x ∈ ±fingerWidth/2, z ∈ [−fingerLength, 0]; pads are coplanar strips on that face;
 *  - palm front face at z = −(palmAxial − palmHeight/2) (−59.0 mm for the default configuration).
 */

export interface GripperGeometry {
  /** Largest jaw gap (m): 2 · gripperFingerMaxTravel. */
  maxGapM: number;
  fingerLengthM: number;
  fingerWidthM: number;
  /** Distance from the fingertip plane back to the palm front face (m). */
  palmFaceDepthM: number;
  /** Pad strip on the finger face, as depths behind the fingertip plane (m). */
  padDepthM: { near: number; far: number };
  /** Gripper frame expressed in the TCP frame: T_tcp_gripper = inv(Tx(a_n) Rx(α_n)). */
  gripperInTcp: Mat4;
}

export function gripperGeometry(config: RobotConfig): GripperGeometry {
  const v = config.visual;
  const fingerLength = Math.min(v.gripperFingerLength, v.gripperCollisionLength);
  const palmDepth = v.gripperCollisionLength * VISUAL_SETTINGS.gripperPalmDepthRatio;
  const palmHalfHeight = (palmDepth * VISUAL_SETTINGS.gripperPalmHeightRatio) / 2;
  const padCentre = fingerLength / 2 + fingerLength * VISUAL_SETTINGS.gripperPadAxialOffsetRatio;
  const padHalf = (fingerLength * VISUAL_SETTINGS.gripperFingerPadInsetRatio) / 2;
  const last = config.dh[config.dh.length - 1];
  const ca = Math.cos(last.alpha), sa = Math.sin(last.alpha);
  // Tx(a) Rx(α) maps the gripper (dNode) frame to the TCP frame; its inverse places the gripper in the TCP frame.
  const gripperToTcp: Mat4 = [[1, 0, 0, last.a], [0, ca, -sa, 0], [0, sa, ca, 0], [0, 0, 0, 1]];
  return {
    maxGapM: 2 * v.gripperFingerMaxTravel,
    fingerLengthM: fingerLength,
    fingerWidthM: v.gripperFingerWidth,
    palmFaceDepthM: v.gripperCollisionLength * VISUAL_SETTINGS.gripperPalmAxialRatio - palmHalfHeight,
    padDepthM: { near: padCentre - padHalf, far: padCentre + padHalf },
    gripperInTcp: invertRigid(gripperToTcp),
  };
}

/** Educational clearances (project settings, not manufacturer data). */
export interface GraspSettings {
  /** Total jaw clearance beyond the object width when opening for approach (both sides together). */
  lateralClearanceM: number;
  /** Required gap between palm face and object top, and between fingertips and the support. */
  verticalClearanceM: number;
  /** Pre-grasp height of the fingertip plane above the object top (existing project value). */
  approachHeightM: number;
  /** Lift height after grasping (existing project value). */
  liftHeightM: number;
  /** Retreat height after release (existing project value). */
  retreatHeightM: number;
  /** Tilt tolerance for "upright" objects (rad). */
  uprightToleranceRad: number;
}

/**
 * lateralClearanceM reuses EducationalGraspSettings.totalGeometricClearanceM (5 mm), giving a 100 mm
 * nominal capacity (105 mm opening − 5 mm) for the default gripper. The same 5 mm is used as the
 * vertical clearance rather than inventing a second value. Heights 0.10 / 0.12 / 0.15 m are the
 * pre-grasp, lift and retreat offsets already used by the project's manipulation code.
 */
export const DEFAULT_GRASP_SETTINGS: Readonly<GraspSettings> = Object.freeze({
  lateralClearanceM: 0.005,
  verticalClearanceM: 0.005,
  approachHeightM: 0.10,
  liftHeightM: 0.12,
  retreatHeightM: 0.15,
  uprightToleranceRad: 1e-6,
});

export type GraspIssueCode =
  | 'invalid_object' | 'invalid_settings' | 'not_upright' | 'width_exceeds_opening' | 'no_approach_clearance'
  | 'object_too_short' | 'no_equatorial_contact' | 'face_not_aligned';

export interface GraspIssue { code: GraspIssueCode; message: string }

export interface ContactPatch {
  /** 'face' (box face ∩ finger face), 'line' (cylinder side), 'point' (sphere equator). */
  kind: 'face' | 'line' | 'point';
  /** Patch centre on each finger, world frame (m). */
  centres: [Vec3, Vec3];
  /** Unit inward contact normals (object surface → object centre) at the two contacts. */
  normals: [Vec3, Vec3];
  /** Extent along the finger width (m); 0 for line and point contacts. */
  widthM: number;
  /** Extent along the finger length (m); 0 for point contacts. */
  heightM: number;
  /** Fraction (0–1) of the rubber pad strip that overlaps the contact region. */
  padEngagement: number;
}

export interface GraspCandidate {
  objectId: string;
  /** Yaw of the closing direction (gripper y axis) in the world XY plane (rad). */
  closingYaw: number;
  /** Object width between the finger faces at the contact (m). */
  widthM: number;
  /** Jaw gap for approach: width + lateral clearance (m), and as a 0–100 % gripper opening. */
  preOpenGapM: number;
  preOpenPercent: number;
  /** Gripper opening at contact (close-until-contact), 0–100 %. */
  contactPercent: number;
  /** Depth of the fingertip plane below the object top (m). */
  pinchDepthM: number;
  /** World TCP poses. */
  graspTcp: Mat4;
  preGraspTcp: Mat4;
  liftTcp: Mat4;
  contact: ContactPatch;
}

export interface GraspAnalysis {
  feasible: boolean;
  issues: GraspIssue[];
  candidates: GraspCandidate[];
  /** Diagnostics that explain the decision. */
  details: {
    maxGapM: number;
    maximumWidthM: number;
    /** Admissible pinch depth interval [min, max] (m); min > max means none. */
    pinchDepthRangeM: [number, number];
    /** Widths per closing direction considered (m). */
    widthsM: number[];
    /** Sphere only: contact-normal inclination at the deepest admissible pinch (rad), if above the equator. */
    sphereNormalInclinationRad?: number;
  };
}

type GraspObject = Pick<WorkObject, 'id' | 'shape' | 'size' | 'position'> & { orientation?: RPY };

const objectRotation = (object: GraspObject): Mat4 => poseToMatrix(object.position, object.orientation ?? { roll: 0, pitch: 0, yaw: 0 });

/** Object height along world z for an upright object (sphere: diameter). */
const heightOf = (object: GraspObject): number => object.size[2];

/** Width of an upright box of extents (sx, sy) measured along a closing direction at angle φ from its x axis. */
export function boxWidthAlong(sx: number, sy: number, phi: number): number {
  return sx * Math.abs(Math.cos(phi)) + sy * Math.abs(Math.sin(phi));
}

/** Gripper-frame pose of a top-down grasp: z_g = −z_world, y_g = closing direction. */
function topDownGripperPose(origin: Vec3, closingYaw: number): Mat4 {
  const c = Math.cos(closingYaw), s = Math.sin(closingYaw);
  // x = y × z with y = (c, s, 0), z = (0, 0, −1)  →  x = (−s, c, 0).
  return [
    [-s, c, 0, origin[0]],
    [c, s, 0, origin[1]],
    [0, 0, -1, origin[2]],
    [0, 0, 0, 1],
  ];
}

function percentFor(gap: number, geometry: GripperGeometry): number {
  return Math.min(100, Math.max(0, (100 * gap) / geometry.maxGapM));
}

/**
 * Grasp feasibility and candidate top-down grasps for an object resting upright on a support.
 * Candidates differ in closing direction; reachability and collision-free approach are checked by
 * the motion planner (ManipulationPlanner), which tries them in order.
 */
export function analyzeGrasp(
  object: GraspObject,
  config: RobotConfig,
  settings: GraspSettings = DEFAULT_GRASP_SETTINGS,
  /** Optional task limit on the pinch depth (m), e.g. to keep the wrist above a bin rim, and why. */
  pinchLimit?: { maxDepthM: number; reason: string },
): GraspAnalysis {
  const g = gripperGeometry(config);
  const issues: GraspIssue[] = [];
  const maximumWidthM = g.maxGapM - settings.lateralClearanceM;
  const details: GraspAnalysis['details'] = { maxGapM: g.maxGapM, maximumWidthM, pinchDepthRangeM: [0, -1], widthsM: [] };
  const fail = (): GraspAnalysis => ({ feasible: false, issues, candidates: [], details });

  if (!object.size.every((v) => Number.isFinite(v) && v > 0) || !object.position.every(Number.isFinite)) {
    issues.push({ code: 'invalid_object', message: 'Object dimensions and position must be finite and positive.' });
    return fail();
  }
  if (!(settings.lateralClearanceM > 0) || !(settings.verticalClearanceM >= 0) || maximumWidthM <= 0) {
    issues.push({ code: 'invalid_settings', message: 'Lateral clearance must be positive and smaller than the maximum jaw opening.' });
    return fail();
  }
  const rpy = object.orientation ?? { roll: 0, pitch: 0, yaw: 0 };
  if (object.shape !== 'sphere' && (Math.abs(rpy.roll) > settings.uprightToleranceRad || Math.abs(rpy.pitch) > settings.uprightToleranceRad)) {
    issues.push({ code: 'not_upright', message: 'Only upright boxes and cylinders (roll = pitch = 0) can be grasped top-down.' });
    return fail();
  }

  const H = heightOf(object);
  const top = object.position[2] + H / 2;
  // Fingertips must stay verticalClearance above the support (object bottom); the palm face must stay
  // verticalClearance above the object top.
  const maxDepth = Math.min(H - settings.verticalClearanceM, g.palmFaceDepthM - settings.verticalClearanceM);
  let minDepth = 1e-9;

  // Closing directions and widths.
  const directions: Array<{ yaw: number; width: number }> = [];
  if (object.shape === 'box') {
    for (const k of [0, 1, 2, 3]) {
      const yaw = rpy.yaw + (k * Math.PI) / 2;
      directions.push({ yaw, width: k % 2 === 0 ? object.size[0] : object.size[1] });
    }
  } else {
    // Rotationally symmetric about z: 12 closing directions (30° apart) give the planner wrist choices.
    for (let k = 0; k < 12; k++) directions.push({ yaw: (k * Math.PI) / 6, width: object.size[0] });
  }
  details.widthsM = [...new Set(directions.map((d) => d.width))];

  if (object.shape === 'sphere') {
    const R = object.size[0] / 2;
    // Antipodal contacts with horizontal, opposite normals exist only on the equator, so the finger
    // faces must reach R below the top.
    minDepth = R;
    if (maxDepth < R) {
      const deepest = Math.max(0, maxDepth);
      details.sphereNormalInclinationRad = Math.asin(Math.min(1, (R - deepest) / R));
      const mu = Math.tan(details.sphereNormalInclinationRad);
      issues.push({
        code: 'no_equatorial_contact',
        message: `The fingers reach at most ${(deepest * 1000).toFixed(1)} mm below the top, but the equator is ${(R * 1000).toFixed(1)} mm down. Contact above the equator has normals inclined ${(details.sphereNormalInclinationRad * 180 / Math.PI).toFixed(1)}°, which would need friction μ ≥ ${mu.toFixed(2)}; friction is not modelled, so this grasp is rejected.`,
      });
    }
  }
  details.pinchDepthRangeM = [minDepth, maxDepth];
  if (maxDepth <= 0) {
    issues.push({ code: 'object_too_short', message: `The object is too short for finger contact with ${(settings.verticalClearanceM * 1000).toFixed(1)} mm clearance to the support.` });
  }
  if (pinchLimit && maxDepth > 0 && !issues.length) {
    const limited = Math.min(maxDepth, pinchLimit.maxDepthM);
    details.pinchDepthRangeM = [minDepth, limited];
    if (limited < minDepth || limited <= 0) {
      issues.push({
        code: 'no_approach_clearance',
        message: `${pinchLimit.reason} limits the pinch to ${(Math.max(0, pinchLimit.maxDepthM) * 1000).toFixed(1)} mm below the top, but this object needs at least ${(minDepth * 1000).toFixed(1)} mm.`,
      });
    }
  }

  const fitting = directions.filter((d) => d.width <= maximumWidthM + 1e-12);
  if (!fitting.length) {
    const narrowest = Math.min(...directions.map((d) => d.width));
    issues.push({
      code: 'width_exceeds_opening',
      message: `Grasp width ${(narrowest * 1000).toFixed(1)} mm exceeds ${(maximumWidthM * 1000).toFixed(1)} mm (maximum opening ${(g.maxGapM * 1000).toFixed(1)} mm − ${(settings.lateralClearanceM * 1000).toFixed(1)} mm clearance).`,
    });
  }
  if (issues.length) return fail();

  // Deepest admissible pinch (largest contact patch), within the task limit when one is given.
  const depth = details.pinchDepthRangeM[1];
  const candidates = fitting.map((d): GraspCandidate => {
    const tipZ = top - depth;
    const gripperPose = topDownGripperPose([object.position[0], object.position[1], tipZ], d.yaw);
    const graspTcp = mul4(gripperPose, invertRigid(g.gripperInTcp));
    const lift = (dz: number): Mat4 => graspTcp.map((row, i) => row.map((value, j) => (j === 3 && i === 2 ? value + dz : value)));
    const closing: Vec3 = [Math.cos(d.yaw), Math.sin(d.yaw), 0];
    const half = d.width / 2;
    let contactZ: number, heightM: number, widthM: number, kind: ContactPatch['kind'];
    if (object.shape === 'sphere') {
      kind = 'point'; contactZ = object.position[2]; heightM = 0; widthM = 0;
    } else {
      // Contact spans from the fingertip plane (tipZ) to the object top.
      kind = object.shape === 'box' ? 'face' : 'line';
      heightM = depth; contactZ = top - depth / 2;
      const faceWidth = object.shape === 'box' ? (d.width === object.size[0] ? object.size[1] : object.size[0]) : 0;
      widthM = object.shape === 'box' ? Math.min(g.fingerWidthM, faceWidth) : 0;
    }
    // Pad strip in world z: [tipZ + near, tipZ + far]; overlap with the contact z-interval.
    const contactLow = object.shape === 'sphere' ? contactZ : tipZ, contactHigh = object.shape === 'sphere' ? contactZ : top;
    const padLow = tipZ + g.padDepthM.near, padHigh = tipZ + g.padDepthM.far;
    const overlap = object.shape === 'sphere'
      ? (contactZ >= padLow && contactZ <= padHigh ? 1 : 0)
      : Math.max(0, Math.min(padHigh, contactHigh) - Math.max(padLow, contactLow)) / (padHigh - padLow);
    const centre = (sign: number): Vec3 => [
      object.position[0] + sign * half * closing[0], object.position[1] + sign * half * closing[1], contactZ,
    ];
    return {
      objectId: object.id,
      closingYaw: d.yaw,
      widthM: d.width,
      preOpenGapM: d.width + settings.lateralClearanceM,
      preOpenPercent: percentFor(d.width + settings.lateralClearanceM, g),
      contactPercent: percentFor(d.width, g),
      pinchDepthM: depth,
      graspTcp,
      preGraspTcp: lift(depth + settings.approachHeightM),
      liftTcp: lift(settings.liftHeightM),
      contact: {
        kind, centres: [centre(-1), centre(1)],
        normals: [[closing[0], closing[1], 0], [-closing[0], -closing[1], 0]],
        widthM, heightM, padEngagement: overlap,
      },
    };
  });
  return { feasible: true, issues, candidates, details };
}

/* ------------------------------------------------------------------ attachment and release */

/** T_tcp_obj = inv(T_tcp) · T_obj, captured from the actual TCP and object poses at contact. */
export function attachTransform(tcpPose: Mat4, objectPose: Mat4): Mat4 {
  return mul4(invertRigid(tcpPose), objectPose);
}

/** World object pose of a held object: T_obj = T_tcp · T_tcp_obj. */
export function heldObjectPose(tcpPose: Mat4, objectInTcp: Mat4): Mat4 {
  return mul4(tcpPose, objectInTcp);
}

export interface SupportSurface {
  name: string;
  /** Surface height (m). */
  z: number;
  /** Axis-aligned usable rectangle [xmin, xmax] × [ymin, ymax] for the object footprint. */
  bounds: [number, number, number, number];
}

export interface ReleaseCheck {
  ok: boolean;
  /** Gap between object bottom and support (m); negative = penetration. */
  supportGapM: number;
  tiltRad: number;
  /** Footprint fully inside the support rectangle. */
  footprintInside: boolean;
  message: string;
}

/** Horizontal half extents (x, y) of an upright object's footprint, including yaw for boxes. */
export function footprintHalfExtents(object: Pick<WorkObject, 'shape' | 'size'>, yaw: number): [number, number] {
  if (object.shape !== 'box') return [object.size[0] / 2, object.size[1] / 2];
  const c = Math.abs(Math.cos(yaw)), s = Math.abs(Math.sin(yaw));
  return [(object.size[0] * c + object.size[1] * s) / 2, (object.size[0] * s + object.size[1] * c) / 2];
}

/**
 * Checks that an object at `pose` rests on `support`: upright within tiltTolerance, bottom within
 * gapTolerance of the surface (no penetration beyond it), footprint inside the usable rectangle.
 */
export function checkRelease(
  object: Pick<WorkObject, 'shape' | 'size'>,
  pose: Mat4,
  support: SupportSurface,
  gapToleranceM: number,
  tiltToleranceRad: number,
): ReleaseCheck {
  const p = position(pose);
  const rpy = rotationToRPY(pose.map((row) => row.slice(0, 3)));
  const tilt = object.shape === 'sphere' ? 0 : Math.acos(Math.max(-1, Math.min(1, pose[2][2])));
  const bottom = object.shape === 'sphere' ? p[2] - object.size[0] / 2 : p[2] - object.size[2] / 2;
  const gap = bottom - support.z;
  const [hx, hy] = footprintHalfExtents(object, rpy.yaw);
  const [x0, x1, y0, y1] = support.bounds;
  const inside = p[0] - hx >= x0 - 1e-9 && p[0] + hx <= x1 + 1e-9 && p[1] - hy >= y0 - 1e-9 && p[1] + hy <= y1 + 1e-9;
  const problems: string[] = [];
  if (tilt > tiltToleranceRad) problems.push(`tilted ${(tilt * 180 / Math.PI).toFixed(2)}°`);
  if (Math.abs(gap) > gapToleranceM) problems.push(gap > 0 ? `${(gap * 1000).toFixed(2)} mm above ${support.name}` : `${(-gap * 1000).toFixed(2)} mm into ${support.name}`);
  if (!inside) problems.push(`footprint outside ${support.name}`);
  return {
    ok: problems.length === 0, supportGapM: gap, tiltRad: tilt, footprintInside: inside,
    message: problems.length ? `Release rejected: object ${problems.join(', ')}.` : `Object rests on ${support.name}.`,
  };
}
