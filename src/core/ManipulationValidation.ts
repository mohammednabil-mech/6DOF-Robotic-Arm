import { EnvironmentConfig, RobotConfig, WorkObject, tableCenter } from './RobotConfig';
import {
  DEFAULT_EDUCATIONAL_GRASP_SETTINGS,
  DimensionRangeM,
  EducationalGraspSettings,
  ManipulationObject,
  ObjectDimensionRangesM,
  configuredMaximumJawOpeningM,
  getAllowedDimensionRangesM,
  graspSettingsFor,
} from './ManipulationObject';
import { GraspIssueCode, analyzeGrasp, gripperGeometry } from '../manipulation/Grasp';
import { ENVIRONMENT_SETTINGS } from './EnvironmentSettings';

/** The current table model has no vertical offset: its top surface is robot-frame z = 0 m. */
export const TABLETOP_SURFACE_Z_M = 0;
/** Floating point comparison only; this is not a physical placement or safety clearance. */
export const PLACEMENT_NUMERIC_TOLERANCE_M = 1e-9;

export type ManipulationValidationReasonCode =
  | 'invalid_object_id'
  | 'invalid_shape'
  | 'invalid_dimensions'
  | 'invalid_shape_dimensions'
  | 'invalid_gripper_settings'
  | 'gripper_width_exceeded'
  | 'no_gripper_contact_at_pad_height'
  | 'no_antipodal_contact'
  | 'object_too_short'
  | 'object_not_upright'
  | 'invalid_position'
  | 'object_not_supported'
  | 'object_outside_table'
  | 'duplicate_object_id'
  | 'invalid_existing_object'
  | 'overlapping_object';

export interface ManipulationValidationIssue {
  code: ManipulationValidationReasonCode;
  message: string;
  axis?: 'x' | 'y' | 'z';
  otherObjectId?: string;
}

export interface ManipulationValidationResult {
  valid: boolean;
  issues: ManipulationValidationIssue[];
}

export interface GripperCompatibilityResult extends ManipulationValidationResult {
  compatible: boolean;
  nominalGraspWidthM: number | null;
  maximumGraspWidthM: number | null;
  /** Depth of the pad-strip centre below the object top at the planned pinch (m); null if infeasible. */
  padContactDepthBelowTopM: number | null;
  /** Depth of the fingertip plane below the object top (m); null if infeasible. */
  pinchDepthM?: number | null;
}

export interface ObjectFootprintM {
  halfX: number;
  halfY: number;
  kind: 'rectangle' | 'circle';
}

const result = (issues: ManipulationValidationIssue[]): ManipulationValidationResult => ({
  valid: issues.length === 0,
  issues,
});

const isVec3 = (value: unknown): value is [number, number, number] =>
  Array.isArray(value) && value.length === 3 && value.every((coordinate) => Number.isFinite(coordinate));

const shapeIsValid = (shape: unknown): shape is WorkObject['shape'] =>
  shape === 'box' || shape === 'cylinder' || shape === 'sphere';

function settingsIssues(
  config: RobotConfig,
  settings: EducationalGraspSettings,
): ManipulationValidationIssue[] {
  const maximumOpeningM = configuredMaximumJawOpeningM(config);
  if (
    !Number.isFinite(settings.totalGeometricClearanceM) || settings.totalGeometricClearanceM < 0 ||
    !Number.isFinite(maximumOpeningM) || maximumOpeningM <= 0 ||
    settings.totalGeometricClearanceM >= maximumOpeningM
  ) {
    return [{
      code: 'invalid_gripper_settings',
      message: 'The configured gripper opening and educational clearance do not define a positive grasp range.',
    }];
  }
  return [];
}

function structuralDimensionIssues(
  object: Pick<WorkObject, 'shape' | 'size'>,
): ManipulationValidationIssue[] {
  const issues: ManipulationValidationIssue[] = [];
  if (!shapeIsValid(object.shape)) {
    issues.push({ code: 'invalid_shape', message: 'Object shape must be box, cylinder, or sphere.' });
    return issues;
  }
  if (!isVec3(object.size) || !object.size.every((dimension) => dimension > 0)) {
    issues.push({ code: 'invalid_dimensions', message: 'Object dimensions must be three finite, positive SI lengths.' });
    return issues;
  }
  const tolerance = ENVIRONMENT_SETTINGS.geometryTolerance;
  if ((object.shape === 'cylinder' || object.shape === 'sphere') &&
      Math.abs(object.size[0] - object.size[1]) > tolerance) {
    issues.push({
      code: 'invalid_shape_dimensions',
      message: `A ${object.shape} requires equal X and Y dimensions.`,
    });
  }
  if (object.shape === 'sphere' && Math.abs(object.size[0] - object.size[2]) > tolerance) {
    issues.push({ code: 'invalid_shape_dimensions', message: 'A sphere requires equal X, Y, and Z dimensions.' });
  }
  return issues;
}

function allowedRangeIssues(
  object: Pick<WorkObject, 'shape' | 'size'>,
  ranges: ObjectDimensionRangesM,
): ManipulationValidationIssue[] {
  if (!isVec3(object.size)) return [];
  const issues: ManipulationValidationIssue[] = [];
  const dimensions = object.size;
  const axes: Array<'x' | 'y' | 'z'> = ['x', 'y', 'z'];
  axes.forEach((axis, index) => {
    const range: DimensionRangeM = ranges[axis];
    const value = dimensions[index];
    if (value <= range.minExclusiveM || (range.maxInclusiveM !== null && value > range.maxInclusiveM)) {
      const upper = range.maxInclusiveM === null ? 'no geometry-derived upper limit' : `${(range.maxInclusiveM * 1000).toFixed(2)} mm maximum`;
      issues.push({
        code: 'invalid_dimensions', axis,
        message: `Object ${axis.toUpperCase()} dimension must be greater than ${(range.minExclusiveM * 1000).toFixed(2)} mm and have ${upper}.`,
      });
    }
  });
  return issues;
}

/** Numeric dimension intervals for this configured gripper and educational grasp setting. */
export function allowedObjectDimensionRangesM(
  shape: WorkObject['shape'],
  config: RobotConfig,
  settings: EducationalGraspSettings = DEFAULT_EDUCATIONAL_GRASP_SETTINGS,
): ObjectDimensionRangesM {
  return getAllowedDimensionRangesM(shape, config, settings);
}

/** Returns dimension, shape, range, and nominal gripper compatibility validation without mutation. */
export function validateObjectDimensions(
  object: Pick<ManipulationObject, 'shape' | 'size' | 'allowedDimensionsM'>,
  config: RobotConfig,
  settings: EducationalGraspSettings = DEFAULT_EDUCATIONAL_GRASP_SETTINGS,
): ManipulationValidationResult {
  const issues = structuralDimensionIssues(object);
  if (issues.length > 0) return result(issues);
  issues.push(...allowedRangeIssues(object, object.allowedDimensionsM));
  issues.push(...checkGripperCompatibility(object, config, settings).issues);
  return result(issues);
}

const ISSUE_CODES: Record<GraspIssueCode, ManipulationValidationReasonCode> = {
  invalid_object: 'invalid_dimensions',
  invalid_settings: 'invalid_gripper_settings',
  not_upright: 'object_not_upright',
  width_exceeds_opening: 'gripper_width_exceeded',
  no_approach_clearance: 'invalid_gripper_settings',
  object_too_short: 'object_too_short',
  no_equatorial_contact: 'no_antipodal_contact',
  face_not_aligned: 'gripper_width_exceeded',
};

/**
 * Geometric top-down grasp feasibility of an upright object (manipulation/Grasp.ts): jaw width with
 * clearance, antipodal contact on the finger faces, palm and fingertip clearances. This is a
 * geometric check, not a guarantee that a real grasp would hold.
 */
export function checkGripperCompatibility(
  object: Pick<WorkObject, 'shape' | 'size'>,
  config: RobotConfig,
  settings: EducationalGraspSettings = DEFAULT_EDUCATIONAL_GRASP_SETTINGS,
): GripperCompatibilityResult {
  const issues = structuralDimensionIssues(object);
  if (issues.length > 0) {
    return { ...result(issues), compatible: false, nominalGraspWidthM: null, maximumGraspWidthM: null, padContactDepthBelowTopM: null, pinchDepthM: null };
  }
  const invalidSettings = settingsIssues(config, settings);
  if (invalidSettings.length > 0) {
    return { ...result(invalidSettings), compatible: false, nominalGraspWidthM: null, maximumGraspWidthM: null, padContactDepthBelowTopM: null, pinchDepthM: null };
  }
  const analysis = analyzeGrasp(
    { id: 'compatibility', shape: object.shape, size: object.size, position: [0, 0, object.size[2] / 2] },
    config, graspSettingsFor(settings),
  );
  const g = gripperGeometry(config);
  const widths = analysis.candidates.length ? analysis.candidates.map((c) => c.widthM) : analysis.details.widthsM;
  const pinch = analysis.candidates[0]?.pinchDepthM ?? null;
  return {
    valid: analysis.feasible,
    issues: analysis.issues.map((issue) => ({ code: ISSUE_CODES[issue.code], message: issue.message })),
    compatible: analysis.feasible,
    nominalGraspWidthM: widths.length ? Math.min(...widths) : null,
    maximumGraspWidthM: analysis.details.maximumWidthM,
    padContactDepthBelowTopM: pinch === null ? null : pinch - (g.padDepthM.near + g.padDepthM.far) / 2,
    pinchDepthM: pinch,
  };
}

/** Computes the center height that puts an axis-aligned object on the tabletop surface. */
export function supportedObjectCenterZM(
  objectHeightM: number,
  tabletopZ_M = TABLETOP_SURFACE_Z_M,
): number | null {
  if (!Number.isFinite(objectHeightM) || objectHeightM <= 0 || !Number.isFinite(tabletopZ_M)) return null;
  return tabletopZ_M + objectHeightM / 2;
}

/** Axis-aligned footprint, matching the current object renderer (which has no yaw state). */
export function objectFootprintM(object: Pick<WorkObject, 'shape' | 'size'>): ObjectFootprintM | null {
  if (structuralDimensionIssues(object).length > 0) return null;
  if (object.shape === 'box') return { halfX: object.size[0] / 2, halfY: object.size[1] / 2, kind: 'rectangle' };
  const radius = Math.max(object.size[0], object.size[1]) / 2;
  return { halfX: radius, halfY: radius, kind: 'circle' };
}

function footprintsOverlap(
  a: Pick<WorkObject, 'shape' | 'size' | 'position'>,
  b: Pick<WorkObject, 'shape' | 'size' | 'position'>,
): boolean {
  if (!isVec3(a.position) || !isVec3(b.position)) return false;
  const fa = objectFootprintM(a), fb = objectFootprintM(b);
  if (!fa || !fb) return false;
  // A full 3D check keeps this helper correct for malformed/non-supported heights too;
  // valid tabletop objects share the same bottom plane, so their vertical intervals overlap.
  if (Math.abs(a.position[2] - b.position[2]) >= a.size[2] / 2 + b.size[2] / 2) return false;
  const dx = Math.abs(a.position[0] - b.position[0]);
  const dy = Math.abs(a.position[1] - b.position[1]);
  if (fa.kind === 'rectangle' && fb.kind === 'rectangle') {
    return dx < fa.halfX + fb.halfX && dy < fa.halfY + fb.halfY;
  }
  if (fa.kind === 'circle' && fb.kind === 'circle') {
    const radius = fa.halfX + fb.halfX;
    return dx * dx + dy * dy < radius * radius;
  }
  const circle = fa.kind === 'circle' ? { footprint: fa, x: a.position[0], y: a.position[1] }
    : { footprint: fb, x: b.position[0], y: b.position[1] };
  const box = fa.kind === 'rectangle' ? { footprint: fa, x: a.position[0], y: a.position[1] }
    : { footprint: fb, x: b.position[0], y: b.position[1] };
  const nearestX = Math.max(Math.abs(circle.x - box.x) - box.footprint.halfX, 0);
  const nearestY = Math.max(Math.abs(circle.y - box.y) - box.footprint.halfY, 0);
  return nearestX * nearestX + nearestY * nearestY < circle.footprint.halfX ** 2;
}

/** Checks horizontal footprint overlap. Held objects do not occupy tabletop placement space. */
export function manipulationObjectsOverlap(a: ManipulationObject, b: ManipulationObject): boolean {
  if (a === b || a.id === b.id || a.grasped || b.grasped) return false;
  return footprintsOverlap(a, b);
}

function validatePositionVector(position: unknown): ManipulationValidationIssue[] {
  return isVec3(position)
    ? []
    : [{ code: 'invalid_position', message: 'Object position must contain three finite robot-frame coordinates in metres.' }];
}

/** Validates a proposed unheld placement; all inputs are read-only and remain unchanged. */
export function validateObjectPlacement(
  candidate: ManipulationObject,
  otherObjects: readonly ManipulationObject[],
  environment: EnvironmentConfig,
  config: RobotConfig,
  settings: EducationalGraspSettings = DEFAULT_EDUCATIONAL_GRASP_SETTINGS,
): ManipulationValidationResult {
  const issues: ManipulationValidationIssue[] = [];
  if (!candidate.id.trim()) issues.push({ code: 'invalid_object_id', message: 'Object ID must be nonempty.' });
  issues.push(...validateObjectDimensions(candidate, config, settings).issues);
  issues.push(...validatePositionVector(candidate.position));
  if (issues.length > 0) return result(issues);

  const tabletopZ_M = TABLETOP_SURFACE_Z_M;
  const expectedCenterZ_M = supportedObjectCenterZM(candidate.size[2], tabletopZ_M)!;
  if (Math.abs(candidate.position[2] - expectedCenterZ_M) > PLACEMENT_NUMERIC_TOLERANCE_M) {
    issues.push({
      code: 'object_not_supported',
      message: `Object center Z must be ${(expectedCenterZ_M * 1000).toFixed(2)} mm for full support on the tabletop at z = ${(tabletopZ_M * 1000).toFixed(2)} mm.`,
      axis: 'z',
    });
  }

  const footprint = objectFootprintM(candidate)!;
  const { table, mount } = environment;
  const [centerX_M, centerY_M] = tableCenter(table, mount);
  const minX_M = centerX_M - table.depth / 2 + footprint.halfX;
  const maxX_M = centerX_M + table.depth / 2 - footprint.halfX;
  const minY_M = centerY_M - table.width / 2 + footprint.halfY;
  const maxY_M = centerY_M + table.width / 2 - footprint.halfY;
  if (
    candidate.position[0] < minX_M || candidate.position[0] > maxX_M ||
    candidate.position[1] < minY_M || candidate.position[1] > maxY_M
  ) {
    issues.push({
      code: 'object_outside_table',
      message: `The complete object footprint must fit inside X [${minX_M.toFixed(3)}, ${maxX_M.toFixed(3)}] m and Y [${minY_M.toFixed(3)}, ${maxY_M.toFixed(3)}] m.`,
    });
  }

  const seenIds = new Set<string>();
  for (const other of otherObjects) {
    if (other.id === candidate.id) continue;
    if (seenIds.has(other.id)) {
      issues.push({ code: 'duplicate_object_id', message: `More than one other object has the ID "${other.id}".`, otherObjectId: other.id });
      continue;
    }
    seenIds.add(other.id);
    if (other.grasped) continue;
    const otherStructuralIssues = structuralDimensionIssues(other);
    if (otherStructuralIssues.length > 0 || validatePositionVector(other.position).length > 0) {
      issues.push({ code: 'invalid_existing_object', message: `Existing object "${other.id}" has invalid shape, dimensions, or position.`, otherObjectId: other.id });
      continue;
    }
    if (footprintsOverlap(candidate, other)) {
      issues.push({
        code: 'overlapping_object',
        message: `The proposed footprint overlaps unheld object "${other.id}".`,
        otherObjectId: other.id,
      });
    }
  }

  return result(issues);
}

/** Shape-specific equal-side rules; exported for focused catalog tests. */
export function validateObjectShapeDimensions(
  object: Pick<WorkObject, 'shape' | 'size'>,
): ManipulationValidationResult {
  return result(structuralDimensionIssues(object));
}

