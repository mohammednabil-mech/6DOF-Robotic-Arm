import { Mat4, RPY, Vec3, invertRigid, mul4, poseToMatrix, position, rotationToRPY } from '../kinematics/Transformation';
import { DEFAULT_GRASP_SETTINGS, GraspSettings, attachTransform, gripperGeometry, heldObjectPose } from '../manipulation/Grasp';
import { RobotConfig, WorkObject } from './RobotConfig';

export type GraspState = 'idle' | 'grasped' | 'released';

/** Educational, configurable nominal settings; not verified physical tolerances. */
export interface EducationalGraspSettings {
  /** Total width reserved from the configured maximum jaw opening. */
  totalGeometricClearanceM: number;
}

export const DEFAULT_EDUCATIONAL_GRASP_SETTINGS: Readonly<EducationalGraspSettings> = Object.freeze({
  totalGeometricClearanceM: 0.005,
});

export interface DimensionRangeM {
  /** Exclusive lower bound. Zero means positive dimensions without an invented minimum. */
  minExclusiveM: number;
  /** Inclusive upper bound; null means no limit is established by current geometry. */
  maxInclusiveM: number | null;
}

export interface ObjectDimensionRangesM {
  x: DimensionRangeM;
  y: DimensionRangeM;
  z: DimensionRangeM;
}

export interface ManipulationObject extends WorkObject {
  /** Stable catalog identity. */
  presetId: string;
  /** Identifies these values as educational defaults, not verified hardware data. */
  educationalPreset: true;
  presetNote: string;
  /** Allowed SI dimension intervals derived from the configured gripper and shape. */
  allowedDimensionsM: ObjectDimensionRangesM;
  /** Whether the gripper is currently holding this object. */
  grasped: boolean;
  /** Existing positional offset of object centre relative to TCP at grasp. */
  graspOffset: Vec3 | null;
  /** Full object pose in world coordinates; identity orientation is the catalog default. */
  orientation: RPY;
  /** ^tcp T_object captured at grasp. */
  graspTransform: Mat4 | null;
  /** TCP world pose captured with the object transform, used for orientation constrained placement. */
  graspTcpPose: Mat4 | null;
  /** Last committed world pose, restored by cancellation/reset recovery. */
  committedPose: Mat4;
  /** Home position in metres, used by the existing reset action. */
  homePosition: Vec3;
  /** Object rotation is stored in robot-frame ZYX RPY coordinates. */
}

export interface ManipulationObjectPreset extends WorkObject {
  presetId: string;
  educationalPreset: true;
  note: string;
}

/** Derives the current two-finger opening from the same travel used by RobotModel. */
export function configuredMaximumJawOpeningM(config: RobotConfig): number {
  return 2 * config.visual.gripperFingerMaxTravel;
}

/** Grasp-model settings equivalent to the educational clearance (one 5 mm value, lateral and vertical). */
export function graspSettingsFor(settings: EducationalGraspSettings = DEFAULT_EDUCATIONAL_GRASP_SETTINGS): GraspSettings {
  return {
    ...DEFAULT_GRASP_SETTINGS,
    lateralClearanceM: settings.totalGeometricClearanceM,
    verticalClearanceM: settings.totalGeometricClearanceM,
  };
}

/** One authoritative set of educational object dimensions, positions, and identity. */
export const MANIPULATION_OBJECT_PRESETS: readonly ManipulationObjectPreset[] = Object.freeze([
  Object.freeze({
    id: 'cube-1', presetId: 'educational-cube-60mm', educationalPreset: true as const,
    shape: 'box' as const, size: Object.freeze([0.06, 0.06, 0.06]) as unknown as Vec3,
    position: Object.freeze([0.55, 0.25, 0.03]) as unknown as Vec3,
    color: '#ef4444', note: '60 mm educational cube preset; not a manufacturer specification.',
  }),
  Object.freeze({
    id: 'cylinder-1', presetId: 'educational-cylinder-80mm', educationalPreset: true as const,
    shape: 'cylinder' as const, size: Object.freeze([0.08, 0.08, 0.08]) as unknown as Vec3,
    position: Object.freeze([0.55, -0.25, 0.04]) as unknown as Vec3,
    color: '#22c55e', note: '80 mm diameter × 80 mm educational cylinder preset; not a manufacturer specification.',
  }),
  Object.freeze({
    id: 'sphere-1', presetId: 'educational-sphere-100mm', educationalPreset: true as const,
    shape: 'sphere' as const, size: Object.freeze([0.1, 0.1, 0.1]) as unknown as Vec3,
    position: Object.freeze([0.45, 0, 0.05]) as unknown as Vec3,
    color: '#3b82f6', note: '100 mm educational sphere preset; not a manufacturer specification.',
  }),
]);

/**
 * Dimension intervals derived from the grasp model (manipulation/Grasp.ts):
 *  - box / cylinder: horizontal extent ≤ maximum opening − lateral clearance; height > vertical
 *    clearance so the finger faces reach the side above the fingertip clearance to the support;
 *  - sphere: diameter ≤ maximum opening − clearance and radius ≤ palm-face depth − vertical clearance,
 *    because antipodal (opposite, horizontal) contacts exist only on the equator.
 */
export function getAllowedDimensionRangesM(
  shape: WorkObject['shape'],
  config: RobotConfig,
  settings: EducationalGraspSettings,
): ObjectDimensionRangesM {
  const g = gripperGeometry(config);
  const s = graspSettingsFor(settings);
  const maxWidthM = g.maxGapM - s.lateralClearanceM;
  const span = (minExclusiveM: number, maxInclusiveM: number | null): DimensionRangeM => ({ minExclusiveM, maxInclusiveM });
  if (shape === 'sphere') {
    const sphere = span(2 * s.verticalClearanceM, Math.min(maxWidthM, 2 * (g.palmFaceDepthM - s.verticalClearanceM)));
    return { x: sphere, y: sphere, z: sphere };
  }
  return { x: span(0, maxWidthM), y: span(0, maxWidthM), z: span(s.verticalClearanceM, null) };
}

/** Creates a mutable runtime object from one catalog entry without mutating the catalog. */
export function createManipulationObject(
  preset: ManipulationObjectPreset,
  config: RobotConfig,
  settings: EducationalGraspSettings = DEFAULT_EDUCATIONAL_GRASP_SETTINGS,
): ManipulationObject {
  return {
    id: preset.id,
    presetId: preset.presetId,
    educationalPreset: true,
    presetNote: preset.note,
    shape: preset.shape,
    size: [...preset.size],
    position: [...preset.position],
    color: preset.color,
    allowedDimensionsM: getAllowedDimensionRangesM(preset.shape, config, settings),
    homePosition: [...preset.position],
    grasped: false,
    graspOffset: null,
    orientation: { roll: 0, pitch: 0, yaw: 0 },
    graspTransform: null,
    graspTcpPose: null,
    committedPose: poseToMatrix([...preset.position], { roll: 0, pitch: 0, yaw: 0 }),
  };
}

/** Captures ^tcp T_object = inverse(^world T_tcp) * ^world T_object (same as Grasp.attachTransform). */
export function captureObjectToTcpTransform(objectPose: Mat4, tcpPose: Mat4): Mat4 {
  return attachTransform(tcpPose, objectPose);
}

/** Applies ^world T_object = ^world T_tcp * ^tcp T_object (same as Grasp.heldObjectPose). */
export const applyObjectToTcpTransform = heldObjectPose;

export function setObjectPoseFromMatrix(obj: ManipulationObject, pose: Mat4): void {
  obj.position = position(pose);
  obj.orientation = rotationToRPY([
    [pose[0][0], pose[0][1], pose[0][2]],
    [pose[1][0], pose[1][1], pose[1][2]],
    [pose[2][0], pose[2][1], pose[2][2]],
  ]);
}

/** Returns fresh runtime instances; existing educational preset dimensions stay unchanged. */
export function defaultManipulationObjects(
  config: RobotConfig,
  settings: EducationalGraspSettings = DEFAULT_EDUCATIONAL_GRASP_SETTINGS,
): ManipulationObject[] {
  return MANIPULATION_OBJECT_PRESETS.map((preset) => createManipulationObject(preset, config, settings));
}
