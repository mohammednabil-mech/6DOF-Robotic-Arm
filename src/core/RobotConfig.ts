import { DHRow } from '../kinematics/DHParameters';
import { JointLimit } from '../kinematics/Limits';
import { Vec3, toRad } from '../kinematics/Transformation';
import { DEFAULT_SINGULARITY_SETTINGS, SingularitySettings } from '../kinematics/SingularitySettings';
import { ENVIRONMENT_SETTINGS } from './EnvironmentSettings';
import { CartesianMotionSettings, DEFAULT_CARTESIAN_SETTINGS } from '../trajectory/CartesianSettings';

/** Visual-only parameters. They never influence kinematics (DH is the single source of truth). */
export interface VisualConfig {
  baseRadius: number;
  baseHeight: number;
  /** Per joint (J1..J6) cylinder radius / length (m) and associated link radius (m). */
  jointRadius: number[];
  jointLength: number[];
  linkRadius: number[];
  jointColors: string[];
  linkColor: string;
  jointBodyColor: string;
  baseColor: string;
  metalColor: string;
  rubberColor: string;
  frameAxisLength: number;
  gripperCollisionLength: number;
  gripperCollisionRadius: number;
  gripperFingerMaxTravel: number;
  gripperFingerWidth: number;
  gripperFingerLength: number;
  gripperPadThickness: number;
}

export interface MotionDynamics {
  /** Maximum joint velocity (rad/s), one value per joint. */
  maxVelocity: number[];
  /** Maximum joint acceleration (rad/s²), one value per joint. */
  maxAcceleration: number[];
  /** Optional maximum joint jerk (rad/s³), one value per joint. */
  maxJerk?: number[];
}

export interface EnvironmentConfig {
  table: {
    width: number;
    depth: number;
    height: number;
    topThickness: number;
    legSize: number;
    railHeight: number;
    railInset: number;
  };
  mount: { backInset: number; lateral: number };
  objects: WorkObject[];
  /** Fixed open-top collection bin, expressed in the robot frame. Position Z is the tabletop. */
  bin: { width: number; depth: number; wallHeight: number; wallThickness: number; bottomThickness: number; position: Vec3 };
}

/** Object sizes are full XYZ extents in metres; cylinders need equal X/Y and spheres equal XYZ. */
export interface WorkObject {
  id: string;
  shape: 'box' | 'cylinder' | 'sphere';
  size: Vec3;
  position: Vec3;
  color: string;
}

export type MountPresetName = 'back-center' | 'back-left' | 'back-right' | 'center';

export interface TargetConfig {
  minRadius: number;
  maxRadius: number;
  step: number;
  defaultRadius: number;
}

export interface RobotConfig {
  name: string;
  description: string;
  /** Standard DH rows, units: metres / radians. */
  dh: DHRow[];
  /** Joint limits in radians. */
  limits: JointLimit[];
  /** "Ready" pose in radians. */
  homeAngles: number[];
  visual: VisualConfig;
  dynamics: MotionDynamics;
  singularity: SingularitySettings;
  cartesian: CartesianMotionSettings;
  speedOverride: number;
  environment: EnvironmentConfig;
  target: TargetConfig;
}

export function tableCenter(table: EnvironmentConfig['table'], mount: EnvironmentConfig['mount']): [number, number] {
  return [table.depth / 2 - mount.backInset, mount.lateral === 0 ? 0 : -mount.lateral];
}

export function mountPreset(name: MountPresetName, table: EnvironmentConfig['table']): EnvironmentConfig['mount'] {
  if (name === 'center') return { backInset: table.depth / 2, lateral: 0 };
  if (name === 'back-left') return { backInset: ENVIRONMENT_SETTINGS.defaultBackInset, lateral: ENVIRONMENT_SETTINGS.lateralPresetOffset };
  if (name === 'back-right') return { backInset: ENVIRONMENT_SETTINGS.defaultBackInset, lateral: -ENVIRONMENT_SETTINGS.lateralPresetOffset };
  return { backInset: ENVIRONMENT_SETTINGS.defaultBackInset, lateral: 0 };
}

/** Returns the first invalid environment setting, or null when the base plate fits the table. */
export function validateEnvironmentConfig(environment: EnvironmentConfig, baseRadius: number): string | null {
  const { table, mount, objects } = environment;
  for (const [dimension, bounds] of Object.entries(ENVIRONMENT_SETTINGS.tableLimits)) {
    const value = table[dimension as keyof typeof ENVIRONMENT_SETTINGS.tableLimits];
    if (!Number.isFinite(value) || value < bounds.min || value > bounds.max) {
      return `Table ${dimension} must be between ${bounds.min} m and ${bounds.max} m.`;
    }
  }
  if (![table.topThickness, table.legSize, table.railHeight, table.railInset].every((value) => Number.isFinite(value) && value > 0)) {
    return 'Table thickness, leg size, rail height and rail inset must be positive finite values.';
  }
  if (table.topThickness >= table.height) return 'Table top thickness must be smaller than table height.';
  if (!Number.isFinite(mount.backInset) || !Number.isFinite(mount.lateral)) return 'Robot mount offsets must be finite.';

  const basePlateHalfSize = baseRadius + ENVIRONMENT_SETTINGS.basePlateMargin;
  if (mount.backInset < basePlateHalfSize || table.depth - mount.backInset < basePlateHalfSize) {
    return `Robot base plate must stay fully on the tabletop; keep at least ${basePlateHalfSize.toFixed(3)} m from the back and front edges.`;
  }
  if (Math.abs(mount.lateral) + basePlateHalfSize > table.width / 2) {
    return `Robot base plate must stay fully on the tabletop; lateral offset must be within ±${(table.width / 2 - basePlateHalfSize).toFixed(3)} m.`;
  }
  if (!Array.isArray(objects)) return 'Environment objects must be an array.';
  const bin = environment.bin;
  if (!bin || ![bin.width, bin.depth, bin.wallHeight, bin.wallThickness, bin.bottomThickness].every((value) => Number.isFinite(value) && value > 0) ||
      !Array.isArray(bin.position) || bin.position.length !== 3 || !bin.position.every(Number.isFinite) ||
      2 * bin.wallThickness >= Math.min(bin.width, bin.depth)) {
    return 'Collection bin dimensions and position must be finite, positive, and define a usable interior.';
  }
  const [binX, binY] = bin.position;
  const tableX = table.depth / 2 - mount.backInset;
  const tableY = mount.lateral === 0 ? 0 : -mount.lateral;
  if (binX - bin.width / 2 < tableX - table.depth / 2 || binX + bin.width / 2 > tableX + table.depth / 2 ||
      binY - bin.depth / 2 < tableY - table.width / 2 || binY + bin.depth / 2 > tableY + table.width / 2) {
    return 'Collection bin footprint must fit inside the tabletop.';
  }
  const ids = new Set<string>();
  for (const object of objects) {
    if (!object.id.trim() || ids.has(object.id)) return 'Environment object IDs must be nonempty and unique.';
    ids.add(object.id);
    if (!object.size.every((value) => Number.isFinite(value) && value > 0) || !object.position.every(Number.isFinite)) {
      return `Environment object "${object.id}" must have finite position and positive XYZ size.`;
    }
    if ((object.shape === 'cylinder' || object.shape === 'sphere') &&
      Math.abs(object.size[0] - object.size[1]) > ENVIRONMENT_SETTINGS.geometryTolerance) {
      return `Environment object "${object.id}" requires equal X and Y sizes for its ${object.shape} shape.`;
    }
    if (object.shape === 'sphere' && Math.abs(object.size[0] - object.size[2]) > ENVIRONMENT_SETTINGS.geometryTolerance) {
      return `Environment object "${object.id}" requires equal XYZ sizes for its sphere shape.`;
    }
    if (!object.color.trim()) return `Environment object "${object.id}" must have a color.`;
  }
  return null;
}

export const JOINT_INFO = [
  { id: 'J1', label: 'Base rotation', tip: 'Rotation about the vertical base axis z0.' },
  { id: 'J2', label: 'Shoulder', tip: 'Shoulder pitch (axis z1, horizontal). Positive tilts the upper arm backwards.' },
  { id: 'J3', label: 'Elbow', tip: 'Elbow pitch (axis z2, parallel to z1). Positive opens/extends the elbow.' },
  { id: 'J4', label: 'Wrist 1', tip: 'Forearm roll (axis z3, along the forearm).' },
  { id: 'J5', label: 'Wrist 2', tip: 'Wrist pitch (axis z4, perpendicular to the forearm).' },
  { id: 'J6', label: 'Wrist 3', tip: 'Tool roll (axis z5, along the tool).' },
] as const;

export const ROBOT_ASSUMPTIONS: string[] = [
  'Generic 6-axis industrial arm with a spherical wrist (axes z3, z4, z5 intersect at the wrist centre).',
  'All joints are revolute. Lengths in metres, angles in radians internally (degrees in the UI).',
  'Standard (distal) DH convention only: ^{i−1}T_i = Rz(θ_i)·Tz(d_i)·Tx(a_i)·Rx(α_i); θ_i = q_i + offset_i.',
  'World frame = base frame (z up, x forward). The visual model is built from the DH table itself, so geometry and kinematics cannot drift apart.',
  'Default zero pose (q = 0): upper arm vertical, forearm and tool point along +x; TCP = (0.67, 0, 0.85) m.',
  'RPY orientation uses fixed world axes: R = Rz(ψ)·Ry(θ)·Rx(φ), where φ is roll, θ is pitch, and ψ is yaw. The target pose is ^0T_TCP.',
  'Configured joint velocity, acceleration and optional jerk limits shape commanded motion; rigid-body forces are not modelled. Self-collision is checked on the rendered convex geometry.',
  'Collision checking uses convex envelopes of the rendered geometry (GJK distances, conservative-advancement sweeps) with a 1 mm safety margin.',
  'Joint limits and joint velocity/acceleration limits are configurable simulation assumptions for a generic arm, not specifications of a physical robot. No jerk limit is configured by default.',
  'The simulator is kinematic: masses, inertias, gravity, joint torques, actuator/motor behaviour, contact forces and friction are not modelled, so motions are kinematically (velocity/acceleration) feasible but dynamic feasibility is not checked.',
];

export function createDefaultConfig(): RobotConfig {
  const dh: DHRow[] = [
    { name: 'J1', thetaOffset: 0, d: 0.4, a: 0.1, alpha: toRad(90) },
    { name: 'J2', thetaOffset: toRad(90), d: 0, a: 0.45, alpha: 0 },
    { name: 'J3', thetaOffset: 0, d: 0, a: 0, alpha: toRad(90) },
    { name: 'J4', thetaOffset: 0, d: 0.45, a: 0, alpha: toRad(-90) },
    { name: 'J5', thetaOffset: 0, d: 0, a: 0, alpha: toRad(90) },
    { name: 'J6', thetaOffset: 0, d: 0.12, a: 0, alpha: 0 },
  ];
  const lim = (lo: number, hi: number): JointLimit => ({ min: toRad(lo), max: toRad(hi) });
  return {
    name: 'Generic 6-DOF Industrial Arm',
    description: 'Elbow-type manipulator with spherical wrist',
    dh,
    limits: [lim(-170, 170), lim(-110, 110), lim(-130, 130), lim(-180, 180), lim(-120, 120), lim(-360, 360)],
    homeAngles: [0, -35, 55, 0, -65, 0].map(toRad),
    visual: {
      baseRadius: 0.2,
      baseHeight: 0.03,
      jointRadius: [0.12, 0.085, 0.07, 0.065, 0.05, 0.04],
      jointLength: [0.16, 0.14, 0.12, 0.1, 0.1, 0.06],
      linkRadius: [0.07, 0.07, 0.055, 0.05, 0.04, 0.03],
      jointColors: ['#fbbf24', '#38bdf8', '#22c55e', '#a78bfa', '#fb7185', '#f97316'],
      linkColor: '#f97316',
      jointBodyColor: '#3f4654',
      baseColor: '#4b5563',
      metalColor: '#aeb8c6',
      rubberColor: '#111827',
      frameAxisLength: 0.12,
      // Gripper sized for the largest catalog object (100 mm sphere, MANIPULATION_OBJECT_PRESETS). The
      // J5 housing (radius 50 mm) starts d6 − 50 mm = 70 mm behind the TCP, so the palm ends at 64 mm:
      //  - jaw gap 2 · travel = 105 mm = 100 mm + 5 mm lateral clearance (was 80 mm);
      //  - gripper length 83 mm (was 70 mm) only moves the J6 stub end back so its end cap
      //    (21.6 mm radius, front at 61.4 mm) ends inside the 5 mm palm plate (VISUAL_SETTINGS ratios);
      //  - finger length 61.5 mm (was 50 mm) ends at the palm centre, as before.
      gripperCollisionLength: 0.083,
      gripperCollisionRadius: 0.05,
      gripperFingerMaxTravel: 0.0525,
      gripperFingerWidth: 0.012,
      gripperFingerLength: 0.0615,
      gripperPadThickness: 0.006,
    },
    dynamics: {
      maxVelocity: [120, 120, 150, 240, 240, 360].map(toRad),
      maxAcceleration: [300, 300, 375, 600, 600, 900].map(toRad),
    },
    singularity: JSON.parse(JSON.stringify(DEFAULT_SINGULARITY_SETTINGS)) as SingularitySettings,
    cartesian: { ...DEFAULT_CARTESIAN_SETTINGS },
    speedOverride: 1,
    environment: {
      table: { width: 2.0, depth: 1.3, height: 0.75, topThickness: 0.04, legSize: 0.07, railHeight: 0.08, railInset: 0.05 },
      mount: { backInset: ENVIRONMENT_SETTINGS.defaultBackInset, lateral: 0 },
      // Fixture objects only. Manipulable objects come from MANIPULATION_OBJECT_PRESETS (single source).
      objects: [],
      bin: { width: 0.30, depth: 0.34, wallHeight: 0.12, wallThickness: 0.012, bottomThickness: 0.012, position: [0.62, 0.55, 0] },
    },
    target: { minRadius: 0.01, maxRadius: 0.05, step: 0.005, defaultRadius: 0.02 },
  };
}

export const cloneConfig = (c: RobotConfig): RobotConfig => JSON.parse(JSON.stringify(c)) as RobotConfig;
