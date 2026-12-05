import { DHRow } from '../kinematics/DHParameters';
import { JointLimit } from '../kinematics/Limits';
import { toRad } from '../kinematics/Transformation';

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
  frameAxisLength: number;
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
  'Zero pose (q = 0): upper arm vertical, forearm and tool pointing along +x. TCP = (0.67, 0, 0.85) m.',
  'RPY orientation uses fixed world axes: R = Rz(ψ)·Ry(θ)·Rx(φ), where φ is roll, θ is pitch, and ψ is yaw. The target pose is ^0T_TCP.',
  'Link masses, dynamics, collisions and self-collision are NOT modelled.',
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
      jointColors: ['#3f4654', '#3f4654', '#3f4654', '#3f4654', '#3f4654', '#3f4654'],
      linkColor: '#f97316',
      jointBodyColor: '#3f4654',
      baseColor: '#4b5563',
      frameAxisLength: 0.12,
    },
  };
}

export const cloneConfig = (c: RobotConfig): RobotConfig => JSON.parse(JSON.stringify(c)) as RobotConfig;
