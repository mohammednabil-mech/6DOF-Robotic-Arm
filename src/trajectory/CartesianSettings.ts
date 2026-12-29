import { toRad } from '../kinematics/Transformation';

export interface CartesianMotionSettings {
  maxSpeed: number;
  maxAccel: number;
  spacing: number;
  maxJointJump: number;
  positionTolerance: number;
  orientationTolerance: number;
  maxIterations: number;
  maxExtraSeeds: number;
  pointsPerFrame: number;
  leadInThreshold: number;
  startJointTolerance: number;
  defaultCircleRadius: number;
}

export const DEFAULT_CARTESIAN_SETTINGS: CartesianMotionSettings = {
  maxSpeed: 0.25,
  maxAccel: 1.0,
  spacing: 0.005,
  maxJointJump: toRad(20),
  positionTolerance: 0.0001,
  orientationTolerance: toRad(0.057),
  maxIterations: 100,
  maxExtraSeeds: 3,
  pointsPerFrame: 25,
  leadInThreshold: 0.001,
  startJointTolerance: 0.001,
  defaultCircleRadius: 0.05,
};
