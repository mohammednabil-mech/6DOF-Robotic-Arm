export interface SingularityThresholds {
  warningMuFull: number;
  nearMuFull: number;
  singularMuFull: number;
  warningWristAngle: number;
  nearWristAngle: number;
  singularWristAngle: number;
  warningElbowAngle: number;
  nearElbowAngle: number;
  singularElbowAngle: number;
  warningShoulderDistance: number;
  nearShoulderDistance: number;
  singularShoulderDistance: number;
}

export interface SingularitySettings {
  /** Null derives the scale as half of the DH reach bound. */
  characteristicLength: number | null;
  structureTolerance: number;
  thresholds: SingularityThresholds;
  ellipsoidDisplayRadius: number;
  ellipsoidMinimumRadius: number;
  ellipsoidOpacity: number;
  ellipsoidHealthyColor: string;
  ellipsoidSingularColor: string;
  angularEllipsoidColor: string;
  ellipsoidSegments: number;
  defaultToolSpeed: number;
  plotWindowSeconds: number;
  histogramBins: number;
}

export const DEFAULT_SINGULARITY_SETTINGS: SingularitySettings = {
  characteristicLength: null,
  structureTolerance: 1e-7,
  thresholds: {
    warningMuFull: 0.0005,
    nearMuFull: 0.0001,
    singularMuFull: 0.000001,
    warningWristAngle: 0.02,
    nearWristAngle: 0.006,
    singularWristAngle: 0.001,
    warningElbowAngle: 0.02,
    nearElbowAngle: 0.006,
    singularElbowAngle: 0.001,
    warningShoulderDistance: 0.01,
    nearShoulderDistance: 0.003,
    singularShoulderDistance: 0.001,
  },
  ellipsoidDisplayRadius: 0.15,
  ellipsoidMinimumRadius: 0.001,
  ellipsoidOpacity: 0.32,
  ellipsoidHealthyColor: '#22c55e',
  ellipsoidSingularColor: '#ef4444',
  angularEllipsoidColor: '#0ea5e9',
  ellipsoidSegments: 24,
  defaultToolSpeed: 0.1,
  plotWindowSeconds: 10,
  histogramBins: 10,
};
