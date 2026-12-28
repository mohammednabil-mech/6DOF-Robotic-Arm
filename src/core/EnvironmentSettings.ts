export const ENVIRONMENT_SETTINGS = {
  millimetresPerMetre: 1000,
  dimensionInputStepMillimetres: 10,
  geometryTolerance: 1e-9,
  basePlateMargin: 0.05,
  defaultBackInset: 0.30,
  lateralPresetOffset: 0.5,
  tableLimits: {
    width: { min: 1.2, max: 3.0 },
    depth: { min: 0.8, max: 2.0 },
    height: { min: 0.5, max: 1.0 },
  },
} as const;
