import { describe, expect, it } from 'vitest';
import { createDefaultConfig, tableCenter } from '../src/core/RobotConfig';
import {
  DEFAULT_EDUCATIONAL_GRASP_SETTINGS,
  EducationalGraspSettings,
  ManipulationObject,
  defaultManipulationObjects,
} from '../src/core/ManipulationObject';
import {
  allowedObjectDimensionRangesM,
  checkGripperCompatibility,
  manipulationObjectsOverlap,
  supportedObjectCenterZM,
  validateObjectDimensions,
  validateObjectPlacement,
  validateObjectShapeDimensions,
} from '../src/core/ManipulationValidation';

const config = createDefaultConfig();
const [tableX, tableY] = tableCenter(config.environment.table, config.environment.mount);

function defaults(settings: EducationalGraspSettings = DEFAULT_EDUCATIONAL_GRASP_SETTINGS): ManipulationObject[] {
  return defaultManipulationObjects(config, settings);
}

function objectWithSize(
  source: ManipulationObject,
  size: [number, number, number],
): ManipulationObject {
  return {
    ...source,
    size,
    allowedDimensionsM: allowedObjectDimensionRangesM(source.shape, config),
  };
}

describe('manipulation object catalog and pure validation', () => {
  it('retains the three educational defaults with stable IDs and SI dimensions', () => {
    const [cube, cylinder, sphere] = defaults();
    expect([cube.id, cylinder.id, sphere.id]).toEqual(['cube-1', 'cylinder-1', 'sphere-1']);
    expect([cube.size, cylinder.size, sphere.size]).toEqual([
      [0.06, 0.06, 0.06], [0.08, 0.08, 0.08], [0.1, 0.1, 0.1],
    ]);
    expect([cube.educationalPreset, cylinder.educationalPreset, sphere.educationalPreset]).toEqual([true, true, true]);
    expect(new Set([cube.presetId, cylinder.presetId, sphere.presetId]).size).toBe(3);
  });

  it('validates finite positive dimensions and rejects zero, negative, and non-finite values', () => {
    const cube = defaults()[0];
    for (const size of [[0, 0.06, 0.06], [-0.01, 0.06, 0.06], [NaN, 0.06, 0.06], [0.06, Infinity, 0.06]] as [number, number, number][]) {
      const validation = validateObjectDimensions(objectWithSize(cube, size), config);
      expect(validation.valid).toBe(false);
      expect(validation.issues.some((issue) => issue.code === 'invalid_dimensions')).toBe(true);
    }
  });

  it('enforces equal dimensions for cylinders and spheres', () => {
    const [cube, cylinder, sphere] = defaults();
    expect(validateObjectShapeDimensions(cube).valid).toBe(true);
    expect(validateObjectShapeDimensions({ ...cylinder, size: [0.08, 0.07, 0.08] }).issues[0].code)
      .toBe('invalid_shape_dimensions');
    expect(validateObjectShapeDimensions({ ...sphere, size: [0.1, 0.1, 0.09] }).issues[0].code)
      .toBe('invalid_shape_dimensions');
  });

  it('uses the configured 105 mm opening less the explicit 5 mm educational clearance: every catalog object fits', () => {
    const [cube, cylinder, sphere] = defaults();
    const cubeFit = checkGripperCompatibility(cube, config);
    const cylinderFit = checkGripperCompatibility(cylinder, config);
    const sphereFit = checkGripperCompatibility(sphere, config);
    expect(cubeFit.maximumGraspWidthM).toBeCloseTo(0.1);
    expect(cubeFit.compatible).toBe(true);
    expect(cylinderFit.nominalGraspWidthM).toBeCloseTo(0.08);
    expect(cylinderFit.compatible).toBe(true);
    // Pinch: palm face 59 mm − 5 mm clearance = 54 mm (the table limit, 60 − 5 mm, is 55 mm);
    // the pad strip centre sits 0.62 · 61.5 mm = 38.13 mm behind the fingertips.
    const palmFace = 0.083 * 0.74096 - (0.083 * 0.45 * 0.13387) / 2;
    const pinch = Math.min(0.055, palmFace - 0.005);
    expect(cubeFit.pinchDepthM).toBeCloseTo(pinch, 9);
    expect(cubeFit.padContactDepthBelowTopM).toBeCloseTo(pinch - 0.62 * 0.0615, 9);
    // The 100 mm sphere: 100 mm = 105 − 5 mm, and the equator (50 mm down) is reachable (palm face 59 mm).
    expect(sphereFit.nominalGraspWidthM).toBeCloseTo(0.1, 12);
    expect(sphereFit.compatible).toBe(true);
    expect(sphereFit.issues).toEqual([]);
  });

  it('still rejects a cylinder wider than the usable opening', () => {
    const [, cylinder] = defaults();
    const wide = objectWithSize(cylinder, [0.11, 0.11, 0.08]);
    const fit = checkGripperCompatibility(wide, config);
    expect(fit.compatible).toBe(false);
    expect(fit.issues[0].code).toBe('gripper_width_exceeded');
  });

  it('exposes explicit derived dimension ranges and accepts a narrower cylinder', () => {
    const [cube, cylinder, sphere] = defaults();
    expect(cube.allowedDimensionsM.x.maxInclusiveM).toBeCloseTo(0.1);
    // Height must exceed the 5 mm fingertip clearance; a sphere needs D ≤ 100 mm (opening) and its
    // equator within reach (R ≤ 59 − 5 mm, i.e. D ≤ 108 mm), so D ≤ 100 mm.
    expect(cube.allowedDimensionsM.z.minExclusiveM).toBeCloseTo(0.005, 12);
    expect(cube.allowedDimensionsM.z.maxInclusiveM).toBeNull();
    expect(sphere.allowedDimensionsM.x.minExclusiveM).toBeCloseTo(0.01, 12);
    expect(sphere.allowedDimensionsM.x.maxInclusiveM).toBeCloseTo(0.1, 9);
    const narrowerCylinder = objectWithSize(cylinder, [0.07, 0.07, 0.08]);
    expect(validateObjectDimensions(narrowerCylinder, config).valid).toBe(true);
  });

  it('allows an explicit alternate educational clearance without changing gripper geometry', () => {
    const settings = { ...DEFAULT_EDUCATIONAL_GRASP_SETTINGS, totalGeometricClearanceM: 0.01 };
    const cylinder = defaults(settings)[1];
    const fit = checkGripperCompatibility(cylinder, config, settings);
    expect(fit.maximumGraspWidthM).toBeCloseTo(0.095);
    expect(fit.compatible).toBe(true);
    const wider = objectWithSize(cylinder, [0.097, 0.097, 0.08]);
    expect(checkGripperCompatibility(wider, config, settings).compatible).toBe(false);
    const narrower = objectWithSize(cylinder, [0.07, 0.07, 0.08]);
    narrower.allowedDimensionsM = allowedObjectDimensionRangesM(cylinder.shape, config, settings);
    expect(validateObjectDimensions(narrower, config, settings).valid).toBe(true);
  });

  it('computes supported center heights for the existing box, cylinder, and sphere dimensions', () => {
    const [cube, cylinder, sphere] = defaults();
    expect(supportedObjectCenterZM(cube.size[2])).toBeCloseTo(0.03);
    expect(supportedObjectCenterZM(cylinder.size[2])).toBeCloseTo(0.04);
    expect(supportedObjectCenterZM(sphere.size[2])).toBeCloseTo(0.05);
    expect(supportedObjectCenterZM(0)).toBeNull();
  });

  it('accepts complete footprints exactly at all four table edges', () => {
    const [cube] = defaults();
    const hx = cube.size[0] / 2, hy = cube.size[1] / 2;
    const xMin = tableX - config.environment.table.depth / 2 + hx;
    const xMax = tableX + config.environment.table.depth / 2 - hx;
    const yMin = tableY - config.environment.table.width / 2 + hy;
    const yMax = tableY + config.environment.table.width / 2 - hy;
    for (const position of [
      [xMin, tableY, 0.03], [xMax, tableY, 0.03],
      [tableX, yMin, 0.03], [tableX, yMax, 0.03],
    ] as [number, number, number][]) {
      const candidate = { ...cube, position };
      expect(validateObjectPlacement(candidate, [], config.environment, config).valid).toBe(true);
    }
  });

  it('rejects a center inside the tabletop when the full footprint crosses an edge', () => {
    const [cube] = defaults();
    const candidate = { ...cube, position: [tableX - config.environment.table.depth / 2 + 0.01, tableY, 0.03] as [number, number, number] };
    expect(candidate.position[0]).toBeGreaterThan(tableX - config.environment.table.depth / 2);
    expect(validateObjectPlacement(candidate, [], config.environment, config).issues.map((issue) => issue.code))
      .toContain('object_outside_table');
  });

  it('rejects unsupported heights and positions outside the table', () => {
    const [cube] = defaults();
    const floating = { ...cube, position: [tableX, tableY, 0.04] as [number, number, number] };
    expect(validateObjectPlacement(floating, [], config.environment, config).issues.map((issue) => issue.code))
      .toContain('object_not_supported');
    const outside = { ...cube, position: [tableX + 5, tableY, 0.03] as [number, number, number] };
    expect(validateObjectPlacement(outside, [], config.environment, config).issues.map((issue) => issue.code))
      .toContain('object_outside_table');
  });

  it('detects box, circle, and mixed footprint overlap while allowing tangency and separation', () => {
    const [cube, cylinder, sphere] = defaults();
    const touchingCube = { ...cube, position: [cube.position[0] + cube.size[0], cube.position[1], cube.position[2]] as [number, number, number] };
    expect(manipulationObjectsOverlap(cube, touchingCube)).toBe(false);
    const overlappingCube = { ...touchingCube, id: 'cube-other', position: [cube.position[0] + 0.05, cube.position[1], cube.position[2]] as [number, number, number] };
    expect(manipulationObjectsOverlap(cube, overlappingCube)).toBe(true);
    const overlappingCircle = { ...cylinder, position: [sphere.position[0] + 0.08, sphere.position[1], cylinder.position[2]] as [number, number, number] };
    expect(manipulationObjectsOverlap(sphere, overlappingCircle)).toBe(true);
    const separatedCircle = { ...cylinder, position: [sphere.position[0] + 0.2, sphere.position[1], cylinder.position[2]] as [number, number, number] };
    expect(manipulationObjectsOverlap(sphere, separatedCircle)).toBe(false);
    const circleNearBox = { ...cylinder, position: [cube.position[0] + 0.06, cube.position[1], cylinder.position[2]] as [number, number, number] };
    expect(manipulationObjectsOverlap(cube, circleNearBox)).toBe(true);
  });

  it('excludes the candidate itself and held objects from tabletop overlap checks', () => {
    const [cube, cylinder] = defaults();
    const sameId = { ...cube };
    expect(validateObjectPlacement(cube, [cube, sameId], config.environment, config).issues)
      .not.toContainEqual(expect.objectContaining({ code: 'overlapping_object' }));
    const heldAtSamePosition = { ...cylinder, position: [...cube.position] as [number, number, number], grasped: true };
    expect(manipulationObjectsOverlap(cube, heldAtSamePosition)).toBe(false);
    expect(validateObjectPlacement(cube, [heldAtSamePosition], config.environment, config).issues)
      .not.toContainEqual(expect.objectContaining({ code: 'overlapping_object' }));
  });

  it('rejects overlapping placements against other unheld objects', () => {
    const [cube, cylinder] = defaults();
    const overlapping = { ...cylinder, position: [...cube.position] as [number, number, number] };
    expect(validateObjectPlacement(cube, [overlapping], config.environment, config).issues)
      .toContainEqual(expect.objectContaining({ code: 'overlapping_object', otherObjectId: cylinder.id }));
  });

  it('does not mutate object, other-object, or environment inputs while validating', () => {
    const [cube, cylinder] = defaults();
    const candidate = { ...cube, size: [...cube.size] as [number, number, number], position: [...cube.position] as [number, number, number] };
    const environment = structuredClone(config.environment);
    const before = structuredClone({ candidate, cylinder, environment });
    validateObjectPlacement(candidate, [cylinder], environment, config);
    expect({ candidate, cylinder, environment }).toEqual(before);
  });

  it('reports malformed settings and non-finite positions with specific reason codes', () => {
    const [cube] = defaults();
    const malformed = { ...cube, position: [NaN, 0, 0.03] as [number, number, number] };
    expect(validateObjectPlacement(malformed, [], config.environment, config).issues[0].code)
      .toBe('invalid_position');
    const noClearanceRoom = { ...DEFAULT_EDUCATIONAL_GRASP_SETTINGS, totalGeometricClearanceM: 1 };
    expect(checkGripperCompatibility(cube, config, noClearanceRoom).issues[0].code)
      .toBe('invalid_gripper_settings');
  });
});
