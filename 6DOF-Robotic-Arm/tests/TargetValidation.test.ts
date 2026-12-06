import { describe, expect, it } from 'vitest';
import { createDefaultConfig, mountPreset, MountPresetName, tableCenter } from '../src/core/RobotConfig';
import { Simulation } from '../src/core/Simulation';
import { computeTargetError, presetPositions, validateTargetPosition } from '../src/core/TargetValidation';
import { Units } from '../src/core/Units';
import { WorkspaceSamples } from '../src/kinematics/WorkspaceSampler';
import { Vec3 } from '../src/kinematics/Transformation';

const config = createDefaultConfig();
const validate = (position: Vec3, radius = config.target.defaultRadius) =>
  validateTargetPosition(position, radius, { config });

describe('target geometry validation', () => {
  it('rejects non-finite target coordinates', () => {
    expect(validate([Number.NaN, 0, 0]).reasons.join(' ')).toContain('finite coordinates');
  });

  it('rejects a target beyond the geometric reach bound', () => {
    expect(validate([2, 0, 1]).reasons.join(' ')).toContain('Reach limit');
  });

  it('rejects intersection with the tabletop', () => {
    expect(validate([0.4, 0, 0.005]).reasons.join(' ')).toContain('table top collision');
  });

  it('rejects intersection with a table leg', () => {
    const { table, mount } = config.environment;
    const [cx, cy] = tableCenter(table, mount);
    const legX = cx + table.depth / 2 - table.legSize / 2;
    const legY = cy + table.width / 2 - table.legSize / 2;
    expect(validate([legX, legY, -0.3]).reasons.join(' ')).toContain('table leg collision');
  });

  it('rejects intersection with a configured work object', () => {
    const objectConfig = createDefaultConfig();
    objectConfig.environment.objects.push({
      id: 'target-obstacle', shape: 'box', size: [0.1, 0.1, 0.1], position: [0.55, 0, 0.12], color: '#888888',
    });
    const result = validateTargetPosition([0.55, 0, 0.12], config.target.defaultRadius, { config: objectConfig });
    expect(result.reasons.join(' ')).toContain('work object target-obstacle collision');
  });

  it('rejects intersection with the floor', () => {
    expect(validate([0, 0, -0.74]).reasons.join(' ')).toContain('Floor collision');
  });

  it('rejects overlap with the robot base keep-out cylinder', () => {
    expect(validate([0, 0, 0.02]).reasons.join(' ')).toContain('Robot base keep-out');
  });

  it('rejects an invalid radius and a resize that intersects the tabletop', () => {
    expect(validate([0.3, 0, 0.02], 0.06).reasons.join(' ')).toContain('Target radius');
    expect(validate([0.3, 0, 0.02], 0.05).reasons.join(' ')).toContain('table top collision');
    expect(validate([0.55, 0, 0.02], 0.02).accepted).toBe(true);
    expect(validate([0.55, 0, 0.02], 0.05).accepted).toBe(false);
  });

  it('provides the specified default presets and keeps them clear of environment geometry for every mount preset', () => {
    const presets = presetPositions(config);
    expect(presets.find((preset) => preset.id === 'front')).toMatchObject({
      label: 'Front centre', position: [0.55, 0, config.target.defaultRadius],
    });
    expect(presets.find((preset) => preset.id === 'left-pick-zone')?.position).toEqual([0.55, 0.5, 0.02]);
    expect(presets.find((preset) => preset.id === 'right-place-zone')?.position).toEqual([0.55, -0.5, 0.02]);
    expect(presets.find((preset) => preset.id === 'near-left')?.position).toEqual([0.35, 0.3, 0.02]);
    expect(presets.find((preset) => preset.id === 'near-right')?.position).toEqual([0.35, -0.3, 0.02]);

    const mounts: MountPresetName[] = ['back-center', 'back-left', 'back-right', 'center'];
    for (const mount of mounts) {
      const mountConfig = createDefaultConfig();
      mountConfig.environment.mount = mountPreset(mount, mountConfig.environment.table);
      for (const preset of presetPositions(mountConfig)) {
        const result = validateTargetPosition(preset.position, mountConfig.target.defaultRadius, { config: mountConfig });
        expect(result.reasons.filter((reason) => !reason.startsWith('Reach limit')), `${mount}: ${preset.label}`)
          .toEqual([]);
      }
    }
  });

  it('initializes the shared simulation target at the robot-front preset', () => {
    const sim = new Simulation(config);
    const front = presetPositions(config).find((preset) => preset.id === 'front');
    expect(sim.ikTarget.position).toEqual(front?.position);
  });

  it('keeps robot-relative presets anchored to the base when the mount is offset', () => {
    const offsetConfig = createDefaultConfig();
    offsetConfig.environment.mount = { backInset: 0.4, lateral: -0.05 };
    const presets = presetPositions(offsetConfig);
    expect(presets.find((preset) => preset.id === 'front')?.position).toEqual([0.55, 0, 0.02]);
    expect(presets.find((preset) => preset.id === 'above-base')?.position[0]).toBe(0);
    expect(presets.find((preset) => preset.id === 'table-centre')?.position.slice(0, 2)).toEqual([0.25, 0.05]);
  });

  it('adds sampled-workspace notes without rejecting a geometrically valid target', () => {
    const workspace: WorkspaceSamples = {
      points: new Float32Array([0.4, 0, 0.02]),
      count: 1,
      voxelSize: 0.08,
      occupied: new Set(),
      minRadius: 0,
      maxRadius: 1,
      bounds: { min: [-0.5, -0.5, -0.5], max: [0.5, 0.5, 0.5] },
    };
    const result = validateTargetPosition([0.28, 0, 0.02], config.target.defaultRadius, { config, workspace });
    expect(result.accepted).toBe(true);
    expect(result.notes.some((note) => note.includes('sampled workspace point'))).toBe(true);
    expect(result.notes.some((note) => note.includes('run IK'))).toBe(true);
  });

  it('reports the current display unit in geometric-limit messages', () => {
    const units = new Units();
    units.setUnit('m');
    const result = validateTargetPosition([0, 0, 0.02], 0.06, { config, units });
    expect(result.reasons.join(' ')).toContain('0.010 m');
    expect(result.reasons.join(' ')).toContain('0.050 m');
  });
});

describe('target error calculation', () => {
  it('returns target-minus-TCP vector and Euclidean distance', () => {
    expect(computeTargetError([1, 2, 3], [4, 6, 3])).toEqual({ delta: [3, 4, 0], magnitude: 5 });
  });
});
