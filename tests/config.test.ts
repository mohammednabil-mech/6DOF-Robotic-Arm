import { describe, expect, it } from 'vitest';
import { cloneConfig, createDefaultConfig, mountPreset, tableCenter, validateEnvironmentConfig } from '../src/core/RobotConfig';
import { ViewState } from '../src/components/ViewState';

describe('environment configuration', () => {
  it('creates the specified workbench and back-centre mount defaults', () => {
    const config = createDefaultConfig();
    expect(config.environment).toEqual({
      table: { width: 2, depth: 1.3, height: 0.75, topThickness: 0.04, legSize: 0.07, railHeight: 0.08, railInset: 0.05 },
      mount: { backInset: 0.3, lateral: 0 },
      objects: [],
      bin: { width: 0.3, depth: 0.34, wallHeight: 0.12, wallThickness: 0.012, bottomThickness: 0.012, position: [0.62, 0.55, 0] },
    });
    expect(config.target).toEqual({ minRadius: 0.01, maxRadius: 0.05, step: 0.005, defaultRadius: 0.02 });
    const [tableX, tableY] = tableCenter(config.environment.table, config.environment.mount);
    expect(tableX).toBeCloseTo(0.35);
    expect(tableY).toBe(0);
  });

  it('deep-clones environment settings', () => {
    const original = createDefaultConfig();
    original.environment.objects.push({
      id: 'test-box', shape: 'box', size: [0.1, 0.2, 0.3], position: [0.4, 0.5, 0.6], color: '#ffffff',
    });
    original.cartesian.spacing = 0.007;
    const copy = cloneConfig(original);
    copy.environment.table.depth = 1.5;
    copy.environment.mount.backInset = 0.4;
    copy.environment.objects[0].size[0] = 0.5;
    copy.cartesian.spacing = 0.01;
    copy.target.defaultRadius = 0.03;
    copy.singularity.thresholds.warningMuFull = 0.01;
    expect(original.environment.table.depth).toBe(1.3);
    expect(original.environment.mount.backInset).toBe(0.3);
    expect(original.environment.objects[0].size[0]).toBe(0.1);
    expect(original.cartesian.spacing).toBe(0.007);
    expect(original.target.defaultRadius).toBe(0.02);
    expect(original.singularity.thresholds.warningMuFull).not.toBe(0.01);
  });

  it('provides mount presets and rejects a base plate that extends beyond the tabletop', () => {
    const config = createDefaultConfig();
    const { table } = config.environment;
    expect(mountPreset('back-center', table)).toEqual({ backInset: 0.3, lateral: 0 });
    expect(mountPreset('back-left', table)).toEqual({ backInset: 0.3, lateral: 0.5 });
    expect(mountPreset('back-right', table)).toEqual({ backInset: 0.3, lateral: -0.5 });
    expect(mountPreset('center', table)).toEqual({ backInset: 0.65, lateral: 0 });
    expect(validateEnvironmentConfig(config.environment, config.visual.baseRadius)).toBeNull();

    const tooNearBack = { ...config.environment, mount: { backInset: 0.2, lateral: 0 } };
    expect(validateEnvironmentConfig(tooNearBack, config.visual.baseRadius)).toContain('base plate must stay fully on the tabletop');
    const tooFarSide = { ...config.environment, mount: { backInset: 0.3, lateral: 0.8 } };
    expect(validateEnvironmentConfig(tooFarSide, config.visual.baseRadius)).toContain('lateral offset');
  });

  it('validates table dimensions against the supported controls', () => {
    const config = createDefaultConfig();
    const invalid = { ...config.environment, table: { ...config.environment.table, width: 1.1 } };
    expect(validateEnvironmentConfig(invalid, config.visual.baseRadius)).toContain('Table width');
  });

  it('shows the table by default while keeping dimension overlays hidden', () => {
    const view = new ViewState();
    expect(view.get('table')).toBe(true);
    expect(view.get('tableDims')).toBe(false);
    expect(view.get('robotDims')).toBe(false);
  });
});
