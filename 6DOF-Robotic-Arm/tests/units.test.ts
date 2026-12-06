import { describe, expect, it } from 'vitest';
import { Units } from '../src/core/Units';
import { formatLength } from '../src/visualization/Dimensions';

describe('display length units', () => {
  it('defaults to millimetres and converts in both directions', () => {
    const units = new Units();
    expect(units.unit).toBe('mm');
    expect(units.toDisplay(1.25)).toBe(1250);
    expect(units.fromDisplay(1250)).toBe(1.25);
  });

  it('emits changes and converts metres without changing stored SI values', () => {
    const units = new Units();
    let changed = '';
    units.on('change', (settings) => { changed = settings.label; });
    units.setUnit('m');
    expect(changed).toBe('m');
    expect(units.toDisplay(1.25)).toBe(1.25);
    expect(units.fromDisplay(1.25)).toBe(1.25);
    expect(units.snapshot().decimals).toBe(3);
  });

  it('formats dimension lengths using the selected units', () => {
    const units = new Units();
    expect(formatLength(1.5, units)).toBe('1500 mm');
    units.setUnit('m');
    expect(formatLength(1.5, units)).toBe('1.500 m');
  });
});
