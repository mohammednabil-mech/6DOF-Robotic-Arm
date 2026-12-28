import { Emitter } from './Emitter';

export type LengthUnit = 'mm' | 'm';

export interface UnitSettings {
  unit: LengthUnit;
  toDisplay(metres: number): number;
  fromDisplay(value: number): number;
  label: string;
  decimals: number;
}

interface UnitsEvents { change: UnitSettings }

export class Units extends Emitter<UnitsEvents> implements UnitSettings {
  private activeUnit: LengthUnit = 'mm';

  get unit(): LengthUnit { return this.activeUnit; }
  get label(): string { return this.activeUnit; }
  get decimals(): number { return this.activeUnit === 'mm' ? 0 : 3; }

  toDisplay(metres: number): number { return this.activeUnit === 'mm' ? metres * 1000 : metres; }
  fromDisplay(value: number): number { return this.activeUnit === 'mm' ? value / 1000 : value; }

  setUnit(unit: LengthUnit): void {
    if (this.activeUnit === unit) return;
    this.activeUnit = unit;
    this.emit('change', this.snapshot());
  }

  snapshot(): UnitSettings {
    const unit = this.activeUnit;
    return {
      unit,
      label: unit,
      decimals: unit === 'mm' ? 0 : 3,
      toDisplay: (metres) => unit === 'mm' ? metres * 1000 : metres,
      fromDisplay: (value) => unit === 'mm' ? value / 1000 : value,
    };
  }
}
