import { Simulation } from '../core/Simulation';
import { Units } from '../core/Units';
import { CartesianOrientationMode, createArcPath, createHorizontalCirclePath, createLinePath } from '../trajectory/CartesianPath';
import { CartesianPlanner } from '../trajectory/CartesianPlanner';
import { CartesianMotionSettings } from '../trajectory/CartesianSettings';
import { rpyToRotation, toDeg } from '../kinematics/Transformation';
import { fmt, h, numberField, tip } from './dom';

type PointName = 'start' | 'via' | 'end' | 'center';

const TYPES = ['line', 'arc', 'circle'] as const;
type PathType = typeof TYPES[number];

export class CartesianPanel {
  readonly element: HTMLElement;
  readonly showComparison: HTMLInputElement;
  readonly showSamples: HTMLInputElement;
  private readonly pathType: HTMLSelectElement;
  private readonly orientation: HTMLSelectElement;
  private readonly points: Record<PointName, HTMLInputElement[]>;
  private readonly pointGroups: Record<PointName, HTMLElement>;
  private readonly radius: HTMLInputElement;
  private readonly speed: HTMLInputElement;
  private readonly acceleration: HTMLInputElement;
  private readonly spacing: HTMLInputElement;
  private readonly fullCircle: HTMLInputElement;
  private readonly progress: HTMLProgressElement;
  private readonly status: HTMLElement;
  private readonly report: HTMLElement;
  private readonly error: HTMLElement;
  private readonly coordinateUnits: HTMLElement[] = [];
  private readonly rateUnits: HTMLElement[] = [];
  private currentUnit: 'mm' | 'm';
  constructor(
    private readonly sim: Simulation,
    private readonly units: Units,
    private readonly onViewOptions: (showComparison: boolean, showSamples: boolean) => void = () => {},
  ) {
    this.currentUnit = units.unit;
    this.pathType = h('select', { class: 'sel', 'aria-label': 'Cartesian path type' },
      h('option', { value: 'line' }, 'Line'),
      h('option', { value: 'arc' }, 'Circle by 3 points'),
      h('option', { value: 'circle' }, 'Horizontal circle'));
    this.orientation = h('select', { class: 'sel', 'aria-label': 'Orientation mode' },
      h('option', { value: 'hold' }, 'Hold current orientation'),
      h('option', { value: 'interpolate' }, 'Interpolate to target orientation'),
      h('option', { value: 'tangent' }, 'Tool X along circle tangent'),
      h('option', { value: 'free' }, 'Position only (free orientation)'));
    this.points = {
      start: this.createPointFields('start'),
      via: this.createPointFields('via'),
      end: this.createPointFields('end'),
      center: this.createPointFields('center'),
    };
    this.pointGroups = {
      start: this.pointGroup('Start', this.points.start),
      via: this.pointGroup('Via', this.points.via),
      end: this.pointGroup('End', this.points.end),
      center: this.pointGroup('Centre', this.points.center),
    };
    this.radius = numberField({ value: units.toDisplay(sim.config.cartesian.defaultCircleRadius), min: 0, step: units.unit === 'mm' ? 1 : 0.001 });
    this.speed = numberField({ value: units.toDisplay(sim.config.cartesian.maxSpeed), min: 0, step: units.unit === 'mm' ? 10 : 0.01 });
    this.acceleration = numberField({ value: units.toDisplay(sim.config.cartesian.maxAccel), min: 0, step: units.unit === 'mm' ? 10 : 0.01 });
    this.spacing = numberField({ value: units.toDisplay(sim.config.cartesian.spacing), min: 0, step: units.unit === 'mm' ? 1 : 0.001 });
    this.fullCircle = h('input', { type: 'checkbox' });
    this.showComparison = h('input', { type: 'checkbox' });
    this.showSamples = h('input', { type: 'checkbox' });
    this.progress = h('progress', { max: 1, value: 0, class: 'cartesian-progress' });
    this.status = h('div', { class: 'cartesian-status', role: 'status', 'aria-live': 'polite' }, 'Define a path and select Plan.');
    this.report = h('div', { class: 'cartesian-report' });
    this.error = h('div', { class: 'field-error' });

    const coordinateUnit = (text: string) => {
      const el = h('span', { class: 'unit' }, text);
      this.coordinateUnits.push(el);
      return el;
    };
    const rateUnit = (text: string) => {
      const el = h('span', { class: 'unit' }, text);
      this.rateUnits.push(el);
      return el;
    };
    this.element = h('section', { class: 'card cartesian-panel', 'data-feature-id': 'panel:cartesian' },
      h('h3', {}, 'Cartesian motion', tip('Plan a tool path by solving inverse kinematics continuously along it.')),
      h('div', { class: 'cartesian-field' }, h('label', {}, 'Path'), this.pathType),
      this.pointGroups.start, this.pointGroups.via, this.pointGroups.end, this.pointGroups.center,
      h('div', { class: 'cartesian-field cartesian-radius' },
        h('label', {}, 'Circle radius'), this.radius, coordinateUnit(units.unit)),
      h('label', { class: 'check' }, this.fullCircle, ' Full circle for three-point arc'),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn small', type: 'button', onclick: () => this.setPointFromCurrent() }, 'Use current TCP'),
        h('button', { class: 'btn small', type: 'button', onclick: () => this.setPointFromTarget() }, 'Use target ball')),
      h('div', { class: 'cartesian-field' }, h('label', {}, 'Orientation'), this.orientation),
      h('div', { class: 'cartesian-field' }, h('label', {}, 'TCP speed'), this.speed, rateUnit(`${units.unit}/s`)),
      h('div', { class: 'cartesian-field' }, h('label', {}, 'TCP acceleration'), this.acceleration, rateUnit(`${units.unit}/s²`)),
      h('div', { class: 'cartesian-field' }, h('label', {}, 'Sample spacing'), this.spacing, coordinateUnit(units.unit)),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn primary', type: 'button', onclick: () => this.plan() }, 'Plan'),
        h('button', { class: 'btn', type: 'button', onclick: () => sim.cancelCartesianPlan() }, 'Cancel'),
        h('button', { class: 'btn', type: 'button', onclick: () => this.play() }, 'Play'),
        h('button', { class: 'btn', type: 'button', onclick: () => sim.pauseCartesian() }, 'Pause'),
        h('button', { class: 'btn', type: 'button', onclick: () => sim.resumeCartesian() }, 'Resume'),
        h('button', { class: 'btn', type: 'button', onclick: () => sim.resetCartesian() }, 'Reset'),
        h('button', { class: 'btn', type: 'button', onclick: () => sim.clearCartesianPlan() }, 'Clear')),
      this.progress,
      this.status,
      h('label', { class: 'check' }, this.showComparison, ' Compare with joint-space move'),
      h('label', { class: 'check' }, this.showSamples, ' Show sample points'),
      h('div', { class: 'cartesian-hint' },
        h('p', { lang: 'en' }, 'A straight line in Cartesian space is generally curved when the joints interpolate linearly.'),
      ),
      h('p', { class: 'muted small' }, 'Solid line: ideal tool path. Gradient line: FK path from solved joint samples.'),
      this.report,
      this.error);

    this.pathType.addEventListener('change', () => this.updatePathFields());
    this.orientation.addEventListener('change', () => this.updateOrientationFields());
    this.fullCircle.addEventListener('change', () => this.updateOrientationFields());
    this.showComparison.addEventListener('change', () => this.onViewOptions(this.showComparison.checked, this.showSamples.checked));
    this.showSamples.addEventListener('change', () => this.onViewOptions(this.showComparison.checked, this.showSamples.checked));
    sim.on('cartesian', (planner) => this.refresh(planner));
    sim.on('config', () => this.refresh(sim.cartesianPlan));
    units.on('change', () => this.refreshUnits());
    this.updatePathFields();
    this.updateOrientationFields();
  }

  private createPointFields(_name: PointName): HTMLInputElement[] {
    return [0, 1, 2].map((axis) => numberField({
      value: 0,
      step: this.units.unit === 'mm' ? 1 : 0.001,
      title: ['X', 'Y', 'Z'][axis],
    }));
  }

  private pointGroup(label: string, fields: HTMLInputElement[]): HTMLElement {
    return h('fieldset', { class: 'cartesian-point' },
      h('legend', {}, label),
      ...fields.map((field, axis) => h('div', { class: 'cartesian-axis' },
        h('label', {}, ['X', 'Y', 'Z'][axis]), field, this.makeCoordinateUnit())));
  }

  private makeCoordinateUnit(): HTMLElement {
    const el = h('span', { class: 'unit' }, this.units.unit);
    this.coordinateUnits.push(el);
    return el;
  }

  private updatePathFields(): void {
    const type = this.pathType.value as PathType;
    this.pointGroups.start.hidden = type === 'circle';
    this.pointGroups.via.hidden = type !== 'arc';
    this.pointGroups.end.hidden = type === 'circle';
    this.pointGroups.center.hidden = type !== 'circle';
    this.element.querySelector('.cartesian-radius')?.toggleAttribute('hidden', type !== 'circle');
    this.fullCircle.parentElement?.toggleAttribute('hidden', type !== 'arc');
    this.updateOrientationFields();
  }

  private updateOrientationFields(): void {
    const tangentAllowed = this.pathType.value !== 'line';
    const tangentOption = this.orientation.querySelector<HTMLOptionElement>('option[value="tangent"]');
    if (tangentOption) tangentOption.disabled = !tangentAllowed;
    if (!tangentAllowed && this.orientation.value === 'tangent') this.orientation.value = 'hold';
  }

  private readPoint(name: PointName): [number, number, number] {
    const result = this.points[name].map((field) => this.units.fromDisplay(Number.parseFloat(field.value)));
    if (result.some((value) => !Number.isFinite(value))) throw new RangeError(`${name} point coordinates must be finite.`);
    return result as [number, number, number];
  }

  private writePoint(name: PointName, point: readonly number[]): void {
    this.points[name].forEach((field, axis) => {
      field.value = fmt(this.units.toDisplay(point[axis]), this.units.unit === 'mm' ? 1 : 4);
    });
  }

  private setPointFromCurrent(): void {
    const name: PointName = this.pathType.value === 'circle' ? 'center' : 'start';
    this.writePoint(name, this.sim.fk.position);
  }

  private setPointFromTarget(): void {
    const name: PointName = this.pathType.value === 'circle' ? 'center' : 'end';
    this.writePoint(name, this.sim.ikTarget.position);
  }

  private readSettings(): CartesianMotionSettings {
    const settings = { ...this.sim.config.cartesian };
    settings.maxSpeed = this.units.fromDisplay(Number.parseFloat(this.speed.value));
    settings.maxAccel = this.units.fromDisplay(Number.parseFloat(this.acceleration.value));
    settings.spacing = this.units.fromDisplay(Number.parseFloat(this.spacing.value));
    if ([settings.maxSpeed, settings.maxAccel, settings.spacing].some((value) => !Number.isFinite(value) || value <= 0)) {
      throw new RangeError('Speed, acceleration and sample spacing must be positive finite values.');
    }
    return settings;
  }

  private buildPath() {
    const orientationMode = this.orientation.value as CartesianOrientationMode;
    const startRotation = rpyToRotation(this.sim.fk.rpy);
    const options = {
      orientationMode,
      startRotation,
      endRotation: rpyToRotation(this.sim.ikTarget.rpy),
      currentPose: { position: this.sim.fk.position, rotation: startRotation },
      leadInThreshold: this.sim.config.cartesian.leadInThreshold,
    };
    if (this.pathType.value === 'line') {
      return createLinePath(this.readPoint('start'), this.readPoint('end'), options);
    }
    if (this.pathType.value === 'arc') {
      return createArcPath(this.readPoint('start'), this.readPoint('via'), this.readPoint('end'), {
        ...options,
        fullCircle: this.fullCircle.checked,
      });
    }
    const radius = this.units.fromDisplay(Number.parseFloat(this.radius.value));
    if (!Number.isFinite(radius) || radius <= 0) throw new RangeError('Circle radius must be positive and finite.');
    return createHorizontalCirclePath(this.readPoint('center'), radius, options);
  }

  private plan(): void {
    this.error.textContent = '';
    try {
      const settings = this.readSettings();
      const path = this.buildPath();
      this.sim.planCartesian(path, settings);
    } catch (error) {
      this.error.textContent = error instanceof Error ? error.message : 'Cartesian path settings are invalid.';
    }
  }

  private play(): void {
    const planner = this.sim.cartesianPlan;
    if (planner?.hasSingularityWarning &&
        !window.confirm('This path contains near-singular configurations. Play it anyway?')) return;
    this.sim.playCartesian();
  }

  private refresh(planner: CartesianPlanner | null): void {
    const playback = this.sim.cartesianPlaybackState;
    this.progress.value = playback?.progress ?? planner?.progress ?? 0;
    this.status.className = `cartesian-status status-${planner?.status ?? 'idle'}`;
    if (!planner) {
      this.status.textContent = 'Define a path and select Plan.';
      this.report.replaceChildren();
    } else if (planner.failureIndex !== null) {
      const percent = planner.totalSamples > 1 ? planner.failureIndex / (planner.totalSamples - 1) * 100 : 0;
      const point = planner.failurePoint?.map((value) => fmt(this.units.toDisplay(value), this.units.unit === 'mm' ? 1 : 4)).join(', ');
      const headline = planner.status === 'collision'
        ? 'Collision detected'
        : planner.status === 'limits'
          ? 'Joint limits blocked the path'
          : `IK failed (${planner.status})`;
      this.status.textContent = `${headline} at ${fmt(percent, 1)}% near (${point} ${this.units.unit}): ${planner.failureMessage ?? 'No further detail available.'}`;
      this.renderQuality(planner);
    } else {
      this.status.textContent = planner.status === 'planning'
        ? `Planning ${Math.round(planner.progress * 100)}% (${planner.processedSamples}/${planner.totalSamples} samples)`
        : playback?.state === 'playing'
          ? `Cartesian path playing (${Math.round(playback.progress * 100)}%)`
          : playback?.state === 'paused'
            ? `Cartesian path paused (${Math.round(playback.progress * 100)}%)`
            : playback?.state === 'finished'
              ? 'Cartesian path finished.'
              : planner.status === 'ok'
                ? 'Plan complete. Playback starts from the same joint pose used for planning.'
                : planner.failureMessage ?? `Plan ${planner.status}.`;
      this.renderQuality(planner);
    }
    this.onViewOptions(this.showComparison.checked, this.showSamples.checked);
  }

  private renderQuality(planner: CartesianPlanner): void {
    const quality = planner.quality;
    if (!quality) {
      this.report.replaceChildren();
      return;
    }
    const rows: Array<[string, string]> = [
      ['Maximum IK position residual', `${fmt(this.units.toDisplay(quality.maxIkPositionError), 4)} ${this.units.unit}`],
      ['Maximum IK orientation residual', `${fmt(toDeg(quality.maxIkOrientationError), 4)}°`],
      ['Maximum path deviation at segment midpoints', `${fmt(this.units.toDisplay(quality.maxPathDeviation), 4)} ${this.units.unit}`],
      ['Maximum per-sample joint jump', `${fmt(toDeg(quality.maxJointJump), 3)}°`],
      ['Minimum full-Jacobian μ', `${fmt(quality.minMu, 7)} at sample ${quality.indexOfMinMu}`],
      ['Total duration', quality.totalDuration === null ? '—' : `${fmt(quality.totalDuration, 3)} s`],
    ];
    this.report.replaceChildren(
      h('h4', {}, 'Path quality report'),
      h('p', { class: 'muted small' },
        `Segments: ${planner.path.segments.map((segment) => segment.label).join(' -> ')}` +
        (planner.path.leadInLength > 0
          ? ` (lead-in ${fmt(this.units.toDisplay(planner.path.leadInLength), 2)} ${this.units.unit})`
          : '')),
      h('dl', { class: 'cartesian-metrics' }, ...rows.flatMap(([label, value]) => [
        h('dt', {}, label), h('dd', { class: 'mono' }, value),
      ])),
      quality.slowed
        ? h('p', { class: 'warn-text' }, `Path uniformly slowed to respect joint velocity and acceleration limits (factor ${fmt(quality.slowdownFactor ?? 1, 2)}×).`)
        : h('p', { class: 'muted small' }, quality.slowed === null ? 'Timing unavailable for an incomplete plan.' : 'Follows the commanded speed profile; no joint velocity or acceleration limit required a slowdown.'));
  }

  private refreshUnits(): void {
    const oldUnit = this.currentUnit;
    const convert = (field: HTMLInputElement) => {
      const value = Number.parseFloat(field.value);
      if (!Number.isFinite(value)) return;
      const metres = oldUnit === 'mm' ? value / 1000 : value;
      field.value = fmt(this.units.toDisplay(metres), this.units.unit === 'mm' ? 1 : 4);
    };
    [...Object.values(this.points).flat(), this.radius, this.speed, this.acceleration, this.spacing].forEach(convert);
    this.currentUnit = this.units.unit;
    this.coordinateUnits.forEach((unit) => { unit.textContent = this.units.unit; });
    this.rateUnits[0].textContent = `${this.units.unit}/s`;
    this.rateUnits[1].textContent = `${this.units.unit}/s²`;
    this.speed.step = String(this.units.unit === 'mm' ? 10 : 0.01);
    this.acceleration.step = String(this.units.unit === 'mm' ? 10 : 0.01);
    this.spacing.step = String(this.units.unit === 'mm' ? 1 : 0.001);
    this.radius.step = String(this.units.unit === 'mm' ? 1 : 0.001);
    this.refresh(this.sim.cartesianPlan);
  }
}
