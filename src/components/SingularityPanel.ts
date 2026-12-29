import { Simulation } from '../core/Simulation';
import { Units } from '../core/Units';
import { SingularityAnalysis, SingularityLevel, SingularityType, demoPoses, speedAmplification } from '../kinematics/Singularity';
import { toDeg } from '../kinematics/Transformation';
import { fmt, h, numberField, rafThrottle } from './dom';
import { SINGULARITY_TEXT, SingularityLanguage } from './singularityText';

interface PlotSample { time: number; mu: number }
interface Gauge {
  value: HTMLElement;
  fill: HTMLElement;
  thresholds: HTMLElement;
  unavailable: HTMLElement;
}

const LEVEL_LABELS: Record<SingularityLevel, string> = {
  ok: 'OK',
  warning: 'Warning',
  near: 'Near singular',
  singular: 'Singular',
};

const displayNumber = (value: number, digits = 4): string =>
  Number.isFinite(value) ? fmt(value, digits) : '∞';

export class SingularityPanel {
  readonly element: HTMLElement;
  private readonly speedInput: HTMLInputElement;
  private readonly speedUnit: HTMLElement;
  private readonly amplification: HTMLElement;
  private readonly speedError = h('div', { class: 'field-error' });
  private readonly levelBadge = h('span', { class: 'badge singularity-badge' });
  private readonly numericBody = h('tbody');
  private readonly warnings = h('div', { class: 'singularity-warnings' });
  private readonly demoList = h('div', { class: 'singularity-demos' });
  private readonly ellipsoidNote: HTMLElement;
  private readonly languageButton: HTMLButtonElement;
  private readonly canvas: HTMLCanvasElement;
  private readonly samples: PlotSample[] = [];
  private readonly gauges: Record<'wrist' | 'elbow' | 'shoulder', Gauge>;
  private language: SingularityLanguage = 'en';
  private readonly refreshQueued: () => void;
  private readonly resizeObserver: ResizeObserver;

  constructor(private readonly sim: Simulation, private readonly units: Units) {
    this.speedInput = numberField({
      value: units.toDisplay(sim.config.singularity.defaultToolSpeed),
      min: 0,
      step: units.unit === 'mm' ? 10 : 0.01,
    });
    this.speedUnit = h('span', { class: 'unit' }, `${units.unit}/s`);
    this.amplification = h('span', { class: 'mono' });
    this.speedInput.addEventListener('input', () => this.updateAmplification(sim.singularity));
    this.languageButton = h('button', {
      class: 'btn small',
      type: 'button',
      'aria-pressed': 'false',
      onclick: () => {
        this.language = this.language === 'en' ? 'ar' : 'en';
        this.languageButton.textContent = this.language === 'en' ? 'العربية' : 'English';
        this.languageButton.setAttribute('aria-pressed', String(this.language === 'ar'));
        this.renderWarnings(this.sim.singularity);
      },
    }, 'العربية');
    this.canvas = h('canvas', { class: 'singularity-canvas', 'aria-label': 'Full Jacobian isotropy over time' });
    this.ellipsoidNote = h('p', { class: 'muted small' });
    this.gauges = {
      wrist: this.createGauge(),
      elbow: this.createGauge(),
      shoulder: this.createGauge(),
    };
    const table = h('table', { class: 'singularity-table' },
      h('thead', {}, h('tr', {}, h('th', {}, 'Measure'), h('th', {}, 'Computed value'))),
      this.numericBody);
    const gaugeList = h('div', { class: 'singularity-gauges' },
      this.gaugeRow('Wrist alignment deviation', this.gauges.wrist),
      this.gaugeRow('Elbow deviation to extension/fold', this.gauges.elbow),
      this.gaugeRow('Shoulder distance to z0', this.gauges.shoulder));
    const warningHeader = h('div', { class: 'singularity-warning-header' },
      h('h4', {}, 'Active singularity warnings'),
      this.languageButton);
    const speedRow = h('div', { class: 'singularity-speed-row' },
      h('label', {}, 'Pure-translation tool speed'),
      this.speedInput,
      this.speedUnit,
      h('span', { class: 'unit' }, 'worst-direction joint-speed norm'),
      this.amplification);
    this.element = h('section', { class: 'singularity-panel' },
      h('div', { class: 'singularity-header' },
        h('div', {},
          h('h3', {}, 'Singularity analysis'),
          h('p', { class: 'muted small' }, 'Linear and angular Jacobian metrics are reported separately; the full index uses a characteristic-length-scaled Jacobian.')),
        this.levelBadge),
      this.ellipsoidNote,
      table,
      gaugeList,
      h('section', { class: 'singularity-chart' },
        h('h4', {}, 'Full-Jacobian isotropy — recent history'),
        this.canvas),
      warningHeader,
      this.warnings,
      h('div', { class: 'singularity-speed-note' },
        h('strong', {}, 'Speed amplification'),
        h('p', {}, 'This uses v / σmin(Jv) for pure translation only. It is not a combined translation-and-rotation estimate.'),
        speedRow,
        this.speedError),
      h('section', { class: 'singularity-demo-section' },
        h('h4', {}, 'Derived demo poses'),
        this.demoList));

    this.refreshQueued = rafThrottle(() => this.refresh());
    sim.on('joints', this.refreshQueued);
    sim.on('config', () => {
      this.renderDemos(this.demoList);
      this.refreshQueued();
    });
    units.on('change', () => {
      this.speedUnit.textContent = `${units.unit}/s`;
      this.speedInput.step = String(units.unit === 'mm' ? 10 : 0.01);
      const speed = this.currentToolSpeed();
      if (speed !== null) this.speedInput.value = fmt(units.toDisplay(speed), 3);
      this.updateEllipsoidNote();
      this.refreshQueued();
    });
    sim.on('config', () => this.updateEllipsoidNote());
    this.resizeObserver = new ResizeObserver(() => this.drawPlot());
    this.resizeObserver.observe(this.canvas);
    this.renderDemos(this.demoList);
    this.updateEllipsoidNote();
    this.refresh();
  }

  private updateEllipsoidNote(): void {
    const largest = this.units.toDisplay(this.sim.config.singularity.ellipsoidDisplayRadius);
    const minimum = this.units.toDisplay(this.sim.config.singularity.ellipsoidMinimumRadius);
    this.ellipsoidNote.textContent =
      `Ellipsoid shape preserves computed proportions; its largest displayed radius is scaled to about ${fmt(largest, 1)} ${this.units.unit}, with a ${fmt(minimum, 1)} ${this.units.unit} visible minimum.`;
  }

  private createGauge(): Gauge {
    return {
      value: h('span', { class: 'mono' }),
      fill: h('span', { class: 'singularity-gauge-fill' }),
      thresholds: h('span', { class: 'muted small' }),
      unavailable: h('span', { class: 'muted small hidden' }, 'Unavailable for edited DH geometry'),
    };
  }

  private gaugeRow(label: string, gauge: Gauge): HTMLElement {
    return h('div', { class: 'singularity-gauge' },
      h('div', { class: 'singularity-gauge-head' }, h('strong', {}, label), gauge.value),
      h('div', { class: 'singularity-gauge-track' }, gauge.fill),
      gauge.thresholds,
      gauge.unavailable);
  }

  private refresh(): void {
    const analysis = this.sim.singularity;
    this.levelBadge.className = `badge singularity-badge level-${analysis.level}`;
    this.levelBadge.textContent = LEVEL_LABELS[analysis.level];
    this.numericBody.replaceChildren(
      this.valueRow('Linear singular values σ (m/rad)', analysis.linearSingularValues.map((value) => fmt(value, 5)).join(' · ')),
      this.valueRow('Full-arm angular singular values σ', analysis.angularSingularValues.map((value) => fmt(value, 5)).join(' · ')),
      this.valueRow('Linear manipulability w (m³/rad³)', fmt(analysis.manipulability, 7)),
      this.valueRow('Linear isotropy μ', fmt(analysis.isotropy, 6)),
      this.valueRow('Scaled full isotropy μfull', fmt(analysis.muFull, 6)),
      this.valueRow('|det J|', fmt(analysis.determinant, 8)),
      this.valueRow('Linear condition number', displayNumber(analysis.conditionNumber, 3)),
    );
    this.updateGauge(this.gauges.wrist, analysis.wristAngle, 'wrist');
    this.updateGauge(this.gauges.elbow, analysis.elbowAngle, 'elbow');
    this.updateGauge(this.gauges.shoulder, analysis.shoulderDistance, 'shoulder');
    this.renderWarnings(analysis);
    this.updateAmplification(analysis);
    this.recordSample(analysis.muFull);
    this.drawPlot();
  }

  private valueRow(label: string, value: string): HTMLElement {
    return h('tr', {}, h('th', {}, label), h('td', { class: 'mono' }, value));
  }

  private updateGauge(gauge: Gauge, raw: number | null, kind: 'wrist' | 'elbow' | 'shoulder'): void {
    const settings = this.sim.config.singularity.thresholds;
    const angular = kind !== 'shoulder';
    const thresholds = kind === 'wrist'
      ? [settings.warningWristAngle, settings.nearWristAngle, settings.singularWristAngle]
      : kind === 'elbow'
        ? [settings.warningElbowAngle, settings.nearElbowAngle, settings.singularElbowAngle]
        : [settings.warningShoulderDistance, settings.nearShoulderDistance, settings.singularShoulderDistance];
    const available = raw !== null;
    gauge.unavailable.classList.toggle('hidden', available);
    gauge.value.classList.toggle('hidden', !available);
    gauge.fill.parentElement?.classList.toggle('hidden', !available);
    gauge.thresholds.classList.toggle('hidden', !available);
    if (!available) return;
    const measured = kind === 'shoulder' ? raw : Math.min(raw, Math.PI - raw);
    const value = angular ? toDeg(measured) : this.units.toDisplay(measured);
    const shown = thresholds.map((threshold) => angular ? toDeg(threshold) : this.units.toDisplay(threshold));
    const max = shown[0] * 2;
    gauge.value.textContent = `${fmt(value, 3)} ${angular ? '°' : this.units.unit}`;
    gauge.fill.style.width = `${Math.max(0, Math.min(1, value / max)) * 100}%`;
    gauge.thresholds.textContent = `warning ≤ ${fmt(shown[0], 3)}; near ≤ ${fmt(shown[1], 3)}; singular ≤ ${fmt(shown[2], 3)} ${angular ? '°' : this.units.unit}`;
  }

  private renderWarnings(analysis: SingularityAnalysis): void {
    if (analysis.level === 'ok') {
      this.warnings.replaceChildren(h('p', { class: 'muted small' }, 'No active singularity warning.'));
      return;
    }
    const types: SingularityType[] = analysis.types.length ? analysis.types : ['generic'];
    this.warnings.replaceChildren(...types.map((type) => {
      const text = SINGULARITY_TEXT[type];
      return h('article', { class: 'singularity-warning' },
        h('h4', {}, text.title),
        h('p', { dir: this.language === 'ar' ? 'rtl' : 'ltr' }, text.concept[this.language]),
        h('code', { class: 'formula singularity-formula', dir: 'ltr' }, text.formula),
        type === 'generic' && analysis.dominantJoints.length
          ? h('p', { class: 'muted small' }, `Dominant joints in weakest direction: ${analysis.dominantJoints.map((joint) => `J${joint + 1}`).join(', ')}`)
          : null);
    }));
  }

  private currentToolSpeed(): number | null {
    const value = Number.parseFloat(this.speedInput.value);
    if (!Number.isFinite(value) || value < 0) return null;
    return this.units.fromDisplay(value);
  }

  private updateAmplification(analysis: SingularityAnalysis): void {
    const speed = this.currentToolSpeed();
    if (speed === null) {
      this.speedError.textContent = 'Enter a finite, nonnegative tool speed.';
      this.amplification.textContent = '—';
      return;
    }
    this.speedError.textContent = '';
    const required = speedAmplification(analysis.Jv, speed);
    this.amplification.textContent = `${displayNumber(toDeg(required), 2)} °/s`;
  }

  private recordSample(mu: number): void {
    const time = performance.now() / 1000;
    this.samples.push({ time, mu });
    const start = time - this.sim.config.singularity.plotWindowSeconds;
    while (this.samples.length > 1 && this.samples[0].time < start) this.samples.shift();
  }

  private drawPlot(): void {
    const bounds = this.canvas.getBoundingClientRect();
    if (bounds.width <= 0 || bounds.height <= 0) return;
    const dpr = window.devicePixelRatio || 1;
    const width = Math.round(bounds.width * dpr), height = Math.round(bounds.height * dpr);
    if (this.canvas.width !== width || this.canvas.height !== height) {
      this.canvas.width = width;
      this.canvas.height = height;
    }
    const context = this.canvas.getContext('2d');
    if (!context) return;
    context.setTransform(dpr, 0, 0, dpr, 0, 0);
    context.clearRect(0, 0, bounds.width, bounds.height);
    const style = getComputedStyle(document.documentElement);
    const muted = style.getPropertyValue('--muted').trim();
    const border = style.getPropertyValue('--border').trim();
    const accent = style.getPropertyValue('--accent').trim();
    context.strokeStyle = border;
    context.beginPath();
    context.moveTo(0, bounds.height - 1);
    context.lineTo(bounds.width, bounds.height - 1);
    context.stroke();
    if (this.samples.length < 2) return;
    const end = this.samples[this.samples.length - 1].time;
    const start = end - this.sim.config.singularity.plotWindowSeconds;
    context.fillStyle = muted;
    context.font = '10px ui-monospace, monospace';
    context.fillText('0', 3, 10);
    context.fillText('1', 3, bounds.height - 4);
    context.strokeStyle = accent;
    context.lineWidth = 1.5;
    context.beginPath();
    this.samples.forEach((sample, index) => {
      const x = Math.max(0, (sample.time - start) / this.sim.config.singularity.plotWindowSeconds) * bounds.width;
      const y = (1 - Math.max(0, Math.min(1, sample.mu))) * bounds.height;
      if (index === 0) context.moveTo(x, y);
      else context.lineTo(x, y);
    });
    context.stroke();
  }

  private renderDemos(container: HTMLElement): void {
    const poses = demoPoses(this.sim.config.dh, this.sim.config.limits, this.sim.config.singularity);
    container.replaceChildren(...poses.map((pose) => h('div', { class: 'singularity-demo' },
      h('div', {},
        h('strong', {}, pose.label),
        h('p', { class: `small ${pose.reason ? 'warn-text' : 'muted'}` },
          pose.reason ?? `Derived residual ${fmt(pose.residual, 7)}.`)),
      h('button', {
        class: 'btn small',
        type: 'button',
        disabled: !pose.achievable || !pose.withinLimits,
        title: pose.reason ?? `Move to the ${pose.label.toLowerCase()} configuration; collision protection remains active.`,
        onclick: () => {
          this.sim.glideTo(pose.q);
          this.sim.log('info', `Moving to the derived ${pose.label.toLowerCase()} pose; collision protection remains active.`);
        },
      }, 'Move'))));
  }
}
