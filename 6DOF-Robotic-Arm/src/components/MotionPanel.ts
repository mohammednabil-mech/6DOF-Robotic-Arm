import { Simulation, MotionTelemetry } from '../core/Simulation';
import { toDeg, toRad } from '../kinematics/Transformation';
import { MotionDynamics } from '../trajectory/MotionProfile';
import { fmt, h, numberField, tip } from './dom';

interface PlotCanvas {
  canvas: HTMLCanvasElement;
  quantity: 'position' | 'velocity' | 'acceleration';
}

export class MotionPanel {
  readonly element: HTMLElement;
  private readonly mode: HTMLSelectElement;
  private readonly speed: HTMLInputElement;
  private readonly speedValue: HTMLElement;
  private readonly tcpSpeed: HTMLElement;
  private readonly error: HTMLElement;
  private readonly plots: PlotCanvas[];
  private readonly samples: MotionTelemetry[] = [];
  private readonly dynamicsInputs: Array<{ velocity: HTMLInputElement; acceleration: HTMLInputElement; jerk: HTMLInputElement }> = [];

  constructor(private readonly sim: Simulation) {
    this.mode = h('select', { class: 'sel' },
      h('option', { value: 'realistic' }, 'Realistic'),
      h('option', { value: 'instant' }, 'Instant'));
    this.mode.addEventListener('change', () => sim.setMotionMode(this.mode.value === 'instant' ? 'instant' : 'realistic'));

    this.speed = h('input', { type: 'range', min: 0.1, max: 1, step: 0.05, class: 'slider' });
    this.speedValue = h('span', { class: 'mono' });
    this.speed.addEventListener('input', () => {
      const error = sim.setSpeedOverride(parseFloat(this.speed.value));
      this.error.textContent = error ?? '';
    });
    this.tcpSpeed = h('span', { class: 'mono' }, '0.0 mm/s');
    this.error = h('div', { class: 'field-error' });

    const canvasWrap = h('div', { class: 'motion-plots' });
    this.plots = ([
      ['position', 'Joint position q (°)'],
      ['velocity', 'Joint velocity q̇ (°/s)'],
      ['acceleration', 'Joint acceleration q̈ (°/s²)'],
    ] as Array<[PlotCanvas['quantity'], string]>).map(([quantity, title]) => {
      const canvas = h('canvas', { class: 'motion-canvas', 'aria-label': title });
      canvasWrap.append(h('section', { class: 'motion-chart' }, h('h4', {}, title), canvas));
      return { canvas, quantity };
    });

    const dynamicsTable = h('table', { class: 'motion-dynamics' },
      h('thead', {}, h('tr', {},
        h('th', {}, 'Joint'), h('th', {}, 'Velocity (°/s)'), h('th', {}, 'Acceleration (°/s²)'), h('th', {}, 'Jerk (°/s³, optional)'))),
      h('tbody', {}, ...sim.config.dh.map((row, i) => {
        const velocity = numberField({ value: 0, min: 0, step: 1, cls: 'num cell' });
        const acceleration = numberField({ value: 0, min: 0, step: 1, cls: 'num cell' });
        const jerk = numberField({ value: 0, min: 0, step: 1, cls: 'num cell' });
        const inputs = { velocity, acceleration, jerk };
        this.dynamicsInputs.push(inputs);
        const save = () => this.updateDynamics();
        velocity.addEventListener('change', save);
        acceleration.addEventListener('change', save);
        jerk.addEventListener('change', save);
        return h('tr', {}, h('th', {}, row.name), h('td', {}, velocity), h('td', {}, acceleration), h('td', {}, jerk));
      })));

    const speedRow = h('div', { class: 'motion-speed-row' },
      h('label', {}, 'Speed override'), this.speed, this.speedValue);
    this.element = h('section', { class: 'motion-panel' },
      h('div', { class: 'motion-header' },
        h('h3', {}, 'Motion', tip('Velocity- and acceleration-limited joint moves. Instant mode preserves immediate slider control.')),
        h('div', { class: 'btn-row' },
          this.mode,
          h('button', { class: 'btn', onclick: () => sim.stopMotion() }, 'Stop')),
      ),
      speedRow,
      h('div', { class: 'motion-readout' }, h('span', {}, 'TCP speed'), this.tcpSpeed),
      canvasWrap,
      h('details', { class: 'details' }, h('summary', {}, 'Joint motion limits'), dynamicsTable),
      this.error);

    sim.on('motion', () => this.refreshControls());
    sim.on('motionSample', (sample) => this.recordSample(sample));
    this.refreshControls();
  }

  private updateDynamics(): void {
    const velocity: number[] = [];
    const acceleration: number[] = [];
    const jerkValues: number[] = [];
    let jerkCount = 0;
    for (const fields of this.dynamicsInputs) {
      const v = parseFloat(fields.velocity.value);
      const a = parseFloat(fields.acceleration.value);
      if (!Number.isFinite(v) || v <= 0 || !Number.isFinite(a) || a <= 0) {
        this.error.textContent = 'Velocity and acceleration limits must be positive finite values.';
        return;
      }
      velocity.push(toRad(v));
      acceleration.push(toRad(a));
      if (fields.jerk.value.trim() !== '') {
        const j = parseFloat(fields.jerk.value);
        if (!Number.isFinite(j) || j <= 0) {
          this.error.textContent = 'Jerk values must be positive, or all jerk fields must be blank.';
          return;
        }
        jerkValues.push(toRad(j));
        jerkCount++;
      }
    }
    if (jerkCount !== 0 && jerkCount !== this.dynamicsInputs.length) {
      this.error.textContent = 'Enter jerk limits for every joint, or leave all jerk fields blank.';
      return;
    }
    const dynamics: MotionDynamics = {
      maxVelocity: velocity,
      maxAcceleration: acceleration,
      ...(jerkCount ? { maxJerk: jerkValues } : {}),
    };
    this.error.textContent = this.sim.setMotionDynamics(dynamics) ?? '';
    if (!this.error.textContent) this.refreshDynamicsFields();
  }

  private refreshControls(): void {
    const motion = this.sim.motionState;
    if (document.activeElement !== this.mode) this.mode.value = motion.mode;
    if (document.activeElement !== this.speed) this.speed.value = String(motion.speedOverride);
    this.speedValue.textContent = `${Math.round(motion.speedOverride * 100)}%`;
    this.refreshDynamicsFields();
  }

  private refreshDynamicsFields(): void {
    const dynamics = this.sim.config.dynamics;
    this.dynamicsInputs.forEach((fields, i) => {
      if (document.activeElement !== fields.velocity) fields.velocity.value = fmt(toDeg(dynamics.maxVelocity[i]), 1);
      if (document.activeElement !== fields.acceleration) fields.acceleration.value = fmt(toDeg(dynamics.maxAcceleration[i]), 1);
      if (document.activeElement !== fields.jerk) fields.jerk.value = dynamics.maxJerk ? fmt(toDeg(dynamics.maxJerk[i]), 1) : '';
    });
  }

  private recordSample(sample: MotionTelemetry): void {
    this.samples.push(sample);
    while (this.samples.length > 1 && sample.time - this.samples[0].time > 10) this.samples.shift();
    this.tcpSpeed.textContent = `${fmt(sample.tcpSpeed * 1000, 1)} mm/s`;
    this.drawPlots();
  }

  private drawPlots(): void {
    for (const { canvas, quantity } of this.plots) {
      const bounds = canvas.getBoundingClientRect();
      if (bounds.width <= 0 || bounds.height <= 0) continue;
      const dpr = window.devicePixelRatio || 1;
      const width = Math.round(bounds.width * dpr);
      const height = Math.round(bounds.height * dpr);
      if (canvas.width !== width || canvas.height !== height) {
        canvas.width = width;
        canvas.height = height;
      }
      const context = canvas.getContext('2d');
      if (!context) continue;
      context.setTransform(dpr, 0, 0, dpr, 0, 0);
      context.clearRect(0, 0, bounds.width, bounds.height);
      const style = getComputedStyle(document.documentElement);
      const muted = style.getPropertyValue('--muted').trim() || '#6a768a';
      const border = style.getPropertyValue('--border').trim() || '#d9e0ea';
      const colors = this.sim.config.visual.jointColors;
      const left = 40, right = 8, top = 4;
      const laneHeight = (bounds.height - top) / this.sim.q.length;
      const end = this.samples[this.samples.length - 1]?.time ?? 0;
      const start = Math.max(0, end - 10);
      const visible = this.samples.filter((item) => item.time >= start);
      context.font = '10px ui-monospace, monospace';
      context.textBaseline = 'middle';
      this.sim.q.forEach((_, joint) => {
        const y0 = top + joint * laneHeight;
        const center = y0 + laneHeight / 2;
        context.strokeStyle = border;
        context.lineWidth = 1;
        context.beginPath();
        context.moveTo(left, y0 + laneHeight);
        context.lineTo(bounds.width - right, y0 + laneHeight);
        context.stroke();
        context.fillStyle = muted;
        context.fillText(`J${joint + 1}`, 4, center);

        const limit = this.sim.config.limits[joint];
        const max = quantity === 'position'
          ? Math.max(Math.abs(limit.min), Math.abs(limit.max))
          : quantity === 'velocity'
            ? this.sim.config.dynamics.maxVelocity[joint]
            : this.sim.config.dynamics.maxAcceleration[joint];
        context.strokeStyle = border;
        context.setLineDash([2, 2]);
        context.beginPath();
        context.moveTo(left, center - laneHeight * 0.42);
        context.lineTo(bounds.width - right, center - laneHeight * 0.42);
        context.moveTo(left, center + laneHeight * 0.42);
        context.lineTo(bounds.width - right, center + laneHeight * 0.42);
        context.stroke();
        context.setLineDash([]);
        context.strokeStyle = colors[joint];
        context.lineWidth = 1.5;
        context.beginPath();
        visible.forEach((item, index) => {
          const x = left + (end > start ? (item.time - start) / (end - start) : 1) * (bounds.width - left - right);
          const value = quantity === 'position'
            ? toDeg(item.q[joint])
            : quantity === 'velocity'
              ? toDeg(item.qd[joint])
              : toDeg(item.qdd[joint]);
          const normalized = quantity === 'position'
            ? (value - toDeg(limit.min)) / Math.max(1e-9, toDeg(limit.max - limit.min)) * 2 - 1
            : value / Math.max(1e-9, toDeg(max));
          const y = center - Math.max(-1, Math.min(1, normalized)) * (laneHeight * 0.42);
          if (index === 0) context.moveTo(x, y); else context.lineTo(x, y);
        });
        context.stroke();
      });
    }
  }
}
