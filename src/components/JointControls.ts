import { Simulation } from '../core/Simulation';
import { JOINT_INFO } from '../core/RobotConfig';
import { toDeg, toRad } from '../kinematics/Transformation';
import { atLimit } from '../kinematics/Limits';
import { fmt, h, numberField, rafThrottle, tip } from './dom';

interface Row {
  card: HTMLElement; slider: HTMLInputElement; num: HTMLInputElement;
  minIn: HTMLInputElement; maxIn: HTMLInputElement; badge: HTMLElement; err: HTMLElement;
  actual: HTMLElement; commandedTick: HTMLElement;
}

/** Left sidebar: six joint sliders, numeric inputs, editable limits, reset buttons. */
export class JointControls {
  private rows: Row[] = [];
  readonly element: HTMLElement;

  constructor(private sim: Simulation) {
    const colors = sim.config.visual.jointColors;
    const list = h('div', { class: 'joint-list' });
    JOINT_INFO.forEach((info, i) => {
      const slider = h('input', { type: 'range', step: 0.1, class: 'slider' });
      const num = numberField({ value: 0, step: 0.1, title: `${info.id} angle (degrees)` });
      const minIn = numberField({ value: 0, step: 1, cls: 'num tiny', title: 'Minimum limit (deg)' });
      const maxIn = numberField({ value: 0, step: 1, cls: 'num tiny', title: 'Maximum limit (deg)' });
      const badge = h('span', { class: 'badge warn hidden' }, 'LIMIT');
      const err = h('div', { class: 'field-error' });
      const actual = h('div', { class: 'joint-actual' });
      const commandedTick = h('span', { class: 'commanded-tick hidden' });
      const sliderWrap = h('div', { class: 'joint-slider-wrap' }, slider, commandedTick);

      slider.addEventListener('input', () => sim.setJoint(i, toRad(parseFloat(slider.value))));
      slider.addEventListener('blur', () => this.refresh());
      num.addEventListener('change', () => {
        const v = parseFloat(num.value);
        if (!Number.isFinite(v)) { this.refresh(); return; }
        sim.setJoint(i, toRad(v));
        this.refresh(true);
      });
      const applyLimits = () => {
        const e = sim.setLimit(i, toRad(parseFloat(minIn.value)), toRad(parseFloat(maxIn.value)));
        err.textContent = e ?? '';
        if (e) this.refreshLimits();
      };
      minIn.addEventListener('change', applyLimits);
      maxIn.addEventListener('change', applyLimits);

      const card = h('div', { class: 'joint' },
        h('div', { class: 'joint-head' },
          h('span', { class: 'dot', style: `background:${colors[i]}` }),
          h('strong', {}, info.id), h('span', { class: 'muted' }, info.label), tip(info.tip),
          h('span', { class: 'spacer' }), badge, num, h('span', { class: 'unit' }, '°')),
        sliderWrap, actual,
        h('div', { class: 'joint-limits' }, h('span', { class: 'muted' }, 'limits'), minIn, h('span', { class: 'muted' }, '…'), maxIn, h('span', { class: 'unit' }, '°')),
        err);
      list.append(card);
      this.rows.push({ card, slider, num, minIn, maxIn, badge, err, actual, commandedTick });
    });

    const gripperValue = h('span', { class: 'gripper-value mono' }, `${sim.gripper}% open`);
    const gripperSlider = h('input', {
      type: 'range', min: 0, max: 100, step: 1, value: sim.gripper, class: 'slider',
    });
    gripperSlider.addEventListener('input', () => {
      const value = parseFloat(gripperSlider.value);
      sim.setGripper(value);
      gripperValue.textContent = `${Math.round(value)}% open`;
    });
    sim.on('gripper', (value) => {
      gripperSlider.value = String(value);
      gripperValue.textContent = `${Math.round(value)}% open`;
    });

    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Joint control (forward kinematics)', tip('Drag a slider or type an angle. The FK is recomputed and the 3D model updates in real time.')),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn', onclick: () => sim.zeroPose(), title: 'Set all joint angles to 0' }, 'Reset to zero'),
        h('button', { class: 'btn', onclick: () => sim.homePose(), title: 'Move to the ready pose' }, 'Home pose'),
        h('button', { class: 'btn', onclick: () => sim.randomPose(), title: 'Random collision-free pose inside the joint limits (when collision checking is on)' }, 'Random'),
        h('button', { class: 'btn', onclick: () => sim.stopMotion(), title: 'Decelerate and stop all motion' }, 'Stop')),
      list,
      h('div', { class: 'gripper-control' },
        h('div', { class: 'gripper-head' },
          h('strong', {}, 'End-effector grip'),
          h('span', { class: 'spacer' }),
          gripperValue,
          tip('0% closes the two-finger gripper; 100% fully opens it.')),
        gripperSlider,
        h('div', { class: 'gripper-actions' },
          h('button', { class: 'btn small', onclick: () => sim.setGripper(0) }, 'Close'),
          h('button', { class: 'btn small', onclick: () => sim.setGripper(100) }, 'Open')),
      ));

    const throttled = rafThrottle(() => this.refresh());
    sim.on('joints', throttled);
    sim.on('motion', () => this.refresh());
    sim.on('config', () => this.refreshLimits());
    this.refreshLimits();
    this.refresh();
  }

  private refreshLimits(): void {
    this.sim.config.limits.forEach((l, i) => {
      const r = this.rows[i];
      r.slider.min = String(toDeg(l.min));
      r.slider.max = String(toDeg(l.max));
      if (document.activeElement !== r.minIn) r.minIn.value = fmt(toDeg(l.min), 1);
      if (document.activeElement !== r.maxIn) r.maxIn.value = fmt(toDeg(l.max), 1);
    });
  }

  private refresh(force = false): void {
    const q = this.sim.q;
    const commanded = this.sim.commandedJoints;
    const lim = atLimit(q, this.sim.config.limits, 1e-6);
    q.forEach((v, i) => {
      const r = this.rows[i];
      if (document.activeElement !== r.slider) r.slider.value = String(toDeg(v));
      if (force || document.activeElement !== r.num) r.num.value = fmt(toDeg(commanded[i]), 2);
      r.actual.textContent = `actual ${fmt(toDeg(v), 2)}°`;
      const range = this.sim.config.limits[i].max - this.sim.config.limits[i].min;
      const ratio = range > 0 ? (commanded[i] - this.sim.config.limits[i].min) / range : 0;
      r.commandedTick.style.left = `${Math.max(0, Math.min(1, ratio)) * 100}%`;
      r.commandedTick.classList.toggle('hidden',
        this.sim.motionMode !== 'realistic' || Math.abs(commanded[i] - v) < 1e-6);
      r.badge.classList.toggle('hidden', !lim.includes(i));
    });
  }
}
