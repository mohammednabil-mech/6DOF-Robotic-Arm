import { SimIKResult, Simulation } from '../core/Simulation';
import { Units } from '../core/Units';
import { IKMode, IKTarget } from '../kinematics/InverseKinematics';
import { toDeg, toRad } from '../kinematics/Transformation';
import { fmt, h, numberField, tip } from './dom';
import { renderIKResults } from './ikResults';

/** Right sidebar: Cartesian target, IK mode, solver settings, solutions. */
export class IKPanel {
  readonly element: HTMLElement;
  private inputs: Record<'x' | 'y' | 'z' | 'roll' | 'pitch' | 'yaw', HTMLInputElement>;
  private mode: IKMode = 'pose';
  private autoApply = true;
  private practiceMode = false;
  private autoInput: HTMLInputElement;
  private results = h('div', { class: 'ik-results' });
  private settings: Record<string, HTMLInputElement>;
  private oriRows: HTMLElement[] = [];
  private xyzUnitLabels: HTMLElement[] = [];
  private targetError = h('div', { class: 'field-error' });
  private targetValidator: ((target: IKTarget) => string[]) | null = null;

  constructor(private sim: Simulation, private units: Units = new Units()) {
    const t = sim.ikTarget;
    const positionStep = units.unit === 'mm' ? 10 : 0.01;
    this.inputs = {
      x: numberField({ value: units.toDisplay(t.position[0]), step: positionStep }), y: numberField({ value: units.toDisplay(t.position[1]), step: positionStep }),
      z: numberField({ value: units.toDisplay(t.position[2]), step: positionStep }),
      roll: numberField({ value: toDeg(t.rpy.roll), step: 1 }), pitch: numberField({ value: toDeg(t.rpy.pitch), step: 1 }),
      yaw: numberField({ value: toDeg(t.rpy.yaw), step: 1 }),
    };
    const push = () => this.commitInputTarget();
    Object.values(this.inputs).forEach((i) => i.addEventListener('input', push));

    const row = (label: string, el: HTMLElement, unit: string, ori = false) => {
      const unitLabel = h('span', { class: 'unit' }, unit);
      if (['X', 'Y', 'Z'].includes(label)) this.xyzUnitLabels.push(unitLabel);
      const r = h('div', { class: 'field' }, h('label', {}, label), el, unitLabel);
      if (ori) this.oriRows.push(r);
      return r;
    };

    const s = (value: number, step: number | string, min?: number) => numberField({ value, step, min });
    this.settings = {
      posTol: s(0.1, 0.01, 0.001), oriTol: s(0.05, 0.01, 0.001), iters: s(200, 10, 1), seeds: s(16, 1, 0),
      damping: s(0.05, 0.01, 0.0001), oriW: s(0.5, 0.1, 0),
    };
    const sr = (label: string, key: string, unit: string, tt: string) =>
      h('div', { class: 'field' }, h('label', {}, label, tip(tt)), this.settings[key], h('span', { class: 'unit' }, unit));

    const modePos = h('input', { type: 'radio', name: 'ikmode', value: 'position' });
    const modePose = h('input', { type: 'radio', name: 'ikmode', value: 'pose', checked: true });
    const setMode = (m: IKMode) => { this.mode = m; this.oriRows.forEach((r) => r.classList.toggle('disabled', m === 'position')); };
    modePos.addEventListener('change', () => setMode('position'));
    modePose.addEventListener('change', () => setMode('pose'));

    this.autoInput = h('input', { type: 'checkbox', checked: true });
    this.autoInput.addEventListener('change', () => (this.autoApply = this.autoInput.checked));

    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Inverse kinematics', tip('Numerical damped-least-squares solver with multiple seeds. It reports honestly when it cannot converge.')),
      h('div', { class: 'seg' }, h('label', {}, modePos, ' Position only'), h('label', {}, modePose, ' Full pose')),
      row('X', this.inputs.x, units.label), row('Y', this.inputs.y, units.label), row('Z', this.inputs.z, units.label),
      this.targetError,
      row('Roll', this.inputs.roll, '°', true), row('Pitch', this.inputs.pitch, '°', true), row('Yaw', this.inputs.yaw, '°', true),
      h('div', { class: 'ik-target-note' },
        h('strong', {}, 'Target pose'),
        h('div', { class: 'ik-target-equation' },
          h('sup', {}, '0'), h('span', {}, 'T'),
          h('sub', {}, 'TCP'),
          h('span', {}, ' = ['),
          h('i', {}, 'p'),
          h('span', {}, '; '),
          h('i', {}, 'R'),
          h('span', {}, ']')),
        h('div', { class: 'ik-orientation-equation' },
          h('i', {}, 'R'),
          h('span', {}, ' = '),
          h('i', {}, 'R'),
          h('sub', {}, 'z'),
          h('span', {}, '(ψ) '),
          h('i', {}, 'R'),
          h('sub', {}, 'y'),
          h('span', {}, '(θ) '),
          h('i', {}, 'R'),
          h('sub', {}, 'x'),
          h('span', {}, '(φ)'),
          h('span', { class: 'ik-axis-note' }, 'fixed world axes')),
        h('div', { class: 'ik-variable-key' },
          h('span', {}, 'φ = Roll'),
          h('span', {}, 'θ = Pitch'),
          h('span', {}, 'ψ = Yaw')),
        h('div', { class: 'ik-target-description' }, 'The target specifies the pose of the tool frame (TCP) relative to the base frame.')),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn', onclick: () => this.useCurrent() }, 'Use current pose'),
        h('button', { class: 'btn primary', onclick: () => this.solve() }, 'Solve IK')),
      h('label', { class: 'check' }, this.autoInput, ' Auto-apply best converged solution'),
      h('details', { class: 'details' }, h('summary', {}, 'Solver settings'),
        sr('Position tol.', 'posTol', 'mm', 'Converged when the position error is below this.'),
        sr('Orientation tol.', 'oriTol', '°', 'Converged when the rotation-vector error norm is below this (full-pose mode).'),
        sr('Max iterations', 'iters', '', 'Per seed.'),
        sr('Random seeds', 'seeds', '', 'Additional random initial guesses used to find alternative solutions.'),
        sr('Damping λ', 'damping', '', 'Initial damping of the DLS step; adapted automatically.'),
        sr('Orientation weight', 'oriW', 'm/rad', 'Relative weight of orientation vs. position error inside the solver step.')),
      this.results);

    sim.on('ik', (r) => this.renderResults(r));
    sim.on('target', (t) => { this.writeTarget(t); this.validateTarget(t); });
    units.on('change', () => {
      this.xyzUnitLabels.forEach((label) => { label.textContent = units.label; });
      this.inputs.x.step = String(units.unit === 'mm' ? 10 : 0.01);
      this.inputs.y.step = String(units.unit === 'mm' ? 10 : 0.01);
      this.inputs.z.step = String(units.unit === 'mm' ? 10 : 0.01);
      this.writeTarget(this.sim.ikTarget, true);
    });
    this.writeTarget(sim.ikTarget, true); // same rounding as later updates (no raw floating-point digits)
    this.renderResults(null);
  }

  get canAutoApply(): boolean { return this.autoApply && !this.practiceMode; }

  setPracticeMode(enabled: boolean): void {
    this.practiceMode = enabled;
    this.autoInput.disabled = enabled;
  }

  setTargetValidator(validator: (target: IKTarget) => string[]): void {
    this.targetValidator = validator;
    this.validateTarget(this.readTarget());
  }

  private validateTarget(target: IKTarget): boolean {
    const reasons = this.targetValidator?.(target) ?? [];
    this.targetError.textContent = reasons.join(' ');
    return reasons.length === 0;
  }

  private commitInputTarget(): void {
    const target = this.readTarget();
    if (this.validateTarget(target)) this.sim.setIKTarget(target);
  }

  private readTarget(): IKTarget {
    const v = (k: keyof IKPanel['inputs']) => parseFloat(this.inputs[k].value);
    return {
      position: [this.units.fromDisplay(v('x')), this.units.fromDisplay(v('y')), this.units.fromDisplay(v('z'))],
      rpy: { roll: toRad(v('roll')), pitch: toRad(v('pitch')), yaw: toRad(v('yaw')) },
    };
  }

  private writeTarget(t: IKTarget, force = false): void {
    const set = (k: keyof IKPanel['inputs'], val: number, d: number) => {
      if (force || document.activeElement !== this.inputs[k]) this.inputs[k].value = fmt(val, d);
    };
    const positionDecimals = this.units.unit === 'mm' ? 1 : 4;
    set('x', this.units.toDisplay(t.position[0]), positionDecimals);
    set('y', this.units.toDisplay(t.position[1]), positionDecimals);
    set('z', this.units.toDisplay(t.position[2]), positionDecimals);
    set('roll', toDeg(t.rpy.roll), 3); set('pitch', toDeg(t.rpy.pitch), 3); set('yaw', toDeg(t.rpy.yaw), 3);
  }

  private useCurrent(): void {
    const target = this.sim.currentPoseAsTarget();
    if (this.validateTarget(target)) this.sim.setIKTarget(target);
  }

  solve(): void {
    const target = this.readTarget();
    if (!this.validateTarget(target)) {
      this.results.replaceChildren(h('div', { class: 'msg error' }, this.targetError.textContent));
      return;
    }
    const p = (k: string) => parseFloat(this.settings[k].value);
    const opts = {
      mode: this.mode, positionTolerance: p('posTol') / 1000, orientationTolerance: toRad(p('oriTol')),
      maxIterations: Math.max(1, Math.round(p('iters'))), randomSeeds: Math.max(0, Math.round(p('seeds'))),
      damping: p('damping'), orientationWeight: p('oriW'),
    };
    if (!Object.values(opts).every((v) => typeof v === 'string' || Number.isFinite(v)) || opts.positionTolerance <= 0 || opts.orientationTolerance <= 0) {
      this.results.replaceChildren(h('div', { class: 'msg error' }, 'Invalid solver settings (tolerances must be > 0).'));
      return;
    }
    const res = this.sim.runIK(target, opts);
    if (res.status === 'converged' && res.best && this.canAutoApply) this.sim.applySolution(res.best);
  }

  private renderResults(r: SimIKResult | null): void {
    this.results.replaceChildren(...renderIKResults(r, (solution) => this.sim.applySolution(solution)));
  }
}
