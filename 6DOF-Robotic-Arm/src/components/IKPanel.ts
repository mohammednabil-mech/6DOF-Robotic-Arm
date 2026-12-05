import { Simulation } from '../core/Simulation';
import { IKMode, IKResult, IKSolution, IKTarget } from '../kinematics/InverseKinematics';
import { toDeg, toRad } from '../kinematics/Transformation';
import { fmt, h, numberField, tip } from './dom';

/** Right sidebar: Cartesian target, IK mode, solver settings, solutions. */
export class IKPanel {
  readonly element: HTMLElement;
  private inputs: Record<'x' | 'y' | 'z' | 'roll' | 'pitch' | 'yaw', HTMLInputElement>;
  private mode: IKMode = 'pose';
  private autoApply = true;
  private results = h('div', { class: 'ik-results' });
  private settings: Record<string, HTMLInputElement>;
  private oriRows: HTMLElement[] = [];

  constructor(private sim: Simulation) {
    const t = sim.ikTarget;
    this.inputs = {
      x: numberField({ value: t.position[0], step: 0.01 }), y: numberField({ value: t.position[1], step: 0.01 }),
      z: numberField({ value: t.position[2], step: 0.01 }),
      roll: numberField({ value: toDeg(t.rpy.roll), step: 1 }), pitch: numberField({ value: toDeg(t.rpy.pitch), step: 1 }),
      yaw: numberField({ value: toDeg(t.rpy.yaw), step: 1 }),
    };
    const push = () => sim.setIKTarget(this.readTarget());
    Object.values(this.inputs).forEach((i) => i.addEventListener('input', push));

    const row = (label: string, el: HTMLElement, unit: string, ori = false) => {
      const r = h('div', { class: 'field' }, h('label', {}, label), el, h('span', { class: 'unit' }, unit));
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

    const auto = h('input', { type: 'checkbox', checked: true });
    auto.addEventListener('change', () => (this.autoApply = auto.checked));

    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Inverse kinematics', tip('Numerical damped-least-squares solver with multiple seeds. It reports honestly when it cannot converge.')),
      h('div', { class: 'seg' }, h('label', {}, modePos, ' Position only'), h('label', {}, modePose, ' Full pose')),
      row('X', this.inputs.x, 'm'), row('Y', this.inputs.y, 'm'), row('Z', this.inputs.z, 'm'),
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
      h('label', { class: 'check' }, auto, ' Auto-apply best converged solution'),
      h('details', { class: 'details' }, h('summary', {}, 'Solver settings'),
        sr('Position tol.', 'posTol', 'mm', 'Converged when the position error is below this.'),
        sr('Orientation tol.', 'oriTol', '°', 'Converged when the rotation-vector error norm is below this (full-pose mode).'),
        sr('Max iterations', 'iters', '', 'Per seed.'),
        sr('Random seeds', 'seeds', '', 'Additional random initial guesses used to find alternative solutions.'),
        sr('Damping λ', 'damping', '', 'Initial damping of the DLS step; adapted automatically.'),
        sr('Orientation weight', 'oriW', 'm/rad', 'Relative weight of orientation vs. position error inside the solver step.')),
      this.results);

    sim.on('ik', (r) => this.renderResults(r));
    sim.on('target', (t) => this.writeTarget(t));
    this.renderResults(null);
  }

  private readTarget(): IKTarget {
    const v = (k: keyof IKPanel['inputs']) => parseFloat(this.inputs[k].value);
    return { position: [v('x'), v('y'), v('z')], rpy: { roll: toRad(v('roll')), pitch: toRad(v('pitch')), yaw: toRad(v('yaw')) } };
  }

  private writeTarget(t: IKTarget): void {
    const set = (k: keyof IKPanel['inputs'], val: number, d: number) => { if (document.activeElement !== this.inputs[k]) this.inputs[k].value = fmt(val, d); };
    set('x', t.position[0], 4); set('y', t.position[1], 4); set('z', t.position[2], 4);
    set('roll', toDeg(t.rpy.roll), 3); set('pitch', toDeg(t.rpy.pitch), 3); set('yaw', toDeg(t.rpy.yaw), 3);
  }

  private useCurrent(): void { this.sim.setIKTarget(this.sim.currentPoseAsTarget()); }

  solve(): void {
    const target = this.readTarget();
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
    if (res.status === 'converged' && res.best && this.autoApply) this.sim.applySolution(res.best);
  }

  private renderResults(r: IKResult | null): void {
    if (!r) { this.results.replaceChildren(h('div', { class: 'muted small' }, 'No IK result yet.')); return; }
    const cls = r.status === 'converged' ? 'ok' : r.status === 'failed' ? 'warn' : 'error';
    const out: HTMLElement[] = [h('div', { class: `msg ${cls}` }, r.message)];
    const mkRow = (s: IKSolution, label: string, best: boolean) =>
      h('div', { class: `sol ${best ? 'best' : ''}` },
        h('div', { class: 'sol-head' }, h('strong', {}, label), h('span', { class: 'muted small' },
          `Δpos ${fmt(s.positionError * 1000, 4)} mm · Δori ${fmt(toDeg(s.orientationError), 4)}° · ${s.iterations} it`),
        h('button', { class: 'btn small', onclick: () => this.sim.applySolution(s) }, s.converged ? 'Apply' : 'Apply anyway')),
        h('code', { class: 'angles' }, `[${s.q.map((v) => fmt(toDeg(v), 1)).join(', ')}]°` + (s.atLimits.length ? `  at limit: ${s.atLimits.map((i) => `J${i + 1}`).join(',')}` : '')));
    if (r.solutions.length) r.solutions.forEach((s, i) => out.push(mkRow(s, `Solution ${i + 1}${i === 0 ? ' (closest)' : ''}`, i === 0)));
    else if (r.best) out.push(mkRow(r.best, 'Best attempt (NOT converged)', false));
    this.results.replaceChildren(...out);
  }
}
