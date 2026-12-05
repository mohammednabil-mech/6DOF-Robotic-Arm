import { Simulation } from '../core/Simulation';
import { DHField, DH_MATRIX_FORMULA } from '../kinematics/DHParameters';
import { toDeg, toRad } from '../kinematics/Transformation';
import { fmt, h, numberField, rafThrottle, tip } from './dom';

interface Cells { theta: HTMLElement; off: HTMLInputElement; d: HTMLInputElement; a: HTMLInputElement; alpha: HTMLInputElement }

/** Editable standard-DH table. Geometry, FK and IK all derive from these values. */
export class DHTable {
  readonly element: HTMLElement;
  private cells: Cells[] = [];
  private msg = h('div', { class: 'field-error' });

  constructor(private sim: Simulation) {
    const body = h('tbody');
    sim.config.dh.forEach((_, i) => {
      const mk = (field: DHField, angle: boolean) => {
        const el = numberField({ value: 0, step: angle ? 1 : 0.01, cls: 'num cell' });
        el.addEventListener('change', () => {
          const raw = parseFloat(el.value);
          const err = sim.setDH(i, field, angle ? toRad(raw) : raw);
          this.msg.textContent = err ?? '';
          if (err) this.refresh();
        });
        return el;
      };
      const c: Cells = {
        theta: h('td', { class: 'mono' }), off: mk('thetaOffset', true), d: mk('d', false), a: mk('a', false), alpha: mk('alpha', true),
      };
      this.cells.push(c);
      body.append(h('tr', {}, h('th', {}, String(i + 1)), c.theta, h('td', {}, c.off), h('td', {}, c.d), h('td', {}, c.a), h('td', {}, c.alpha)));
    });

    const head = h('thead', {}, h('tr', {},
      h('th', {}, 'Joint'),
      h('th', {}, 'θ (variable)', tip('θ_i = q_i + offset_i, the live joint angle used in the transform.')),
      h('th', {}, 'θ offset [°]', tip('Constant added to the joint variable so that q = 0 is a convenient home pose.')),
      h('th', {}, 'd [m]', tip('Link offset: translation along z_{i−1}.')),
      h('th', {}, 'a [m]', tip('Link length: translation along x_i.')),
      h('th', {}, 'α [°]', tip('Link twist: rotation about x_i.'))));

    this.element = h('div', { class: 'dh-wrap' },
      h('div', { class: 'dh-left' },
        h('div', { class: 'dh-convention' },
          h('strong', {}, 'Convention'),
          h('span', { class: 'dh-convention-name' }, 'Standard (distal) Denavit–Hartenberg'),
          h('div', { class: 'dh-equation' },
            h('span', { class: 'math-transform' },
              h('sup', {}, 'i−1'), h('span', {}, 'T'), h('sub', {}, 'i')),
            h('span', {}, ' = '),
            h('span', { class: 'math-symbol' }, 'R'),
            h('span', { class: 'math-subscript' }, 'z'),
            h('span', {}, '('),
            h('i', {}, 'θ'),
            h('sub', {}, 'i'),
            h('span', {}, ') '),
            h('span', { class: 'math-symbol' }, 'T'),
            h('span', { class: 'math-subscript' }, 'z'),
            h('span', {}, '('),
            h('i', {}, 'd'),
            h('sub', {}, 'i'),
            h('span', {}, ') '),
            h('span', { class: 'math-symbol' }, 'T'),
            h('span', { class: 'math-subscript' }, 'x'),
            h('span', {}, '('),
            h('i', {}, 'a'),
            h('sub', {}, 'i'),
            h('span', {}, ') '),
            h('span', { class: 'math-symbol' }, 'R'),
            h('span', { class: 'math-subscript' }, 'x'),
            h('span', {}, '('),
            h('i', {}, 'α'),
            h('sub', {}, 'i'),
            h('span', {}, ')')),
          h('div', { class: 'dh-equation dh-equation-secondary' },
            h('i', {}, 'θ'),
            h('sub', {}, 'i'),
            h('span', {}, ' = '),
            h('i', {}, 'q'),
            h('sub', {}, 'i'),
            h('span', {}, ' + '),
            h('i', {}, 'offset'),
            h('sub', {}, 'i')),
          h('div', { class: 'dh-description' }, 'Joint i rotates about axis z', h('sub', {}, 'i−1'), '.')),
        h('table', { class: 'dh' }, head, body),
        this.msg,
        h('button', { class: 'btn small', onclick: () => sim.resetConfig() }, 'Reset DH & limits to defaults')),
      h('div', { class: 'dh-right' },
        h('div', { class: 'muted small' }, 'Homogeneous link transform'),
        h('pre', { class: 'formula' }, DH_MATRIX_FORMULA),
        h('div', { class: 'note' }, 'Editing a, d, α or θ-offset rebuilds the 3D model from the same table, so geometry and kinematics always agree.')));

    const t = rafThrottle(() => this.refresh());
    sim.on('joints', t);
    sim.on('config', t);
    this.refresh();
  }

  refresh(): void {
    const q = this.sim.q;
    this.sim.config.dh.forEach((r, i) => {
      const c = this.cells[i];
      c.theta.textContent = `${fmt(toDeg(q[i] + r.thetaOffset), 2)}°`;
      const set = (el: HTMLInputElement, v: number) => { if (document.activeElement !== el) el.value = fmt(v, 4); };
      set(c.off, toDeg(r.thetaOffset)); set(c.d, r.d); set(c.a, r.a); set(c.alpha, toDeg(r.alpha));
    });
  }
}
