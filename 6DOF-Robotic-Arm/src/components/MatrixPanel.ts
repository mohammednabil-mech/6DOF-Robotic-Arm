import { Simulation } from '../core/Simulation';
import { Mat4 } from '../kinematics/Transformation';
import { fmt, h, rafThrottle } from './dom';

class MatrixView {
  readonly element: HTMLElement;
  private cells: HTMLElement[][] = [];
  constructor(title: string | HTMLElement, big = false) {
    const body = h('tbody');
    for (let r = 0; r < 4; r++) {
      const row: HTMLElement[] = [];
      const tr = h('tr');
      for (let c = 0; c < 4; c++) { const td = h('td', { class: c === 3 && r < 3 ? 'pos' : '' }, '0'); row.push(td); tr.append(td); }
      this.cells.push(row); body.append(tr);
    }
    this.element = h('div', { class: `mat ${big ? 'big' : ''}` }, h('div', { class: 'mat-title' }, title), h('table', {}, body));
  }
  set(M: Mat4): void { for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) this.cells[r][c].textContent = fmt(M[r][c], 4); }
}

const transformTitle = (sub: string, sup: string, prefix = ''): HTMLElement =>
  h('span', { class: 'matrix-transform' }, prefix,
    h('sup', {}, sup),
    h('span', {}, 'T'),
    h('sub', {}, sub));

const linkTransformTitle = (i: number): HTMLElement => {
  const sub = ['₁', '₂', '₃', '₄', '₅', '₆'][i];
  const sup = ['⁰', '¹', '²', '³', '⁴', '⁵'][i];
  return h('span', { class: 'matrix-transform' },
    h('i', {}, 'A'), h('sub', {}, sub),
    h('span', {}, ' = '),
    h('sup', {}, sup),
    h('span', {}, 'T'),
    h('sub', {}, sub));
};

/** Bottom panel tab: individual A_i, cumulative ^0T_i and the final base→end-effector matrix. */
export class MatrixPanel {
  readonly element: HTMLElement;
  private links: MatrixView[] = [];
  private cum: MatrixView[] = [];
  private final = new MatrixView(
    h('span', { class: 'matrix-transform' },
      h('span', {}, 'Final: '),
      h('sup', {}, '⁰'),
      h('span', {}, 'T'),
      h('sub', {}, 'TCP'),
      h('span', {}, ' (base → TCP/end-effector)')),
    true);

  constructor(private sim: Simulation) {
    const sub = ['₁', '₂', '₃', '₄', '₅', '₆'];
    for (let i = 0; i < 6; i++) {
      this.links.push(new MatrixView(linkTransformTitle(i)));
      this.cum.push(new MatrixView(transformTitle(sub[i], '⁰')));
    }
    this.element = h('div', { class: 'matrices' },
      h('div', { class: 'mat-group' }, this.final.element,
        h('div', { class: 'note' }, 'Last column (shaded) = position in metres. Upper-left 3×3 = rotation.')),
      h('div', { class: 'mat-group' },
        h('h4', { class: 'matrix-section-title' },
          h('span', {}, 'Individual link transforms: '),
          h('i', {}, 'A'),
          h('sub', {}, 'i'),
          h('span', {}, ' = '),
          h('sup', {}, 'i−1'),
          h('span', {}, 'T'),
          h('sub', {}, 'i')),
        h('div', { class: 'mat-grid' }, ...this.links.map((m) => m.element))),
      h('div', { class: 'mat-group' },
        h('h4', { class: 'matrix-section-title' },
          h('span', {}, 'Cumulative transforms: '),
          h('sup', {}, '0'),
          h('span', {}, 'T'),
          h('sub', {}, 'i')),
        h('div', { class: 'mat-grid' }, ...this.cum.map((m) => m.element))));
    const t = rafThrottle(() => this.refresh());
    sim.on('joints', t); sim.on('config', t);
    this.refresh();
  }

  refresh(): void {
    const fk = this.sim.fk;
    fk.linkTransforms.forEach((A, i) => this.links[i].set(A));
    fk.frames.slice(1).forEach((T, i) => this.cum[i].set(T));
    this.final.set(fk.endEffector);
  }
}
