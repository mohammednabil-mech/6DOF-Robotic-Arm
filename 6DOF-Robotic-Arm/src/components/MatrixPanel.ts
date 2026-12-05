import { Simulation } from '../core/Simulation';
import { Mat4 } from '../kinematics/Transformation';
import { fmt, h, rafThrottle } from './dom';

class MatrixView {
  readonly element: HTMLElement;
  private cells: HTMLElement[][] = [];
  constructor(title: string, big = false) {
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

/** Bottom panel tab: individual A_i, cumulative ^0T_i and the final base→end-effector matrix. */
export class MatrixPanel {
  readonly element: HTMLElement;
  private links: MatrixView[] = [];
  private cum: MatrixView[] = [];
  private final = new MatrixView('Final: ⁰T₆  (base → end-effector)', true);

  constructor(private sim: Simulation) {
    const sub = ['₁', '₂', '₃', '₄', '₅', '₆'];
    for (let i = 0; i < 6; i++) {
      this.links.push(new MatrixView(`A${sub[i]} = ⁱ⁻¹T${sub[i]}`));
      this.cum.push(new MatrixView(`⁰T${sub[i]}`));
    }
    this.element = h('div', { class: 'matrices' },
      h('div', { class: 'mat-group' }, this.final.element,
        h('div', { class: 'note' }, 'Last column (shaded) = position in metres. Upper-left 3×3 = rotation.')),
      h('div', { class: 'mat-group' }, h('h4', {}, 'Individual link transforms  A_i = ^{i−1}T_i'), h('div', { class: 'mat-grid' }, ...this.links.map((m) => m.element))),
      h('div', { class: 'mat-group' }, h('h4', {}, 'Cumulative transforms  ^0T_i'), h('div', { class: 'mat-grid' }, ...this.cum.map((m) => m.element))));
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
