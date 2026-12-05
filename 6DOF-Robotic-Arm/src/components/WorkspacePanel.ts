import { Simulation } from '../core/Simulation';
import { fmt, h, tip } from './dom';
import { ViewState } from './ViewState';

/** Workspace sampling controls and target membership check. */
export class WorkspacePanel {
  readonly element: HTMLElement;
  private info = h('div', { class: 'muted small' }, 'Not generated yet.');
  private check = h('div', { class: 'small' });

  constructor(private sim: Simulation, private view: ViewState, private getPos: () => [number, number, number]) {
    const count = h('select', { class: 'sel' },
      h('option', { value: 10000 }, '10 000 samples'), h('option', { value: 40000, selected: true }, '40 000 samples'), h('option', { value: 100000 }, '100 000 samples'));
    count.value = '40000';
    const toggle = h('input', { type: 'checkbox' });
    toggle.addEventListener('change', () => view.set('workspace', toggle.checked));
    view.onChange((f, v) => { if (f === 'workspace') toggle.checked = v; });

    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Workspace (approximate)', tip('Random joint vectors within the limits are passed through FK; the resulting tool positions form a point cloud. It is a Monte-Carlo approximation, not an exact boundary.')),
      h('div', { class: 'field' }, h('label', {}, 'Samples'), count),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn primary', onclick: () => { sim.generateWorkspace(parseInt(count.value, 10)); view.set('workspace', true); toggle.checked = true; } }, 'Generate'),
        h('button', { class: 'btn', onclick: () => this.checkTarget() }, 'Check IK target')),
      h('label', { class: 'check' }, toggle, ' Show workspace'),
      this.info, this.check,
      h('div', { class: 'note' }, 'Sampled cloud only: sparse near its edges and may miss thin regions. Unreachability is judged by the IK solver, not by this cloud.'));

    sim.on('workspace', (ws) => {
      this.check.textContent = '';
      this.info.textContent = ws
        ? `${ws.count} points · radius ${fmt(ws.minRadius, 2)}–${fmt(ws.maxRadius, 2)} m · z ${fmt(ws.bounds.min[2], 2)}…${fmt(ws.bounds.max[2], 2)} m`
        : 'Not generated (configuration changed).';
    });
  }

  checkTarget(): void {
    const r = this.sim.checkTarget(this.getPos());
    if (!r) { this.check.textContent = 'Generate the workspace first.'; return; }
    this.check.className = `small ${r.inside ? 'ok-text' : 'warn-text'}`;
    this.check.textContent = r.inside
      ? `Target lies in an occupied ${fmt(r.voxel * 100, 0)} cm cell of the sampled workspace (nearest sample ${fmt(r.nearest * 100, 1)} cm).`
      : `No sample in the target's ${fmt(r.voxel * 100, 0)} cm cell (nearest ${fmt(r.nearest * 100, 1)} cm) — probably outside the workspace; confirm with IK.`;
  }
}
