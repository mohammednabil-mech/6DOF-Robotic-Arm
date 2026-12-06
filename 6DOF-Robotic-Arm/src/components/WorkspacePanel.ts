import { Simulation } from '../core/Simulation';
import { Units } from '../core/Units';
import { WorkspaceSamples } from '../kinematics/WorkspaceSampler';
import { sliceWorkspace, WorkspaceSlicePlane, workspaceExtents } from '../kinematics/WorkspaceSlice';
import { fmt, h, numberField, tip } from './dom';
import { ViewState } from './ViewState';

const AXES = ['X', 'Y', 'Z'] as const;
const NORMAL_AXIS: Record<WorkspaceSlicePlane, number> = { XZ: 1, XY: 2, YZ: 0 };

/** Workspace sampling, sampled-axis bounds and cross-section controls. */
export class WorkspacePanel {
  readonly element: HTMLElement;
  private info = h('div', { class: 'muted small' }, 'Not generated yet.');
  private check = h('div', { class: 'small' });
  private boundsTable = h('table', { class: 'workspace-bounds' });
  private plane: HTMLSelectElement;
  private offsetRange: HTMLInputElement;
  private offsetNumber: HTMLInputElement;
  private thicknessRange: HTMLInputElement;
  private thicknessNumber: HTMLInputElement;
  private samples: WorkspaceSamples | null = null;
  private sliceOffset = 0;
  private sliceThickness = 0;
  private sliceUnitLabels: HTMLElement[] = [];

  constructor(
    private sim: Simulation,
    private view: ViewState,
    private getPos: () => [number, number, number],
    private units: Units,
    private setSlice: (samples: WorkspaceSamples | null, plane: WorkspaceSlicePlane, offset: number, thickness: number) => void,
  ) {
    const count = h('select', { class: 'sel' },
      h('option', { value: 10000 }, '10 000 samples'), h('option', { value: 40000, selected: true }, '40 000 samples'), h('option', { value: 100000 }, '100 000 samples'));
    count.value = '40000';
    const toggle = h('input', { type: 'checkbox' });
    toggle.addEventListener('change', () => view.set('workspace', toggle.checked));
    view.onChange((flag, value) => {
      if (flag === 'workspace') toggle.checked = value;
    });

    this.plane = h('select', { class: 'sel' },
      h('option', { value: 'XZ' }, 'XZ (fixed Y)'),
      h('option', { value: 'XY', selected: true }, 'XY (fixed Z)'),
      h('option', { value: 'YZ' }, 'YZ (fixed X)'));
    this.plane.value = 'XY';
    this.offsetRange = h('input', { type: 'range', class: 'slider', disabled: true });
    this.offsetNumber = numberField({ value: 0, step: 0.001 });
    this.thicknessRange = h('input', { type: 'range', class: 'slider', disabled: true });
    this.thicknessNumber = numberField({ value: 0, min: 0, step: 0.001 });
    const sliceUnit = () => {
      const label = h('span', { class: 'unit' }, this.units.label);
      this.sliceUnitLabels.push(label);
      return label;
    };
    const updateSlice = () => this.updateSlice();
    this.plane.addEventListener('change', () => { this.configureSliceControls(); updateSlice(); });
    this.offsetRange.addEventListener('input', () => {
      this.sliceOffset = this.units.fromDisplay(parseFloat(this.offsetRange.value));
      this.offsetNumber.value = this.offsetRange.value;
      updateSlice();
    });
    this.offsetNumber.addEventListener('input', () => {
      this.sliceOffset = this.units.fromDisplay(parseFloat(this.offsetNumber.value));
      this.offsetRange.value = this.offsetNumber.value;
      updateSlice();
    });
    this.thicknessRange.addEventListener('input', () => {
      this.sliceThickness = this.units.fromDisplay(parseFloat(this.thicknessRange.value));
      this.thicknessNumber.value = this.thicknessRange.value;
      updateSlice();
    });
    this.thicknessNumber.addEventListener('input', () => {
      this.sliceThickness = this.units.fromDisplay(parseFloat(this.thicknessNumber.value));
      this.thicknessRange.value = this.thicknessNumber.value;
      updateSlice();
    });

    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Workspace (approximate)', tip('Random joint vectors within the limits are passed through FK; the resulting tool positions form a point cloud. It is a Monte-Carlo approximation, not an exact boundary.')),
      h('div', { class: 'field' }, h('label', {}, 'Samples'), count),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn primary', onclick: () => { sim.generateWorkspace(parseInt(count.value, 10)); view.set('workspace', true); toggle.checked = true; } }, 'Generate'),
        h('button', { class: 'btn', onclick: () => this.checkTarget() }, 'Check IK target')),
      h('label', { class: 'check' }, toggle, ' Show workspace'),
      this.info,
      this.boundsTable,
      h('div', { class: 'workspace-caption' }, 'Sampled extent — approximation (lower bound of the true extent).'),
      h('div', { class: 'workspace-slice' },
        h('h4', {}, 'Cross-section slice'),
        h('div', { class: 'field' }, h('label', {}, 'Plane'), this.plane),
        h('div', { class: 'field' }, h('label', {}, 'Offset'), this.offsetNumber, sliceUnit()),
        this.offsetRange,
        h('div', { class: 'field' }, h('label', {}, 'Thickness'), this.thicknessNumber, sliceUnit()),
        this.thicknessRange,
        h('div', { class: 'note' }, 'The highlighted section contains sampled points inside the selected slab. Toggle “Workspace slice” in the viewport.')),
      this.check,
      h('div', { class: 'note' }, 'Sampled cloud is sparse near its edges and may miss thin regions. Unreachability is judged by the IK solver, not by this cloud.'));

    sim.on('workspace', (ws) => {
      this.check.textContent = '';
      this.samples = ws;
      this.info.textContent = ws
        ? `${ws.count} points · sampled radius ${this.format(ws.minRadius)}–${this.format(ws.maxRadius)}`
        : 'Not generated (configuration changed).';
      this.renderBounds(ws);
      this.configureSliceControls();
      this.updateSlice();
      if (!ws) {
        view.set('workspace', false);
        view.set('workspaceBox', false);
        view.set('workspaceDims', false);
        view.set('workspaceSlice', false);
      }
    });
    units.on('change', () => {
      this.sliceUnitLabels.forEach((label) => { label.textContent = this.units.label; });
      this.renderBounds(this.samples);
      this.configureSliceControls();
    });
  }

  checkTarget(): void {
    const r = this.sim.checkTarget(this.getPos());
    if (!r) { this.check.textContent = 'Generate the workspace first.'; return; }
    this.check.className = `small ${r.inside ? 'ok-text' : 'warn-text'}`;
    this.check.textContent = r.inside
      ? `Target lies in an occupied ${this.format(r.voxel)} cell of the sampled workspace (nearest sample ${this.format(r.nearest)}).`
      : `No sample in the target's ${this.format(r.voxel)} cell (nearest ${this.format(r.nearest)}) — probably outside the workspace; confirm with IK.`;
  }

  private format(metres: number): string {
    return `${fmt(this.units.toDisplay(metres), this.units.decimals)} ${this.units.label}`;
  }

  private renderBounds(ws: WorkspaceSamples | null): void {
    if (!ws) {
      this.boundsTable.replaceChildren();
      return;
    }
    const { min, max, extent, maxRadius } = workspaceExtents(ws);
    this.boundsTable.replaceChildren(
      h('thead', {}, h('tr', {}, h('th', {}, 'Axis'), h('th', {}, 'Min'), h('th', {}, 'Max'), h('th', {}, 'Extent'))),
      h('tbody', {},
        ...AXES.map((axis, i) => h('tr', {}, h('th', {}, axis), h('td', {}, this.format(min[i])), h('td', {}, this.format(max[i])), h('td', {}, this.format(extent[i])))),
        h('tr', {}, h('th', {}, 'Max radius'), h('td', { colspan: 3 }, this.format(maxRadius)))),
    );
  }

  private configureSliceControls(): void {
    const ws = this.samples;
    const enabled = ws !== null;
    this.offsetRange.disabled = !enabled;
    this.offsetNumber.disabled = !enabled;
    this.thicknessRange.disabled = !enabled;
    this.thicknessNumber.disabled = !enabled;
    if (!ws) return;

    const axis = NORMAL_AXIS[this.plane.value as WorkspaceSlicePlane];
    const { min, max, extent } = workspaceExtents(ws);
    const low = this.units.toDisplay(min[axis]);
    const high = this.units.toDisplay(max[axis]);
    const offsetStep = this.units.toDisplay(ws.voxelSize / 4);
    this.offsetRange.min = String(low);
    this.offsetRange.max = String(high);
    this.offsetRange.step = String(offsetStep);
    this.offsetNumber.min = String(low);
    this.offsetNumber.max = String(high);
    this.offsetNumber.step = String(offsetStep);
    if (this.sliceOffset < min[axis] || this.sliceOffset > max[axis]) this.sliceOffset = (min[axis] + max[axis]) / 2;
    this.offsetRange.value = String(this.units.toDisplay(this.sliceOffset));
    this.offsetNumber.value = this.offsetRange.value;

    const minThickness = ws.voxelSize / 4;
    const maxThickness = Math.max(minThickness, ...extent);
    if (this.sliceThickness < minThickness || this.sliceThickness > maxThickness) this.sliceThickness = ws.voxelSize;
    this.thicknessRange.min = String(this.units.toDisplay(minThickness));
    this.thicknessRange.max = String(this.units.toDisplay(maxThickness));
    this.thicknessRange.step = String(offsetStep);
    this.thicknessNumber.min = this.thicknessRange.min;
    this.thicknessNumber.max = this.thicknessRange.max;
    this.thicknessNumber.step = this.thicknessRange.step;
    this.thicknessRange.value = String(this.units.toDisplay(this.sliceThickness));
    this.thicknessNumber.value = this.thicknessRange.value;
  }

  private updateSlice(): void {
    if (!Number.isFinite(this.sliceOffset) || !Number.isFinite(this.sliceThickness)) return;
    if (this.samples) {
      const axis = NORMAL_AXIS[this.plane.value as WorkspaceSlicePlane];
      const { min, max, extent } = workspaceExtents(this.samples);
      this.sliceOffset = Math.min(max[axis], Math.max(min[axis], this.sliceOffset));
      const minThickness = this.samples.voxelSize / 4;
      const maxThickness = Math.max(minThickness, ...extent);
      this.sliceThickness = Math.min(maxThickness, Math.max(minThickness, this.sliceThickness));
    }
    this.setSlice(this.samples, this.plane.value as WorkspaceSlicePlane, this.sliceOffset, this.sliceThickness);
  }
}
