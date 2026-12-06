import { COLLISION_MARGIN } from '../core/Collision';
import { cloneConfig, mountPreset, MountPresetName } from '../core/RobotConfig';
import { Simulation } from '../core/Simulation';
import { Units } from '../core/Units';
import {
  createTableReachMapTask,
  ReachMapProgress,
  TABLE_REACH_MAP_DEFAULTS,
  TableReachMapApproach,
} from '../kinematics/TableReachMap';
import { ReachMapView } from '../visualization/ReachMap';
import { fmt, h, numberField } from './dom';
import { ViewState } from './ViewState';

interface ReachMapTaskEntry {
  label: string;
  task: ReturnType<typeof createTableReachMapTask>;
  progress: ReachMapProgress | null;
}

const MOUNT_PRESETS: Array<[MountPresetName, string]> = [
  ['back-center', 'Back centre'],
  ['back-left', 'Back left'],
  ['back-right', 'Back right'],
  ['center', 'Table centre'],
];

/** Runs bounded reach-map jobs without blocking the viewport animation loop. */
export class TableReachMapPanel {
  readonly element: HTMLElement;
  private approach: HTMLSelectElement;
  private spacingInput: HTMLInputElement;
  private heightInput: HTMLInputElement;
  private progressText = h('div', { class: 'small muted' });
  private progressFill = h('div', { class: 'bar-fill' });
  private cancelButton: HTMLButtonElement;
  private resultsTable = h('table', { class: 'workspace-bounds reach-map-results' });
  private status = h('div', { class: 'note' }, 'Not generated.');
  private tasks: ReachMapTaskEntry[] = [];
  private taskIndex = 0;
  private frame = 0;
  private totalWork = 0;
  private processedWork = 0;
  private generation = 0;
  private spacing = TABLE_REACH_MAP_DEFAULTS.spacing;
  private height: number;
  private comparison = false;
  private readonly spacingUnit: HTMLElement;
  private readonly heightUnit: HTMLElement;

  constructor(
    private sim: Simulation,
    private units: Units,
    private viewState: ViewState,
    private reachMapView: ReachMapView,
  ) {
    this.height = Math.max(
      TABLE_REACH_MAP_DEFAULTS.z,
      sim.config.visual.gripperCollisionRadius + 2 * COLLISION_MARGIN,
    );
    this.spacingUnit = h('span', { class: 'unit reach-map-unit' }, units.label);
    this.heightUnit = h('span', { class: 'unit reach-map-unit' }, units.label);
    this.approach = h('select', { class: 'sel' },
      h('option', { value: 'any' }, 'Any orientation'),
      h('option', { value: 'down' }, 'Tool pointing down'));
    this.approach.value = TABLE_REACH_MAP_DEFAULTS.approach;
    this.spacingInput = numberField({ value: Number(fmt(units.toDisplay(this.spacing), units.decimals)), min: 0, step: units.toDisplay(0.01) });
    this.heightInput = numberField({ value: Number(fmt(units.toDisplay(this.height), units.decimals)), step: units.toDisplay(0.001) });
    this.cancelButton = h('button', { class: 'btn', hidden: true, onclick: () => this.cancel('Reach-map run cancelled.') }, 'Cancel');

    this.element = h('section', { class: 'card table-reach-map-panel' },
      h('h3', {}, 'Table reach map'),
      h('div', { class: 'field' }, h('label', {}, 'Approach'), this.approach),
      h('div', { class: 'field' }, h('label', {}, 'TCP height'), this.heightInput, this.heightUnit),
      h('div', { class: 'field' }, h('label', {}, 'Grid spacing'), this.spacingInput, this.spacingUnit),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn primary', onclick: () => this.runMap() }, 'Generate reach map'),
        h('button', { class: 'btn', onclick: () => this.compareMounts() }, 'Compare mount presets'),
        this.cancelButton),
      h('label', { class: 'check' }, h('input', {
        type: 'checkbox',
        checked: viewState.get('reachMap'),
        onchange: (event: Event) => viewState.set('reachMap', (event.currentTarget as HTMLInputElement).checked),
      }), ' Show reach map'),
      this.progressText,
      h('div', { class: 'bar' }, this.progressFill),
      this.status,
      this.resultsTable,
      h('div', { class: 'reach-map-legend' },
        h('span', {}, h('i', { class: 'reach-swatch solved' }), ' Solved'),
        h('span', {}, h('i', { class: 'reach-swatch unsolved' }), ' Not solved')),
      h('div', { class: 'note' }, 'Not solved does not prove unreachable. Reach checks include the configured collision approximation.'),
    );

    this.spacingInput.addEventListener('change', () => this.readInputs());
    this.heightInput.addEventListener('change', () => this.readInputs());
    units.on('change', () => this.syncUnits());
    viewState.onChange((flag, visible) => {
      if (flag === 'reachMap') {
        this.reachMapView.setVisible(visible);
        const toggle = this.element.querySelector<HTMLInputElement>('input[type="checkbox"]');
        if (toggle) toggle.checked = visible;
      }
    });
    sim.on('workspace', (workspace) => {
      if (!workspace) this.clearForConfigChange();
    });
    sim.on('config', () => this.clearForConfigChange());
  }

  private readInputs(): boolean {
    const spacing = this.units.fromDisplay(Number.parseFloat(this.spacingInput.value));
    const height = this.units.fromDisplay(Number.parseFloat(this.heightInput.value));
    if (!Number.isFinite(spacing) || spacing <= 0 || !Number.isFinite(height)) {
      this.status.className = 'field-error';
      this.status.textContent = 'Grid spacing must be positive and TCP height must be finite.';
      return false;
    }
    this.spacing = spacing;
    this.height = height;
    return true;
  }

  private syncUnits(): void {
    this.spacingInput.value = fmt(this.units.toDisplay(this.spacing), this.units.decimals);
    this.spacingInput.step = String(this.units.toDisplay(0.01));
    this.heightInput.value = fmt(this.units.toDisplay(this.height), this.units.decimals);
    this.heightInput.step = String(this.units.toDisplay(0.001));
    this.element.querySelectorAll<HTMLElement>('.reach-map-unit').forEach((label) => {
      label.textContent = this.units.label;
    });
  }

  private runMap(): void {
    if (!this.readInputs()) return;
    this.reachMapView.setResult(null, this.sim.config);
    this.viewState.set('reachMap', false);
    const task = createTableReachMapTask(this.sim.config, {
      spacing: this.spacing,
      approach: this.approach.value as TableReachMapApproach,
      z: this.height,
    });
    this.startTasks([{ label: 'Table', task, progress: null }], false);
  }

  private compareMounts(): void {
    if (!this.readInputs()) return;
    const tasks = MOUNT_PRESETS.map(([name, label]) => {
      const config = cloneConfig(this.sim.config);
      config.environment.mount = mountPreset(name, config.environment.table);
      return {
        label,
        task: createTableReachMapTask(config, {
          spacing: TABLE_REACH_MAP_DEFAULTS.comparisonSpacing,
          approach: 'down',
          z: this.height,
        }),
        progress: null,
      };
    });
    this.startTasks(tasks, true);
  }

  private startTasks(tasks: ReachMapTaskEntry[], comparison: boolean): void {
    this.cancel(undefined);
    this.tasks = tasks;
    this.taskIndex = 0;
    this.totalWork = tasks.reduce((sum, item) => sum + item.task.total, 0);
    this.processedWork = 0;
    this.comparison = comparison;
    this.resultsTable.replaceChildren();
    this.cancelButton.hidden = false;
    this.progressFill.style.width = '0%';
    this.progressText.textContent = '';
    this.status.className = 'note';
    this.status.textContent = comparison ? 'Comparing mount presets…' : 'Sampling table points…';
    const generation = ++this.generation;
    const update = () => {
      if (generation !== this.generation) return;
      let budget = TABLE_REACH_MAP_DEFAULTS.chunkSize;
      while (budget > 0 && this.taskIndex < this.tasks.length) {
        const entry = this.tasks[this.taskIndex];
        const remaining = entry.task.total - (entry.progress?.processed ?? 0);
        const count = Math.min(budget, remaining);
        const previous = entry.progress?.processed ?? 0;
        entry.progress = entry.task.step(count);
        this.processedWork += entry.progress.processed - previous;
        budget -= count;
        if (entry.progress.done) this.taskIndex++;
      }
      const percent = this.totalWork ? (this.processedWork / this.totalWork) * 100 : 100;
      this.progressFill.style.width = `${Math.min(100, percent)}%`;
      this.progressText.textContent = `${this.processedWork} / ${this.totalWork} points (${fmt(percent, 1)}%)`;
      if (this.taskIndex < this.tasks.length) {
        this.frame = requestAnimationFrame(update);
        return;
      }
      this.cancelButton.hidden = true;
      this.finishTasks();
    };
    this.frame = requestAnimationFrame(update);
  }

  private finishTasks(): void {
    if (this.comparison) {
      this.renderComparison();
      this.status.textContent = 'Mount comparison complete.';
      return;
    }
    const result = this.tasks[0]?.progress?.result;
    if (!result) {
      this.status.textContent = 'Reach map did not produce a result.';
      return;
    }
    this.reachMapView.setResult(result, this.sim.config);
    this.viewState.set('reachMap', true);
    this.status.textContent =
      `Coverage ${fmt(result.coverage, 1)}% · maximum solved radius ${this.units.toDisplay(result.maximumSolvedRadius).toFixed(this.units.decimals)} ${this.units.label}.`;
  }

  private renderComparison(): void {
    this.resultsTable.replaceChildren(
      h('thead', {}, h('tr', {}, h('th', {}, 'Mount preset'), h('th', {}, 'Coverage'))),
      h('tbody', {}, ...this.tasks.map(({ label, progress }) => {
        const result = progress?.result;
        return h('tr', {}, h('th', {}, label), h('td', {}, result ? `${fmt(result.coverage, 1)}%` : '—'));
      })),
    );
  }

  private cancel(message: string | undefined): void {
    if (this.frame) cancelAnimationFrame(this.frame);
    this.frame = 0;
    this.tasks.forEach(({ task }) => task.cancel());
    this.tasks = [];
    this.generation++;
    this.cancelButton.hidden = true;
    if (message) {
      this.status.className = 'note';
      this.status.textContent = message;
    }
  }

  private clearForConfigChange(): void {
    this.cancel(undefined);
    this.reachMapView.setResult(null, this.sim.config);
    this.viewState.set('reachMap', false);
    this.resultsTable.replaceChildren();
    this.progressFill.style.width = '0%';
    this.progressText.textContent = '';
    this.status.textContent = 'Configuration changed; generate a new reach map.';
  }
}
