import { ENVIRONMENT_SETTINGS } from '../core/EnvironmentSettings';
import { EnvironmentConfig, MountPresetName, mountPreset } from '../core/RobotConfig';
import { CollisionMode, Simulation } from '../core/Simulation';
import { ViewState } from './ViewState';
import { h, numberField } from './dom';

const mountPresetNames: Array<[MountPresetName, string]> = [
  ['back-center', 'Back centre'],
  ['back-left', 'Back left'],
  ['back-right', 'Back right'],
  ['center', 'Table centre'],
];

export class EnvironmentPanel {
  readonly element: HTMLElement;

  constructor(sim: Simulation, view: ViewState) {
    const mode = h('select', { class: 'sel' },
      h('option', { value: 'stop' }, 'Stop at contact'),
      h('option', { value: 'warn' }, 'Warn only'),
      h('option', { value: 'off' }, 'Off'));
    mode.value = sim.collisionMode;
    const tableVisible = h('input', { type: 'checkbox', checked: view.get('table') });
    const preset = h('select', { class: 'sel' },
      h('option', { value: '' }, 'Custom'),
      ...mountPresetNames.map(([value, label]) => h('option', { value }, label)));
    const badge = h('span', { class: 'badge warn hidden' });
    const error = h('div', { class: 'field-error', role: 'status' });
    const initialEnvironment = sim.config.environment;
    const tableLimits = ENVIRONMENT_SETTINGS.tableLimits;
    const millimetresPerMetre = ENVIRONMENT_SETTINGS.millimetresPerMetre;
    const inputStep = ENVIRONMENT_SETTINGS.dimensionInputStepMillimetres;
    const dimensionInputs = {
      width: numberField({ value: initialEnvironment.table.width * millimetresPerMetre, min: tableLimits.width.min * millimetresPerMetre, max: tableLimits.width.max * millimetresPerMetre, step: inputStep, cls: 'num environment-num' }),
      depth: numberField({ value: initialEnvironment.table.depth * millimetresPerMetre, min: tableLimits.depth.min * millimetresPerMetre, max: tableLimits.depth.max * millimetresPerMetre, step: inputStep, cls: 'num environment-num' }),
      height: numberField({ value: initialEnvironment.table.height * millimetresPerMetre, min: tableLimits.height.min * millimetresPerMetre, max: tableLimits.height.max * millimetresPerMetre, step: inputStep, cls: 'num environment-num' }),
      backInset: numberField({ value: initialEnvironment.mount.backInset * millimetresPerMetre, step: inputStep, cls: 'num environment-num' }),
      lateral: numberField({ value: initialEnvironment.mount.lateral * millimetresPerMetre, step: inputStep, cls: 'num environment-num' }),
    };

    const setMode = () => {
      const selected = mode.value;
      if (selected === 'stop' || selected === 'warn' || selected === 'off') sim.setCollisionMode(selected as CollisionMode);
    };
    const cloneEnvironment = (): EnvironmentConfig => JSON.parse(JSON.stringify(sim.config.environment)) as EnvironmentConfig;
    const updateMountPreset = () => {
      const selected = preset.value;
      if (!mountPresetNames.some(([value]) => value === selected)) return;
      const environment = cloneEnvironment();
      environment.mount = mountPreset(selected as MountPresetName, environment.table);
      applyEnvironment(environment);
    };
    const applyEnvironment = (environment: EnvironmentConfig): void => {
      const result = sim.setEnvironment(environment);
      error.textContent = result ?? '';
      if (result) refreshInputs();
    };
    const updateDimension = (key: keyof typeof dimensionInputs): void => {
      const value = Number(dimensionInputs[key].value) / millimetresPerMetre;
      const environment = cloneEnvironment();
      if (key === 'width' || key === 'depth' || key === 'height') environment.table[key] = value;
      else environment.mount[key] = value;
      applyEnvironment(environment);
    };
    const refreshInputs = (clearError = false): void => {
      const { table, mount } = sim.config.environment;
      dimensionInputs.width.value = String(table.width * millimetresPerMetre);
      dimensionInputs.depth.value = String(table.depth * millimetresPerMetre);
      dimensionInputs.height.value = String(table.height * millimetresPerMetre);
      dimensionInputs.backInset.value = String(mount.backInset * millimetresPerMetre);
      dimensionInputs.lateral.value = String(mount.lateral * millimetresPerMetre);
      const basePlateHalfSize = sim.config.visual.baseRadius + ENVIRONMENT_SETTINGS.basePlateMargin;
      dimensionInputs.backInset.min = String(basePlateHalfSize * millimetresPerMetre);
      dimensionInputs.backInset.max = String((table.depth - basePlateHalfSize) * millimetresPerMetre);
      dimensionInputs.lateral.min = String((-table.width / 2 + basePlateHalfSize) * millimetresPerMetre);
      dimensionInputs.lateral.max = String((table.width / 2 - basePlateHalfSize) * millimetresPerMetre);
      const matched = mountPresetNames.find(([name]) => {
        const value = mountPreset(name, table);
        return Math.abs(value.backInset - mount.backInset) < ENVIRONMENT_SETTINGS.geometryTolerance &&
          Math.abs(value.lateral - mount.lateral) < ENVIRONMENT_SETTINGS.geometryTolerance;
      });
      preset.value = matched?.[0] ?? '';
      if (clearError) error.textContent = '';
    };

    mode.addEventListener('change', setMode);
    tableVisible.addEventListener('change', () => view.set('table', tableVisible.checked));
    preset.addEventListener('change', updateMountPreset);
    for (const key of Object.keys(dimensionInputs) as Array<keyof typeof dimensionInputs>) {
      dimensionInputs[key].addEventListener('change', () => updateDimension(key));
    }
    view.onChange((flag, visible) => {
      if (flag === 'table') tableVisible.checked = visible;
    });
    sim.on('config', () => refreshInputs(true));
    sim.on('collision', (hits) => {
      badge.classList.toggle('hidden', hits.length === 0);
      badge.textContent = hits.length ? `J${hits[0].jointIndex} · ${hits[0].obstacle}` : '';
    });
    refreshInputs();

    const field = (label: string, input: HTMLInputElement): HTMLElement =>
      h('label', { class: 'field environment-field' },
        h('span', {}, label), input, h('span', { class: 'unit' }, 'mm'));
    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Environment'),
      h('label', { class: 'field' }, h('span', {}, 'Collision mode'), mode),
      h('label', { class: 'check' }, tableVisible, 'Show table'),
      h('label', { class: 'field' }, h('span', {}, 'Robot mount'), preset),
      h('div', { class: 'environment-fields' },
        field('Table width (Y)', dimensionInputs.width),
        field('Table depth (X)', dimensionInputs.depth),
        field('Table height', dimensionInputs.height),
        field('Back inset', dimensionInputs.backInset),
        field('Lateral (+Y left)', dimensionInputs.lateral)),
      error,
      badge);
  }
}
