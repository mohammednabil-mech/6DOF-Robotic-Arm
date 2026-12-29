import { ManipulationObject } from '../core/ManipulationObject';
import { Simulation } from '../core/Simulation';
import { Units } from '../core/Units';
import { CONTACT_TOLERANCE } from '../collision/CollisionChecker';
import { binContainment } from '../manipulation/ManipulationPlanner';
import { h, numberField } from './dom';

/** Controls object editing and the existing simulation-backed pick-and-place workflow. */
export class ManipulationPanel {
  readonly element: HTMLElement;
  private readonly editMessage: HTMLElement;

  constructor(sim: Simulation, units: Units, onObjectSelected: (objectId: string | null) => void) {
    const objects = sim.manipulation.getObjects();
    let hasCapturedDestination = false;
    const objectSelect = h('select', { class: 'sel', 'aria-label': 'Object to pick or edit' },
      h('option', { value: '' }, 'Select an object'),
      ...objects.map((object) => h('option', { value: object.id }, `${object.shape} · ${object.id}`)));
    const status = h('div', { class: 'msg' });
    const editor = h('div', { class: 'object-editor' });
    const editMessage = h('div', { class: 'field-error', role: 'status', 'aria-live': 'polite' });
    this.editMessage = editMessage;
    const destination = h('div', { class: 'note' }, 'No destination selected. Move the target ball, then capture its position.');
    let captured: [number, number] | null = null;
    let capturedSource: 'target' | 'bin' = 'target';
    const showDestination = (): void => {
      if (!captured || !hasCapturedDestination) return;
      const [x, y] = captured.map((value) => units.toDisplay(value).toFixed(units.unit === 'mm' ? 1 : 4));
      destination.textContent = capturedSource === 'bin'
        ? `Object centre destination inside the collection bin: X ${x}, Y ${y} ${units.label}, resting on the bin floor (a free spot chosen to leave room for the other objects; the arm uses the first one it can reach).`
        : `Object centre destination from the target ball: X ${x}, Y ${y} ${units.label} (height follows the table or bin floor there).`;
    };
    units.on('change', showDestination);
    const captureButton = h('button', { class: 'btn', onclick: () => {
      sim.manipulation.setDestination(sim.ikTarget.position);
      hasCapturedDestination = true;
      captured = [sim.ikTarget.position[0], sim.ikTarget.position[1]];
      capturedSource = 'target';
      showDestination();
      refresh();
    } }, 'Use current target position');
    const binButton = h('button', { class: 'btn', onclick: () => {
      const result = sim.manipulation.setBinDestination();
      if (!result.ok) {
        hasCapturedDestination = false;
        destination.textContent = result.message;
      } else {
        hasCapturedDestination = true;
        captured = [result.position[0], result.position[1]];
        capturedSource = 'bin';
        showDestination();
      }
      refresh();
    } }, 'Place in collection bin');
    // "All three": runs the single-object workflow once per object that is not yet in the bin.
    let queue: string[] = [];
    let total = 0; // objects in the current "all three" run; 0 when no such run is active
    let current = 0;
    const placeNext = (): void => {
      const id = queue.shift();
      if (!id) return;
      current++;
      sim.manipulation.selectObject(id);
      onObjectSelected(id);
      objectSelect.value = id;
      renderEditor(sim.manipulation.getObject(id));
      const result = sim.manipulation.setBinDestination();
      if (!result.ok) {
        queue = [];
        destination.textContent = result.message;
        refresh();
        return;
      }
      hasCapturedDestination = true;
      captured = [result.position[0], result.position[1]];
      capturedSource = 'bin';
      showDestination();
      sim.manipulation.start();
      refresh();
    };
    const allButton = h('button', { class: 'btn primary', onclick: () => {
      queue = objects.map((object) => object.id).filter((id) => !isInBin(sim.manipulation.getObject(id)!));
      total = queue.length;
      current = 0;
      placeNext();
      if (!total) status.textContent = 'All objects are already in the bin. Press "Reset objects" to run again.';
    } }, 'Pick and place all three');
    const isInBin = (object: ManipulationObject): boolean => binContainment(sim.config, object, CONTACT_TOLERANCE).inside;
    const startButton = h('button', { class: 'btn primary', onclick: () => { queue = []; total = 0; sim.manipulation.start(); } }, 'Start pick and place');
    const pauseButton = h('button', { class: 'btn', onclick: () => sim.manipulation.pause() }, 'Pause');
    const resumeButton = h('button', { class: 'btn', onclick: () => sim.manipulation.resume() }, 'Resume');
    const cancelButton = h('button', { class: 'btn', onclick: () => { queue = []; total = 0; sim.manipulation.cancel(); } }, 'Cancel');
    const recoverButton = h('button', { class: 'btn', onclick: () => sim.manipulation.recover() }, 'Recover');
    const resetButton = h('button', { class: 'btn', onclick: () => {
      queue = [];
      total = 0;
      sim.manipulation.resetObjects();
      objectSelect.value = '';
      onObjectSelected(null);
      hasCapturedDestination = false;
      destination.textContent = 'No destination selected. Move the target ball, then capture its position.';
      renderEditor(null);
      refresh();
    } }, 'Reset objects');

    const renderEditor = (object: ManipulationObject | null): void => {
      editor.replaceChildren();
      editMessage.textContent = '';
      if (!object) return;
      const dimensionFields = object.shape === 'box'
        ? [{ label: 'X dimension', value: object.size[0] * 1000, key: 'x' }, { label: 'Y dimension', value: object.size[1] * 1000, key: 'y' }, { label: 'Z dimension', value: object.size[2] * 1000, key: 'z' }]
        : object.shape === 'cylinder'
          ? [{ label: 'Diameter', value: object.size[0] * 1000, key: 'diameter' }, { label: 'Height', value: object.size[2] * 1000, key: 'height' }]
          : [{ label: 'Diameter', value: object.size[0] * 1000, key: 'diameter' }];
      const fields = new Map<string, HTMLInputElement>();
      const fieldRow = (label: string, key: string, value: number): HTMLElement => {
        const input = numberField({ value, step: 'any', cls: 'num cell' });
        input.dataset.editField = key;
        input.setAttribute('aria-label', `${label} (mm)`);
        fields.set(key, input);
        return h('div', { class: 'field' }, h('label', {}, label), input, h('span', { class: 'unit' }, 'mm'));
      };
      const validateDraft = (): ReturnType<typeof sim.manipulation.validateObjectEdit> => {
        const read = (key: string): number => fields.get(key)!.valueAsNumber / 1000;
        if ([...fields.values()].some((input) => input.value.trim() === '' || !Number.isFinite(input.valueAsNumber))) {
          return { valid: false, message: 'Numeric fields: enter a finite value in mm.', position: null, size: null };
        }
        const size: [number, number, number] = object.shape === 'box'
          ? [read('size-x'), read('size-y'), read('size-z')]
          : object.shape === 'cylinder'
            ? [read('diameter'), read('diameter'), read('height')]
            : [read('diameter'), read('diameter'), read('diameter')];
        return sim.manipulation.validateObjectEdit(object.id, { size });
      };
      const showValidation = (commit: boolean): void => {
        const result = validateDraft();
        editMessage.textContent = result.message ?? '';
        editMessage.className = result.message ? 'field-error' : '';
        if (commit && result.valid) {
          sim.manipulation.commitObjectEdit(object.id, { positionXY: result.position!.slice(0, 2) as [number, number], size: result.size! });
          renderEditor(sim.manipulation.getObject(object.id));
        }
      };
      dimensionFields.forEach(({ label, value, key }) => {
        const fieldKey = key === 'x' || key === 'y' || key === 'z' ? `size-${key}` : key;
        const inputRow = fieldRow(label, fieldKey, value);
        const input = fields.get(fieldKey)!;
        input.addEventListener('input', () => showValidation(false));
        input.addEventListener('change', () => showValidation(true));
        editor.append(inputRow);
      });
      const position = h('div', { class: 'field' },
        h('label', {}, 'Position'),
        h('output', {}, `X ${(object.position[0] * 1000).toFixed(1)} · Y ${(object.position[1] * 1000).toFixed(1)} · Z ${(object.position[2] * 1000).toFixed(1)} mm`));
      editor.prepend(h('div', { class: 'section-title' }, `${object.shape} · ${object.id}`), position);
      editor.append(h('div', { class: 'field' }, h('label', {}, 'Colour'), h('span', { class: 'object-colour' }, h('span', { class: 'swatch', style: `background:${object.color}` }), h('code', {}, object.color))));
      if (object.grasped) editMessage.textContent = 'Object: editing is unavailable while it is held.';
    };

    const refresh = (): void => {
      const state = sim.manipulation.getStatus();
      const containment = state.phase === 'done' ? sim.manipulation.getBinContainment() : null;
      const text = state.error ? `${state.message}: ${state.error}` : containment ? `${state.message}. ${containment.message}` : state.message;
      const finished = total > 0 && current === total && state.phase === 'done';
      status.textContent = finished ? `All ${total} of ${total} done. ${text}`
        : total ? `Object ${current} of ${total} · ${state.objectId}: ${text}` : text;
      const planning = !state.error && (state.phase === 'validation' || state.phase === 'feasibility' || state.phase === 'transfer-planning');
      status.classList.toggle('planning', planning);
      startButton.disabled = sim.manipulation.isRunningState() || !sim.manipulation.getSelectedObjectId() || !hasCapturedDestination;
      captureButton.disabled = sim.manipulation.isRunningState() || !sim.manipulation.getSelectedObjectId();
      binButton.disabled = captureButton.disabled;
      allButton.disabled = sim.manipulation.isRunningState() || !!sim.manipulation.getAttachedObjectId();
      pauseButton.disabled = !sim.manipulation.isRunningState() || sim.manipulation.isPausedState();
      resumeButton.disabled = !sim.manipulation.isPausedState();
      cancelButton.disabled = !sim.manipulation.isRunningState();
      resetButton.disabled = sim.manipulation.isRunningState();
      recoverButton.disabled = !sim.manipulation.canRecover();
      objectSelect.disabled = sim.manipulation.isRunningState();
      for (const input of editor.querySelectorAll<HTMLInputElement>('input')) input.disabled = sim.manipulation.isRunningState() || !!sim.manipulation.getAttachedObjectId();
    };

    objectSelect.addEventListener('change', () => {
      if (objectSelect.value) {
        sim.manipulation.selectObject(objectSelect.value);
        onObjectSelected(objectSelect.value);
        hasCapturedDestination = false;
        destination.textContent = 'No destination selected. Move the target ball, then capture its position.';
        renderEditor(sim.manipulation.getObject(objectSelect.value));
      } else {
        onObjectSelected(null);
        hasCapturedDestination = false;
        renderEditor(null);
      }
      refresh();
    });
    sim.manipulation.on('object-selected', (id) => {
      objectSelect.value = id;
      // Also emitted when a running job grasps its object: keep that job's destination on screen.
      if (!sim.manipulation.isRunningState()) {
        hasCapturedDestination = false;
        destination.textContent = 'No destination selected. Move the target ball, then capture its position.';
      }
      renderEditor(sim.manipulation.getObject(id));
      refresh();
    });
    sim.manipulation.on('object-released', (id) => { renderEditor(sim.manipulation.getObject(id)); refresh(); });
    sim.manipulation.on('phase-change', (phase) => {
      // The planner may pick another free bin spot than the first one offered: show the one it uses.
      const plan = sim.manipulation.getPlan();
      if (phase === 'pre-grasp' && plan && capturedSource === 'bin') {
        captured = [plan.destinationPose[0][3], plan.destinationPose[1][3]];
        showDestination();
      }
      refresh();
    });
    sim.manipulation.on('error', () => { queue = []; refresh(); });
    sim.manipulation.on('complete', () => { refresh(); placeNext(); });
    refresh();

    this.element = h('section', { class: 'card' },
      h('h3', {}, 'Pick and place'),
      h('div', { class: 'section' }, h('div', { class: 'section-title' }, '1 · Select object'), objectSelect, editor, editMessage),
      h('div', { class: 'section' }, h('div', { class: 'section-title' }, '2 · Set destination'), destination, h('div', { class: 'btn-row' }, captureButton, binButton)),
      h('div', { class: 'section' },
        h('div', { class: 'section-title' }, '3 · Run motion'),
        h('div', { class: 'btn-row' }, allButton, startButton, pauseButton, resumeButton, cancelButton, recoverButton, resetButton), status),
      h('p', { class: 'note' }, 'The whole motion is planned and collision-checked before the robot moves (top-down parallel-jaw grasp, 5 mm clearances). The target ball X, Y, or a free bin spot, is where the object centre is placed; a bin placement is verified against the whole object volume after release. Failures stop the robot where it is; Recover places a held object back or retreats.'));
  }

}
