import { DHRow } from '../kinematics/DHParameters';
import { Vec3, cross3, dot3, sub3, toDeg, toRad } from '../kinematics/Transformation';
import {
  DH_EXERCISE_SETTINGS, ExerciseSession, DHReference, FrameRuleResult, StudentFrame, extractDH,
  referenceFrames,
} from '../learning/DHExercise';
import { AppMode, ModeController } from '../core/Modes';
import { Simulation } from '../core/Simulation';
import { Units } from '../core/Units';
import { ExerciseViews } from '../visualization/ExerciseViews';
import { fmt, h, numberField } from './dom';
import { DH_EXERCISE_TEXT, DHExerciseLanguage } from './dhExerciseText';

const EXERCISE_ID = 'dh-frame-assignment';
const AXIS_OPTIONS: Array<[string, string, Vec3 | null]> = [
  ['', 'Choose direction…', null],
  ['x+', '+X', [1, 0, 0]], ['x-', '−X', [-1, 0, 0]],
  ['y+', '+Y', [0, 1, 0]], ['y-', '−Y', [0, -1, 0]],
  ['z+', '+Z', [0, 0, 1]], ['z-', '−Z', [0, 0, -1]],
  ['custom', 'Custom vector', null],
];
const DH_PARAMETERS = ['thetaOffset', 'd', 'a', 'alpha'] as const;
type DHParameter = typeof DH_PARAMETERS[number];

interface VectorChoice {
  element: HTMLElement;
  select: HTMLSelectElement;
  customFields: [HTMLInputElement, HTMLInputElement, HTMLInputElement];
  read(): Vec3;
  onChange(callback: () => void): void;
}

function vectorChoice(label: string): VectorChoice {
  const select = h('select', { class: 'sel', 'aria-label': label },
    ...AXIS_OPTIONS.map(([value, name]) => h('option', { value }, name)));
  const customFields = [0, 1, 2].map((index) =>
    numberField({
      value: 0, step: DH_EXERCISE_SETTINGS.axisVectorInputStep, cls: 'num tiny',
      title: `${label} component ${index + 1}`,
    })) as VectorChoice['customFields'];
  const custom = h('div', { class: 'dh-vector-custom' }, ...customFields);
  custom.hidden = true;
  select.addEventListener('change', () => { custom.hidden = select.value !== 'custom'; });
  const element = h('div', { class: 'dh-axis-input' }, select, custom);
  return {
    element,
    select,
    customFields,
    read: () => {
      const option = AXIS_OPTIONS.find(([value]) => value === select.value);
      if (select.value === 'custom') return customFields.map(readNumber) as Vec3;
      return option?.[2] ? [...option[2]] as Vec3 : [0, 0, 0];
    },
    onChange: (callback) => {
      select.addEventListener('change', callback);
      customFields.forEach((field) => field.addEventListener('input', callback));
    },
  };
}

function copyFrame(frame: StudentFrame): StudentFrame {
  return { x: [...frame.x] as Vec3, z: [...frame.z] as Vec3, o: [...frame.o] as Vec3 };
}

function readNumber(input: HTMLInputElement): number {
  return input.value.trim() === '' ? Number.NaN : Number(input.value);
}

/** Guided, non-spoiling standard-DH frame assignment workflow. */
export class DHExercisePanel {
  readonly element: HTMLElement;
  private readonly language = h('select', { class: 'sel', 'aria-label': 'Exercise language' },
    h('option', { value: 'en' }, 'English'),
    h('option', { value: 'ar' }, 'العربية'));
  private readonly concept = h('p', { class: 'dh-exercise-concept' });
  private readonly idleNote = h('p', { class: 'note' });
  private readonly definitionsElement = h('div', { class: 'dh-exercise-definitions' });
  private readonly zeroPoseNote = h('p', { class: 'note', hidden: true });
  private readonly status = h('div', { class: 'dh-exercise-status', role: 'status', 'aria-live': 'polite' });
  private readonly axisStage = h('section', { class: 'dh-exercise-stage' });
  private readonly frameStage = h('section', { class: 'dh-exercise-stage' });
  private readonly tableStage = h('section', { class: 'dh-exercise-stage' });
  private readonly verifyStage = h('section', { class: 'dh-exercise-stage' });
  private readonly resultArea = h('div', { class: 'dh-exercise-results' });
  private readonly solutionArea = h('div', { class: 'dh-exercise-solution', hidden: true });
  private readonly zChoices: Array<VectorChoice | null> = [null];
  private readonly xChoices: VectorChoice[] = [];
  private readonly stageNotes: HTMLElement[] = [];
  private readonly tableFields: Array<Record<DHParameter, HTMLInputElement>> = [];
  private tableHeader: HTMLElement | null = null;
  private readonly tableLengthHeaders: HTMLElement[] = [];
  private readonly originLabels: HTMLElement[] = [];
  private readonly table: DHRow[] = Array.from({ length: 6 }, (_, index) => ({
    name: `J${index + 1}`, thetaOffset: 0, d: 0, a: 0, alpha: 0,
  }));
  private readonly origins: Vec3[] = Array.from({ length: 5 }, () => [0, 0, 0]);
  private readonly xDirections: Vec3[] = Array.from({ length: 5 }, () => [0, 0, 0]);
  private readonly zDirections: Vec3[] = [[0, 0, 1], ...Array.from({ length: 5 }, () => [0, 0, 0] as Vec3)];
  private readonly axisFeedback = h('div', { class: 'dh-exercise-results' });
  private readonly frameFeedback = h('div', { class: 'dh-exercise-results' });
  private readonly tableFeedback = h('div', { class: 'dh-exercise-results' });
  private readonly fillFromFramesButton = h('button', {
    class: 'btn small',
    type: 'button',
    hidden: true,
    onclick: () => this.fillTableFromFrames(),
  }, 'Fill from my frames');
  private readonly jointAxesToggle = h('input', { type: 'checkbox' });
  private readonly previewSelect = h('select', { class: 'sel', 'aria-label': 'Preview selected frame axis' });
  private reference: DHReference | null = null;
  private session: ExerciseSession | null = null;
  private languageValue: DHExerciseLanguage = 'en';
  private hadFailedAttempt = false;
  private originDisplayFields: Array<[HTMLInputElement, HTMLInputElement, HTMLInputElement]> = [];
  private active = false;
  private lastRevealed = false;
  private lastActiveExercise: string | null = null;
  private referenceKey = '';

  constructor(
    private readonly sim: Simulation,
    private readonly units: Units,
    private readonly modes: ModeController,
    private readonly views: ExerciseViews,
  ) {
    this.buildStages();
    const languageControl = h('div', { class: 'field' }, h('label', {}, 'Concept language'), this.language);
    this.language.addEventListener('change', () => {
      this.languageValue = this.language.value === 'ar' ? 'ar' : 'en';
      this.renderConcept();
    });
    const zero = h('button', { class: 'btn small', type: 'button', onclick: () => sim.zeroPose() }, 'Go to zero pose');
    const jogButtons = sim.config.limits.map((_, index) => h('button', {
      class: 'btn small',
      type: 'button',
      title: `Jog J${index + 1} by +${DH_EXERCISE_SETTINGS.jointJogDegrees}° within its configured limits`,
      onclick: () => this.jogJoint(index),
    }, `Jog J${index + 1} +${DH_EXERCISE_SETTINGS.jointJogDegrees}°`));
    const physicalAxes = h('label', { class: 'check' },
      this.jointAxesToggle,
      'Show physical joint axes (not solution frames)');
    this.jointAxesToggle.addEventListener('change', () => {
      if (this.reference) this.views.setJointAxes(this.reference, this.jointAxesToggle.checked);
    });
    this.previewSelect.append(...Array.from({ length: 5 }, (_, index) => [
      h('option', { value: `${index}:x` }, `Frame ${index + 1} x axis`),
      h('option', { value: `${index}:z` }, `Frame ${index + 1} z axis`),
    ]).flat());
    this.previewSelect.addEventListener('change', () => this.updatePreview());

    this.element = h('section', {
      class: 'card dh-exercise-panel',
      'data-feature-id': 'panel:dhExercise',
    },
    h('h3', {}, 'DH Frame Assignment'),
    this.concept,
    this.idleNote,
    languageControl,
    h('div', { class: 'formula', dir: 'ltr' }, ...DH_EXERCISE_TEXT.formulas.map((formula) => h('div', {}, formula))),
    this.definitionsElement,
    h('div', { class: 'btn-row' }, zero, ...jogButtons),
    this.zeroPoseNote,
    physicalAxes,
    h('div', { class: 'field' }, h('label', {}, 'Preview axis'), this.previewSelect),
    this.axisStage,
    this.frameStage,
    this.tableStage,
    this.verifyStage,
    this.status,
    this.resultArea,
    this.solutionArea,
    h('div', { class: 'btn-row' },
      h('button', { class: 'btn', type: 'button', onclick: () => this.requestHint() }, 'Hint'),
      h('button', { class: 'btn', type: 'button', onclick: () => this.revealSolution() }, 'Show solution'),
      h('button', { class: 'btn', type: 'button', onclick: () => this.resetExercise() }, 'Reset exercise')),
    );

    modes.on('change', (state) => this.onModeChange(state.mode, state.activeExercise, state.revealed));
    sim.on('joints', () => this.syncPose());
    sim.on('config', () => {
      const currentKey = JSON.stringify([sim.config.dh, sim.config.limits]);
      if (this.modes.activeExercise === EXERCISE_ID && currentKey !== this.referenceKey) {
        this.initializeSession(this.modes.revealed);
      }
    });
    units.on('change', () => this.refreshUnitFields());
    this.renderConcept();
    this.onModeChange(modes.mode, modes.activeExercise, modes.revealed);
  }

  private buildStages(): void {
    const axisNote = h('p', { class: 'note' });
    const frameNote = h('p', { class: 'note' });
    const tableNote = h('p', { class: 'note' });
    const verifyNote = h('p', { class: 'note' });
    this.stageNotes.push(axisNote, frameNote, tableNote, verifyNote);
    this.axisStage.append(
      h('h4', {}, 'Stage 1 · Assign positive joint axes z(i−1)'),
      axisNote,
    );
    for (let joint = 1; joint <= 6; joint++) {
      if (joint === 1) {
        this.axisStage.append(h('div', { class: 'field' },
          h('label', {}, 'Joint 1 · z0'), h('span', { class: 'formula', dir: 'ltr' }, '+Z · given')));
        continue;
      }
      const choice = vectorChoice(`Joint ${joint} axis`);
      this.zChoices.push(choice);
      choice.onChange(() => {
        this.zDirections[joint - 1] = choice.read();
        this.syncStudentFrames();
      });
      this.axisStage.append(h('div', { class: 'dh-exercise-row' },
        h('label', {}, `Joint ${joint} · z${joint - 1}`), choice.element));
    }
    this.axisStage.append(
      h('div', { class: 'btn-row' }, h('button', {
        class: 'btn primary',
        type: 'button',
        onclick: () => this.checkAxes(),
      }, 'Check joint axes')),
      this.axisFeedback,
    );

    this.frameStage.append(
      h('h4', {}, 'Stage 2 · Assign x axes and origins'),
      frameNote,
    );
    for (let index = 0; index < 5; index++) {
      const choice = vectorChoice(`Frame ${index + 1} x axis`);
      this.xChoices.push(choice);
      choice.onChange(() => {
        this.xDirections[index] = choice.read();
        this.syncStudentFrames();
      });
      const fields = [0, 1, 2].map((axis) => numberField({
        value: 0, step: DH_EXERCISE_SETTINGS.coordinateInputStep, cls: 'num tiny',
        title: `Frame ${index + 1} origin ${['x', 'y', 'z'][axis]}`,
      })) as [HTMLInputElement, HTMLInputElement, HTMLInputElement];
      fields.forEach((field, axis) => {
        field.placeholder = ['x', 'y', 'z'][axis];
        field.setAttribute('aria-label', `Frame ${index + 1} origin ${['x', 'y', 'z'][axis]} in ${this.units.label}`);
      });
      this.originDisplayFields.push(fields);
      fields.forEach((field, axis) => field.addEventListener('input', () => {
        const value = readNumber(field);
        this.origins[index][axis] = Number.isFinite(value) ? this.units.fromDisplay(value) : Number.NaN;
        this.syncStudentFrames();
      }));
      const originLabel = h('span', { class: 'unit' }, `O${index + 1} (${this.units.label})`);
      this.originLabels.push(originLabel);
      this.frameStage.append(h('div', { class: 'dh-exercise-frame-row' },
        h('strong', {}, `Frame ${index + 1}`),
        h('div', { class: 'field' }, h('label', {}, 'x axis'), choice.element),
        h('div', { class: 'dh-origin-fields' },
          originLabel,
          ...fields.map((field, axis) => h('label', { class: 'dh-origin-input' },
            h('span', {}, ['x', 'y', 'z'][axis]),
            field)))));
    }
    this.frameStage.append(
      h('div', { class: 'btn-row' }, h('button', {
        class: 'btn primary',
        type: 'button',
        onclick: () => this.checkFrames(),
      }, 'Check frame rules')),
      this.frameFeedback,
    );

    const thetaHeader = h('span', {}, 'θ off (°)');
    const dHeader = h('span', {}, `d (${this.units.label})`);
    const aHeader = h('span', {}, `a (${this.units.label})`);
    const alphaHeader = h('span', {}, 'α (°)');
    this.tableLengthHeaders.push(dHeader, aHeader);
    this.tableHeader = h('div', { class: 'dh-table-head formula', dir: 'ltr' },
      h('span', {}, 'Joint'), thetaHeader, dHeader, aHeader, alphaHeader);
    this.tableStage.append(
      h('h4', {}, 'Stage 3 · Complete your DH table'),
      tableNote,
      this.tableHeader,
    );
    for (let index = 0; index < 6; index++) {
      const inputs = {} as Record<DHParameter, HTMLInputElement>;
      for (const parameter of DH_PARAMETERS) {
        inputs[parameter] = numberField({
          value: 0,
          step: DH_EXERCISE_SETTINGS.parameterInputStep,
          cls: 'num tiny',
          title: `J${index + 1} ${parameter}`,
        });
        inputs[parameter].addEventListener('input', () => {
          const value = readNumber(inputs[parameter]);
          this.table[index][parameter] = parameter === 'thetaOffset' || parameter === 'alpha'
            ? toRad(value)
            : this.units.fromDisplay(value);
          this.views.setStudentChain(this.table, this.sim.q);
        });
      }
      this.tableFields.push(inputs);
      this.tableStage.append(h('div', { class: 'dh-table-row' },
        h('strong', {}, `J${index + 1}`),
        inputs.thetaOffset,
        inputs.d,
        inputs.a,
        inputs.alpha));
    }
    const tableActions = h('div', { class: 'btn-row' },
      h('button', {
        class: 'btn primary',
        type: 'button',
        onclick: () => this.checkTable(),
      }, 'Check my table against my own frames'),
      this.fillFromFramesButton);
    this.tableStage.append(tableActions, this.tableFeedback);

    this.verifyStage.append(
      h('h4', {}, 'Stage 4 · Verify the robot function'),
      verifyNote,
      h('div', { class: 'btn-row' }, h('button', {
        class: 'btn primary',
        type: 'button',
        onclick: () => this.verify(),
      }, 'Verify solution')),
    );
  }

  private onModeChange(mode: AppMode, activeExercise: string | null, revealed: boolean): void {
    const exerciseRunning = activeExercise === EXERCISE_ID;
    const justStarted = exerciseRunning && this.lastActiveExercise !== EXERCISE_ID;
    if (exerciseRunning && (!this.session || justStarted || (this.lastRevealed && !revealed))) {
      this.initializeSession(revealed);
    }
    this.active = exerciseRunning && mode === 'learning';
    this.views.setActive(this.active);
    if (exerciseRunning && revealed && this.session && !this.session.isRevealed) this.session.reveal();
    this.lastRevealed = revealed;
    this.lastActiveExercise = activeExercise;
    this.solutionArea.hidden = !this.active || !revealed;
    if (!exerciseRunning) {
      this.views.setReference(this.reference ?? referenceFrames(this.sim.config.dh), false);
      this.views.setJointAxes(this.reference ?? referenceFrames(this.sim.config.dh), false);
    } else if (this.active) {
      this.syncStudentFrames();
      if (this.reference) {
        this.views.setReference(this.reference, revealed);
        this.views.setJointAxes(this.reference, this.jointAxesToggle.checked);
      }
    }
    this.renderStage();
    if (revealed && this.active) this.renderSolution();
  }

  private initializeSession(revealed = false): void {
    this.referenceKey = JSON.stringify([this.sim.config.dh, this.sim.config.limits]);
    this.reference = referenceFrames(this.sim.config.dh);
    this.session = new ExerciseSession(this.sim.config.dh, this.sim.config.limits);
    if (revealed) this.session.reveal();
    this.zChoices.slice(1).forEach((choice) => {
      if (choice) {
        choice.select.value = '';
        choice.customFields.forEach((field) => { field.value = '0'; });
        choice.select.dispatchEvent(new Event('change'));
      }
    });
    this.xChoices.forEach((choice) => {
      choice.select.value = '';
      choice.customFields.forEach((field) => { field.value = '0'; });
      choice.select.dispatchEvent(new Event('change'));
    });
    this.zDirections.splice(0, this.zDirections.length, [0, 0, 1], ...Array.from({ length: 5 }, () => [0, 0, 0] as Vec3));
    this.xDirections.forEach((_, index) => { this.xDirections[index] = [0, 0, 0]; });
    this.origins.forEach((_, index) => { this.origins[index] = [0, 0, 0]; });
    this.table.forEach((row) => {
      row.thetaOffset = row.d = row.a = row.alpha = 0;
    });
    this.reference.frames[6] && this.views.setGivenFrames(this.reference);
    this.hadFailedAttempt = false;
    this.axisFeedback.replaceChildren();
    this.frameFeedback.replaceChildren();
    this.tableFeedback.replaceChildren();
    this.resultArea.replaceChildren();
    this.status.replaceChildren();
    this.solutionArea.replaceChildren();
    this.solutionArea.hidden = !revealed;
    this.tableFields.forEach((inputs) => {
      DH_PARAMETERS.forEach((parameter) => { inputs[parameter].value = '0'; });
    });
    this.refreshUnitFields();
    this.views.setReference(this.reference, revealed);
    this.views.setJointAxes(this.reference, this.jointAxesToggle.checked);
    this.syncStudentFrames();
    this.views.setStudentChain(this.table, this.sim.q);
    this.renderStage();
    if (revealed) this.renderSolution();
  }

  private studentFrames(): StudentFrame[] {
    const firstFive = this.origins.map((origin, index) => ({
      o: [...origin] as Vec3,
      x: [...this.xDirections[index]] as Vec3,
      z: [...this.zDirections[index + 1]] as Vec3,
    }));
    const givenTool = this.reference?.frames[6];
    return givenTool ? [...firstFive, copyFrame(givenTool)] : firstFive;
  }

  private syncStudentFrames(): void {
    if (!this.reference) return;
    const atZero = this.sim.q.every((angle) => Math.abs(angle) < DH_EXERCISE_SETTINGS.zeroPoseJointTolerance);
    this.views.setStudentFrames(this.studentFrames(), !atZero);
    this.views.setStudentChain(this.table, this.sim.q);
    this.updatePreview();
    this.zeroPoseNote.hidden = atZero;
    this.zeroPoseNote.textContent = DH_EXERCISE_TEXT.frameAtZero[this.languageValue];
  }

  private syncPose(): void {
    if (!this.active) return;
    const atZero = this.views.updateRobotPose(this.sim.q);
    this.zeroPoseNote.hidden = atZero;
  }

  private updatePreview(): void {
    if (!this.reference || !this.active) return;
    const [frameText, axisName] = this.previewSelect.value.split(':');
    const index = Number(frameText);
    const frame = this.studentFrames()[index];
    if (!frame) return;
    this.views.setPreview(frame.o, axisName === 'x' ? frame.x : frame.z);
  }

  private checkAxes(): void {
    if (!this.session) return;
    const result = this.session.checkAxes(this.zDirections);
    this.hadFailedAttempt ||= !result.passed;
    this.renderRuleResult(result, this.axisFeedback);
    this.renderStage();
  }

  private checkFrames(): void {
    if (!this.session) return;
    const result = this.session.checkFrames(this.studentFrames());
    this.hadFailedAttempt ||= !result.passed;
    this.renderRuleResult(result, this.frameFeedback);
    this.renderStage();
  }

  private checkTable(): void {
    if (!this.session) return;
    if (!this.table.every((row) => DH_PARAMETERS.every((parameter) => Number.isFinite(row[parameter])))) {
      this.hadFailedAttempt = true;
      this.status.textContent = 'Enter finite values for all DH parameters before checking the table.';
      this.renderStage();
      this.setFillButtonVisible(true);
      return;
    }
    const result = this.session.checkTable(this.table, this.studentFrames());
    this.hadFailedAttempt ||= !result.passed;
    this.tableFeedback.replaceChildren(...result.rows.flatMap((row) => [
      h('div', { class: `dh-check-item ${row.passed ? 'pass' : 'fail'}` },
        `Row ${row.row}: ${row.passed ? 'matches the DH values derived from your frames' : 'does not match your frame derivation'}`),
      ...row.parameters.filter((parameter) => !parameter.passed).map((parameter) =>
        h('div', { class: 'small muted', dir: 'ltr' },
          `J${row.row} ${parameter.parameter}: difference ${fmt(
            parameter.parameter === 'thetaOffset' || parameter.parameter === 'alpha'
              ? toDeg(parameter.difference) : this.units.toDisplay(parameter.difference), 4,
          )}; tolerance ${fmt(
            parameter.parameter === 'thetaOffset' || parameter.parameter === 'alpha'
              ? toDeg(parameter.tolerance) : this.units.toDisplay(parameter.tolerance), 4,
          )} ${parameter.parameter === 'thetaOffset' || parameter.parameter === 'alpha' ? '°' : this.units.label}`)),
    ]));
    if (!result.rows.length) this.tableFeedback.textContent = 'Enter six DH rows and six assigned frames before checking.';
    this.setFillButtonVisible(this.hadFailedAttempt);
    this.renderStage();
  }

  private verify(): void {
    if (!this.session) return;
    const frames = this.studentFrames();
    if (!this.table.every((row) => DH_PARAMETERS.every((parameter) => Number.isFinite(row[parameter]))) ||
      frames.some((frame) => [...frame.x, ...frame.z, ...frame.o].some((value) => !Number.isFinite(value)))) {
      this.status.textContent = 'Enter finite values for all DH parameters, frame axes, and frame origins before verification.';
      this.renderStage();
      return;
    }
    const result = this.session.verify({ frames, dh: this.table.map((row) => ({ ...row })) });
    this.renderVerification(result);
    this.renderStage();
  }

  private renderVerification(result: ReturnType<ExerciseSession['verify']>): void {
    const functional = result.functional;
    const comparison = result.comparison;
    const rowNames = comparison.differingRows.map((row) =>
      `J${row.row}: ${row.parameters.map((parameter) => parameter.parameter).join(', ')}`);
    this.resultArea.replaceChildren(
      h('div', { class: `dh-check-item ${result.rules.passed ? 'pass' : 'fail'}` },
        `Frame rules: ${result.rules.passed ? 'passed' : 'failed'}`),
      ...result.rules.violations.map((violation) => h('div', { class: 'small fail' }, violation.message)),
      h('div', { class: `dh-check-item ${result.table.passed ? 'pass' : 'fail'}` },
        `Table vs. your frames: ${result.table.passed ? 'passed' : 'failed'}`),
      h('div', { class: `dh-check-item ${functional.passed ? 'pass' : 'fail'}` },
        `Functional equivalence: ${functional.passed ? 'passed' : 'failed'} · ${functional.sampleCount} in-limit poses`),
      h('div', { class: 'small formula', dir: 'ltr' },
        `Max final TCP error: ${fmt(this.units.toDisplay(functional.maxPositionError), 3)} ${this.units.label} · ${fmt(toDeg(functional.maxOrientationError), 4)}°`),
      h('div', { class: 'small formula', dir: 'ltr' },
        `Max joint-axis error: ${fmt(this.units.toDisplay(functional.maxAxisOriginError), 3)} ${this.units.label} origin · ${fmt(toDeg(functional.maxAxisDirectionError), 4)}° direction`),
      ...functional.axisErrors.map((axis) => h('div', {
        class: `dh-check-item ${axis.passed ? 'pass' : 'fail'}`,
      }, `Joint ${axis.joint} physical axis: ${axis.passed ? 'coincident' : 'diverges'} · origin ${fmt(
        this.units.toDisplay(axis.originDistance), 3,
      )} ${this.units.label} · direction ${fmt(toDeg(axis.directionAngle), 4)}°`)),
      h('div', { class: `dh-check-item ${comparison.verdict === 'different' ? 'fail' : 'pass'}` },
        `Reference comparison: ${comparison.verdict}`),
      ...(rowNames.length
        ? [h('div', { class: 'small muted' }, `Differing rows: ${rowNames.join(' · ')}`)]
        : []),
      h('p', { class: 'small' }, comparison.explanation),
      h('div', { class: `dh-exercise-summary ${result.passed ? 'pass' : 'fail'}` },
        `Exercise ${result.passed ? 'passed' : 'not yet passed'} · Attempts ${this.session?.attempts ?? 0} · Hints used ${this.session?.hintsUsed ?? 0} · Verdict ${comparison.verdict}`),
    );
  }

  private renderRuleResult(result: FrameRuleResult, container: HTMLElement): void {
    container.replaceChildren(
      h('div', { class: `dh-check-item ${result.passed ? 'pass' : 'fail'}` },
        result.passed ? 'All checked rules passed.' : `${result.violations.length} rule check(s) need attention.`),
      ...result.violations.map((violation) => h('div', { class: 'small fail' },
        `${violation.id}: ${violation.message}`)),
    );
  }

  private requestHint(): void {
    if (!this.session) return;
    const hint = this.session.nextHint();
    let content: HTMLElement;
    if (hint.level === 1) {
      content = h('div', { class: 'guide-concept', dir: this.languageValue === 'ar' ? 'rtl' : 'ltr' },
        DH_EXERCISE_TEXT.ruleReminder[this.languageValue]);
    } else if (hint.level === 2) {
      content = h('div', { class: 'small' }, hint.wrongFrames.length
        ? `Review frames: ${hint.wrongFrames.join(', ')}.`
        : 'No failed frame check is available yet; run a check to focus the hint.');
    } else if (hint.level === 3) {
      content = h('div', { class: 'formula', dir: 'ltr' },
        `Frame ${hint.frame} expected z = (${hint.expectedAxis.map((value) => fmt(value, 3)).join(', ')})`);
    } else {
      content = h('div', { class: 'formula', dir: 'ltr' },
        `Reference frame ${hint.frame}: O = (${hint.referenceFrame.o.map((value) => fmt(this.units.toDisplay(value), 2)).join(', ')}) ${this.units.label}; x = (${hint.referenceFrame.x.map((value) => fmt(value, 3)).join(', ')}); z = (${hint.referenceFrame.z.map((value) => fmt(value, 3)).join(', ')})`);
    }
    this.status.replaceChildren(h('strong', {}, `Hint ${hint.level}/4 · `), content);
  }

  private revealSolution(): void {
    if (!this.session) return;
    this.session.reveal();
    this.modes.reveal();
    this.views.setReference(this.reference!, true);
    this.renderSolution();
    this.solutionArea.hidden = false;
  }

  private renderSolution(): void {
    const solution = this.session?.revealedSolution();
    if (!solution || !this.reference) return;
    const fmtVec = (values: Vec3, length = false) => values.map((value) =>
      fmt(length ? this.units.toDisplay(value) : value, 4)).join(', ');
    const derivations = solution.derivation.map((row, index) => {
      const previous = index === 0 ? this.reference!.frames[0] : this.reference!.frames[index];
      const current = this.reference!.frames[index + 1];
      const delta = sub3(current.o, previous.o);
      const thetaNumerator = dot3(cross3(previous.x, current.x), previous.z);
      const thetaDenominator = dot3(previous.x, current.x);
      const alphaNumerator = dot3(cross3(previous.z, current.z), current.x);
      const alphaDenominator = dot3(previous.z, current.z);
      return h('article', { class: 'dh-solution-row' },
        h('strong', {}, `J${index + 1}`),
        h('div', { class: 'formula', dir: 'ltr' },
          `θ = atan2(${fmt(thetaNumerator, 5)}, ${fmt(thetaDenominator, 5)}) = ${fmt(toDeg(row.thetaOffset), 4)}°`),
        h('div', { class: 'formula', dir: 'ltr' },
          `d = ΔO · z${index} = ${fmt(this.units.toDisplay(dot3(delta, previous.z)), 3)} ${this.units.label}`),
        h('div', { class: 'formula', dir: 'ltr' },
          `a = ΔO · x${index + 1} = ${fmt(this.units.toDisplay(dot3(delta, current.x)), 3)} ${this.units.label}`),
        h('div', { class: 'formula', dir: 'ltr' },
          `α = atan2(${fmt(alphaNumerator, 5)}, ${fmt(alphaDenominator, 5)}) = ${fmt(toDeg(row.alpha), 4)}°`),
        h('div', { class: 'small muted formula', dir: 'ltr' },
          `O${index + 1}=(${fmtVec(current.o, true)}) ${this.units.label}; x=(${fmtVec(current.x)}); z=(${fmtVec(current.z)})`));
    });
    this.solutionArea.replaceChildren(
      h('h4', {}, 'Revealed solution · live robot configuration'),
      h('p', { class: 'guide-concept', dir: this.languageValue === 'ar' ? 'rtl' : 'ltr' },
        DH_EXERCISE_TEXT.equivalence[this.languageValue]),
      h('h4', {}, 'Reference DH table'),
      ...solution.dh.map((row, index) => h('div', { class: 'formula', dir: 'ltr' },
        `J${index + 1}: θ offset ${fmt(toDeg(row.thetaOffset), 4)}° · d ${fmt(this.units.toDisplay(row.d), 3)} ${this.units.label} · a ${fmt(this.units.toDisplay(row.a), 3)} ${this.units.label} · α ${fmt(toDeg(row.alpha), 4)}°`)),
      h('h4', {}, 'Frame-by-frame derivation from the given base and student frame construction'),
      ...derivations,
    );
  }

  private fillTableFromFrames(): void {
    const frames = this.studentFrames();
    if (frames.some((frame) => [...frame.x, ...frame.z, ...frame.o].some((value) => !Number.isFinite(value)))) {
      this.status.textContent = 'Enter finite frame axes and origins before deriving a DH table.';
      this.renderStage();
      return;
    }
    const rows = extractDH(frames);
    rows.forEach((row, index) => {
      this.table[index] = { ...row };
    });
    this.writeTableFields();
    this.views.setStudentChain(this.table, this.sim.q);
  }

  private writeTableFields(): void {
    this.table.forEach((row, index) => {
      this.tableFields[index].thetaOffset.value = Number.isFinite(row.thetaOffset) ? fmt(toDeg(row.thetaOffset), 4) : '';
      this.tableFields[index].d.value = Number.isFinite(row.d) ? fmt(this.units.toDisplay(row.d), 4) : '';
      this.tableFields[index].a.value = Number.isFinite(row.a) ? fmt(this.units.toDisplay(row.a), 4) : '';
      this.tableFields[index].alpha.value = Number.isFinite(row.alpha) ? fmt(toDeg(row.alpha), 4) : '';
    });
  }

  private refreshUnitFields(): void {
    this.tableLengthHeaders.forEach((header, index) => {
      header.textContent = `${index === 0 ? 'd' : 'a'} (${this.units.label})`;
    });
    this.originDisplayFields.forEach((fields, index) => {
      this.originLabels[index].textContent = `O${index + 1} (${this.units.label})`;
      fields.forEach((field, axis) => {
        const value = this.origins[index][axis];
        field.value = Number.isFinite(value) ? fmt(this.units.toDisplay(value), 4) : '';
        field.setAttribute('aria-label', `Frame ${index + 1} origin ${['x', 'y', 'z'][axis]} in ${this.units.label}`);
      });
    });
    this.writeTableFields();
  }

  private renderConcept(): void {
    this.concept.textContent = DH_EXERCISE_TEXT.intro[this.languageValue];
    this.concept.dir = this.languageValue === 'ar' ? 'rtl' : 'ltr';
    this.idleNote.textContent = DH_EXERCISE_TEXT.idleNote[this.languageValue];
    this.idleNote.dir = this.languageValue === 'ar' ? 'rtl' : 'ltr';
    this.zeroPoseNote.textContent = DH_EXERCISE_TEXT.frameAtZero[this.languageValue];
    this.zeroPoseNote.dir = this.languageValue === 'ar' ? 'rtl' : 'ltr';
    this.stageNotes.forEach((note, index) => {
      note.textContent = DH_EXERCISE_TEXT.stageNotes[index][this.languageValue];
      note.dir = this.languageValue === 'ar' ? 'rtl' : 'ltr';
    });
    this.definitionsElement.replaceChildren(...DH_EXERCISE_TEXT.definitions.map((item) =>
      h('div', { class: 'dh-exercise-definition' },
        h('div', { class: 'formula', dir: 'ltr' }, item.symbol),
        h('p', { dir: this.languageValue === 'ar' ? 'rtl' : 'ltr' }, item[this.languageValue]))));
  }

  private setFillButtonVisible(visible: boolean): void {
    this.fillFromFramesButton.hidden = !visible;
  }

  private renderStage(): void {
    const stage = this.session?.stage ?? 1;
    this.idleNote.hidden = this.active;
    this.axisStage.hidden = !this.active || stage !== 1;
    this.frameStage.hidden = !this.active || stage !== 2;
    this.tableStage.hidden = !this.active || stage !== 3;
    this.verifyStage.hidden = !this.active || stage !== 4;
    this.status.hidden = !this.active || this.status.childNodes.length === 0;
    this.resultArea.hidden = !this.active || !this.session?.checkResults.verification;
    this.zeroPoseNote.hidden = !this.active || this.zeroPoseNote.hidden;
    if (!this.hadFailedAttempt) this.setFillButtonVisible(false);
  }

  private resetExercise(): void {
    if (this.modes.activeExercise === EXERCISE_ID) {
      if (this.modes.revealed) this.modes.startExercise(EXERCISE_ID);
      else this.initializeSession(false);
    }
  }

  private jogJoint(index: number): void {
    const step = toRad(DH_EXERCISE_SETTINGS.jointJogDegrees);
    const q = this.sim.q;
    const next = q[index] + step;
    if (next > this.sim.config.limits[index].max) {
      this.status.textContent = `J${index + 1} cannot jog +${DH_EXERCISE_SETTINGS.jointJogDegrees}° without exceeding its configured limit.`;
      this.renderStage();
      return;
    }
    q[index] = next;
    this.sim.glideTo(q);
  }
}
