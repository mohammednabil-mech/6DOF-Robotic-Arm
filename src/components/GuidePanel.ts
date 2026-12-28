import { collides, collisionBodies, getObstacles } from '../core/Collision';
import { Simulation } from '../core/Simulation';
import { Units } from '../core/Units';
import { analyticIK, approachToRotation, AnalyticIKResult, ApproachKind, hasSphericalWristElbowStructure } from '../kinematics/AnalyticIK';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { violations } from '../kinematics/Limits';
import { Mat4, norm3, toDeg, toRad, wrapPi } from '../kinematics/Transformation';
import { fmt, h, numberField } from './dom';
import { GUIDE_TEXT, GuideLanguage, GuideStage } from './guideText';

const STAGES: GuideStage[] = ['wristCentre', 'base', 'triangle', 'elbow', 'wrist', 'verification'];
const JOINT_LABELS = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'];

/** Analytic IK teaching panel; numerical IK remains the primary solver. */
export class GuidePanel {
  readonly element: HTMLElement;
  private mode: HTMLSelectElement;
  private approach: HTMLSelectElement;
  private language: HTMLSelectElement;
  private solveButton: HTMLButtonElement;
  private status = h('div', { class: 'msg warn' }, 'Solve the target to generate analytic branches.');
  private direct = h('div', { class: 'guide-solutions' });
  private hints = h('div', { class: 'guide-hints' });
  private answer = h('div', { class: 'guide-answer' });
  private numericLink: HTMLButtonElement;
  private jointInputs = JOINT_LABELS.map(() => numberField({ value: 0, step: 1 }));
  private result: AnalyticIKResult | null = null;
  private hintLevels: Record<GuideStage, number> = {
    wristCentre: 0, base: 0, triangle: 0, elbow: 0, wrist: 0, verification: 0,
  };
  private languageValue: GuideLanguage = 'en';

  constructor(
    private sim: Simulation,
    private units: Units,
    private getTargetRadius: () => number,
    private openNumericIK: () => void,
  ) {
    this.mode = h('select', { class: 'sel' },
      h('option', { value: 'direct' }, 'Direct'),
      h('option', { value: 'hints' }, 'Hints'),
      h('option', { value: 'check' }, 'Check my answer'));
    this.approach = h('select', { class: 'sel' },
      h('option', { value: 'down' }, 'Down'),
      h('option', { value: 'forward' }, 'Forward'),
      h('option', { value: 'toward-target' }, 'Toward target'));
    this.language = h('select', { class: 'sel' },
      h('option', { value: 'en' }, 'English'),
      h('option', { value: 'ar' }, 'العربية'));
    this.solveButton = h('button', { class: 'btn primary', onclick: () => this.solve() }, 'Calculate analytic guidance');
    this.numericLink = h('button', { class: 'btn', onclick: () => this.openNumericIK() }, 'Open numeric IK');
    this.numericLink.hidden = true;

    this.jointInputs.forEach((input) => { input.value = '0'; });
    const jointFields = this.jointInputs.map((input, i) =>
      h('div', { class: 'field' }, h('label', {}, JOINT_LABELS[i]), input, h('span', { class: 'unit' }, '°')));
    const useCurrent = h('button', { class: 'btn', onclick: () => this.useCurrentPose() }, 'Use current pose');
    const checkAnswer = h('button', { class: 'btn primary', onclick: () => this.checkAnswer() }, 'Check answer');

    this.element = h('section', { class: 'guide-panel' },
      h('h3', {}, 'Analytic IK guide'),
      h('div', { class: 'guide-controls' },
        h('div', { class: 'field' }, h('label', {}, 'Mode'), this.mode),
        h('div', { class: 'field' }, h('label', {}, 'Approach'), this.approach),
        h('div', { class: 'field' }, h('label', {}, 'Concept language'), this.language)),
      h('div', { class: 'btn-row' }, this.solveButton, this.numericLink),
      this.status,
      this.direct,
      this.hints,
      h('div', { class: 'guide-answer' },
        h('div', { class: 'guide-joints' }, ...jointFields),
        h('div', { class: 'btn-row' }, useCurrent, checkAnswer),
        this.answer),
    );

    this.mode.addEventListener('change', () => this.renderMode());
    this.approach.addEventListener('change', () => this.solve());
    this.language.addEventListener('change', () => {
      this.languageValue = this.language.value as GuideLanguage;
      this.renderHints();
    });
    this.sim.on('target', () => this.solve());
    this.sim.on('config', () => this.solve());
    this.renderMode();
    this.solve();
  }

  private renderMode(): void {
    const value = this.mode.value;
    this.direct.hidden = value !== 'direct';
    this.hints.hidden = value !== 'hints';
    this.answer.parentElement!.hidden = value !== 'check';
  }

  private targetTransform(): Mat4 {
    const position = this.sim.ikTarget.position;
    const rotation = approachToRotation(this.approach.value as ApproachKind, position);
    return [
      [rotation[0][0], rotation[0][1], rotation[0][2], position[0]],
      [rotation[1][0], rotation[1][1], rotation[1][2], position[1]],
      [rotation[2][0], rotation[2][1], rotation[2][2], position[2]],
      [0, 0, 0, 1],
    ];
  }

  private solve(): void {
    const structure = hasSphericalWristElbowStructure(this.sim.config.dh);
    this.numericLink.hidden = structure.ok;
    this.solveButton.disabled = !structure.ok;
    if (!structure.ok) {
      this.result = null;
      this.status.className = 'msg warn';
      this.status.textContent = `${structure.reason} The numeric IK solver remains available.`;
      this.direct.replaceChildren();
      this.hints.replaceChildren();
      this.answer.textContent = '';
      return;
    }
    try {
      this.result = analyticIK(this.sim.config.dh, this.sim.config.limits, this.targetTransform());
      if (this.result.errors.length) {
        this.status.className = 'msg warn';
        this.status.textContent = this.result.errors.join(' ');
      } else {
        this.status.className = 'msg ok';
        this.status.textContent = `${this.result.solutions.length} analytic branch${this.result.solutions.length === 1 ? '' : 'es'}; FK errors are checked for each branch.`;
      }
    } catch (error) {
      this.result = null;
      this.status.className = 'msg error';
      this.status.textContent = error instanceof Error ? error.message : 'Could not construct an analytic target orientation.';
    }
    this.renderDirect();
    this.renderHints();
  }

  private renderDirect(): void {
    const result = this.result;
    if (!result || !result.solutions.length) {
      this.direct.replaceChildren();
      return;
    }
    const obstacles = getObstacles(this.sim.config);
    this.direct.replaceChildren(...result.solutions.map((solution, index) => {
      const jointViolations = violations(solution.q, this.sim.config.limits);
      const collision = collides(collisionBodies(this.sim.config, solution.q), obstacles);
      const angles = solution.q.map((angle, i) => `${JOINT_LABELS[i]} ${fmt(toDeg(angle), 1)}°`).join(' · ');
      const canApply = solution.withinLimits && jointViolations.length === 0 && !collision.colliding;
      return h('article', { class: `sol${index === 0 ? ' best' : ''}` },
        h('div', { class: 'sol-head' },
          h('strong', {}, `${solution.config.base} base · ${solution.config.elbow} elbow · ${solution.config.wrist} wrist`),
          h('span', { class: canApply ? 'ok-text' : 'warn-text' }, canApply ? 'Ready to apply' : 'Not directly applicable')),
        h('div', { class: 'angles' }, angles),
        h('div', { class: 'small' }, jointViolations.length
          ? `Joint-limit violations: ${jointViolations.map((i) => JOINT_LABELS[i]).join(', ')}.`
          : 'Joint limits: satisfied.'),
        h('div', { class: `small ${collision.colliding ? 'warn-text' : 'ok-text'}` }, collision.colliding
          ? `Collision: ${collision.hits.map((hit) => `${JOINT_LABELS[hit.jointIndex - 1]} vs ${hit.obstacle}`).join(', ')}.`
          : 'Collision: none detected.'),
        h('div', { class: 'small muted' }, `FK verification: ${fmt(solution.positionError * 1000, 6)} mm position; ${fmt(solution.orientationError, 9)} rad orientation.`),
        h('button', {
          class: 'btn small',
          disabled: !canApply,
          onclick: () => this.sim.glideTo(solution.q),
        }, 'Apply'));
    }));
  }

  private renderHints(): void {
    if (!this.result || !this.result.steps.wristCentre) {
      this.hints.replaceChildren();
      return;
    }
    this.hints.replaceChildren(...STAGES.map((stage) => {
      const text = GUIDE_TEXT[stage];
      const level = this.hintLevels[stage];
      const section = h('section', { class: 'guide-step' },
        h('h4', {}, text.title),
        level >= 1 ? h('div', { class: 'guide-concept', dir: this.languageValue === 'ar' ? 'rtl' : 'ltr' }, text.concept[this.languageValue]) : null,
        level >= 2 ? h('div', { class: 'formula', dir: 'ltr' }, text.formula) : null,
        level >= 3 ? h('div', { class: 'guide-numbers' }, ...this.stepNumbers(stage)) : null);
      if (level < 3) {
        const label = level === 0 ? 'Reveal concept' : level === 1 ? 'Reveal formula' : 'Show numbers';
        section.append(h('button', { class: 'btn small', onclick: () => {
          this.hintLevels[stage] = Math.min(3, this.hintLevels[stage] + 1);
          this.renderHints();
        } }, label));
      }
      return section;
    }));
  }

  private stepNumbers(stage: GuideStage): HTMLElement[] {
    const result = this.result!;
    const { wristCentre, radius, base, planar, wrist } = result.steps;
    const length = (value: number): string => `${fmt(this.units.toDisplay(value), this.units.decimals)} ${this.units.label}`;
    const angle = (value: number): string => `${fmt(toDeg(value), 3)}°`;
    if (stage === 'wristCentre') return [h('div', {}, `p_wc = (${wristCentre!.map(length).join(', ')})`)];
    if (stage === 'base') return [
      h('div', {}, `Projected radius = ${length(radius!)}`),
      ...base.map((step) => h('div', {}, `${step.base}: theta1 ${angle(step.theta1)}, q1 ${angle(step.q1)}, r ${length(step.r)}`)),
    ];
    if (stage === 'triangle') return base.filter((step) => step.gamma !== null).map((step) =>
      h('div', {}, `${step.base}: u ${length(step.u)}, v ${length(step.v)}, D ${length(step.D)}, cos(gamma) ${fmt(step.cosGamma, 9)}, gamma ${angle(step.gamma!)}`));
    if (stage === 'elbow') return planar.map((step) =>
      h('div', {}, `${step.base}/${step.elbow}: theta2 ${angle(step.theta2)}, theta3 ${angle(step.theta3)}; q2 ${angle(step.q2)}, q3 ${angle(step.q3)}`));
    if (stage === 'wrist') return wrist.map((step) =>
      h('div', {}, `${step.base}/${step.elbow}/${step.wrist}: theta4 ${angle(step.theta4)}, theta5 ${angle(step.theta5)}, theta6 ${angle(step.theta6)}; R_3^6 = ${step.R36.map((row) => row.map((v) => fmt(v, 5)).join(' ')).join(' / ')}`));
    return result.solutions.map((solution) =>
      h('div', {}, `${solution.config.base}/${solution.config.elbow}/${solution.config.wrist}: position ${fmt(solution.positionError * 1000, 8)} mm, orientation ${fmt(solution.orientationError, 10)} rad`));
  }

  private useCurrentPose(): void {
    this.jointInputs.forEach((input, i) => { input.value = fmt(toDeg(this.sim.q[i]), 2); });
    this.checkAnswer();
  }

  private checkAnswer(): void {
    if (!this.result || !this.result.solutions.length) {
      this.answer.textContent = 'Calculate a valid analytic solution first.';
      return;
    }
    const q = this.jointInputs.map((input) => toRad(parseFloat(input.value)));
    if (!q.every(Number.isFinite)) {
      this.answer.replaceChildren(h('div', { class: 'msg error' }, 'Enter six finite joint angles.'));
      return;
    }
    const nearest = this.result.solutions.reduce((best, candidate) =>
      Math.hypot(...candidate.q.map((angle, i) => wrapPi(angle - q[i]))) <
        Math.hypot(...best.q.map((angle, i) => wrapPi(angle - q[i]))) ? candidate : best);
    const differences = q.map((angle, i) => fmt(toDeg(wrapPi(angle - nearest.q[i])), 2));
    const fk = forwardKinematics(this.sim.config.dh, q);
    const position = this.sim.ikTarget.position;
    const error = norm3([fk.position[0] - position[0], fk.position[1] - position[1], fk.position[2] - position[2]]);
    const reached = error <= this.getTargetRadius();
    this.answer.replaceChildren(
      h('div', {}, `Nearest branch: ${nearest.config.base} base · ${nearest.config.elbow} elbow · ${nearest.config.wrist} wrist`),
      h('div', { class: 'small' }, `Joint differences: ${differences.map((value, i) => `${JOINT_LABELS[i]} ${value}°`).join(' · ')}`),
      h('div', { class: 'small' }, `TCP position error to ball centre: ${fmt(error * 1000, 2)} mm`),
      h('div', { class: `msg ${reached ? 'ok' : 'warn'}` }, reached ? 'The ball is reached.' : 'The ball is not reached yet.'));
  }
}
