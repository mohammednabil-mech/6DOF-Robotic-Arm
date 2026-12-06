import * as THREE from 'three';
import { CollisionObstacle, collides, collisionBodies, getObstacles } from '../core/Collision';
import { filterIKCollisions, Simulation } from '../core/Simulation';
import { TARGET_SETTINGS } from '../core/TargetSettings';
import { TargetValidationResult, computeTargetError, presetPositions, validateTargetPosition } from '../core/TargetValidation';
import { Units } from '../core/Units';
import { IKPanel } from './IKPanel';
import { IKResult, IKTarget, defaultIKOptions, solveIK } from '../kinematics/InverseKinematics';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { Vec3 } from '../kinematics/Transformation';
import { mulberry32 } from '../math/LinearAlgebra';
import { SceneView } from '../visualization/Scene';
import { TargetMarker } from '../visualization/Overlays';
import { VISUAL_SETTINGS } from '../visualization/VisualSettings';
import { fmt, h, numberField, rafThrottle } from './dom';
import { renderIKResults } from './ikResults';

type PositionField = 'x' | 'y' | 'z';

/** Target placement, ball sizing, live practice feedback, IK and viewport dragging. */
export class TargetPanel {
  readonly element: HTMLElement;
  private inputs: Record<PositionField, HTMLInputElement>;
  private unitLabels: HTMLElement[] = [];
  private radiusSlider: HTMLInputElement;
  private radiusNumber: HTMLInputElement;
  private presetSelect: HTMLSelectElement;
  private presetSolveCache = new Map<string, boolean>();
  private presetSolveRadius = Number.NaN;
  private radiusUnitLabel: HTMLElement;
  private restOnTable: HTMLInputElement;
  private dragInput: HTMLInputElement;
  private validation = h('div', { class: 'field-error' });
  private notes = h('div', { class: 'note' });
  private feedback = h('div', { class: 'target-feedback' });
  private solveStatus = h('div', { class: 'msg warn' }, 'Not solved for this target.');
  private results = h('div', { class: 'ik-results' });
  private practiceInput: HTMLInputElement;
  private radius: number;
  private lastResult: IKResult | null = null;
  private raycaster = new THREE.Raycaster();
  private pointer = new THREE.Vector2();
  private dragPointerId: number | null = null;
  private dragEnabled = true;
  private dragStart: Vec3 = [0, 0, 0];
  private dragStartClientY = 0;
  private dragControlsEnabled = true;
  private dragPlane = new THREE.Plane();
  private dragObstacleMap: CollisionObstacle[] = [];
  private openGuideHandler: () => void = () => {};

  constructor(
    private sim: Simulation,
    private units: Units,
    private marker: TargetMarker,
    private scene: SceneView,
    private ikPanel: IKPanel,
  ) {
    this.radius = sim.config.target.defaultRadius;
    const positionStep = units.unit === 'mm' ? 1 : 0.001;
    const targetPosition = sim.ikTarget.position;
    this.inputs = {
      x: numberField({ value: units.toDisplay(targetPosition[0]), step: positionStep }),
      y: numberField({ value: units.toDisplay(targetPosition[1]), step: positionStep }),
      z: numberField({ value: units.toDisplay(targetPosition[2]), step: positionStep }),
    };
    this.radiusSlider = h('input', { type: 'range', class: 'slider' });
    this.radiusNumber = numberField({ value: units.toDisplay(this.radius), step: units.toDisplay(sim.config.target.step) });
    this.radiusUnitLabel = h('span', { class: 'unit' }, units.label);
    this.presetSolveRadius = this.radius;
    this.presetSelect = h('select', { class: 'sel' });
    this.restOnTable = h('input', { type: 'checkbox', checked: this.isResting(targetPosition, this.radius) });
    this.dragInput = h('input', { type: 'checkbox', checked: true });
    this.practiceInput = h('input', { type: 'checkbox' });

    const row = (label: string, field: HTMLInputElement) => {
      const unit = h('span', { class: 'unit' }, units.label);
      this.unitLabels.push(unit);
      return h('div', { class: 'field target-field' }, h('label', {}, label), field, unit);
    };
    const presetRow = h('div', { class: 'field target-preset' },
      h('label', {}, 'Preset'), this.presetSelect, h('span', { class: 'unit' }, ''));

    this.element = h('section', { class: 'card target-panel' },
      h('h3', {}, 'Target ball'),
      row('X', this.inputs.x), row('Y', this.inputs.y), row('Z', this.inputs.z),
      h('label', { class: 'check' }, this.restOnTable, ' Rest on table (z = radius)'),
      presetRow,
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn primary', onclick: () => this.moveTarget() }, 'Move Target'),
        h('button', { class: 'btn', onclick: () => this.reset() }, 'Reset')),
      this.validation, this.notes,
      h('div', { class: 'target-size' },
        h('div', { class: 'target-size-head' }, h('strong', {}, 'Ball size'), this.radiusNumber, this.radiusUnitLabel),
        this.radiusSlider),
      this.feedback,
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn primary', onclick: () => this.solve() }, 'Solve IK to ball'),
        h('button', { class: 'btn', onclick: () => this.openGuideHandler() }, 'Guide me to the ball')),
      this.solveStatus, this.results,
      h('label', { class: 'check' }, this.dragInput, ' Enable mouse dragging'),
      h('label', { class: 'check' }, this.practiceInput, ' Practice mode (do not auto-apply IK)'),
      h('div', { class: 'btn-row' },
        h('button', { class: 'btn', onclick: () => this.showSolution() }, 'Show IK solution'),
        h('button', { class: 'btn', onclick: () => this.randomTarget() }, 'New random target')),
      h('div', { class: 'note' }, 'Drag the ball in the viewport; hold Shift to move vertically.'),
    );

    this.renderPresets();
    this.updateRadiusControls();
    this.dragObstacleMap = getObstacles(sim.config);
    this.bindControls();
    this.bindSimulation();
    this.bindDragging();
    this.ikPanel.setTargetValidator((target) => this.validationFor(target.position, this.radius).reasons);
    this.refreshFeedback();
  }

  get targetRadius(): number { return this.radius; }
  setGuideOpenHandler(handler: () => void): void { this.openGuideHandler = handler; }

  private validationFor(position: Vec3, radius = this.radius): TargetValidationResult {
    return validateTargetPosition(position, radius, {
      config: this.sim.config,
      workspace: this.sim.workspace,
      units: this.units,
    });
  }

  private readPosition(): Vec3 {
    return [
      this.units.fromDisplay(parseFloat(this.inputs.x.value)),
      this.units.fromDisplay(parseFloat(this.inputs.y.value)),
      this.units.fromDisplay(parseFloat(this.inputs.z.value)),
    ];
  }

  private writePosition(position: Vec3, force = false): void {
    (['x', 'y', 'z'] as const).forEach((key, index) => {
      if (force || document.activeElement !== this.inputs[key]) {
        this.inputs[key].value = fmt(this.units.toDisplay(position[index]), this.units.unit === 'mm' ? 1 : 4);
      }
    });
    this.restOnTable.checked = this.isResting(position, this.radius);
  }

  private isResting(position: Vec3, radius: number): boolean {
    return Math.abs(position[2] - radius) < VISUAL_SETTINGS.targetPlacementTolerance;
  }

  private showValidation(result: TargetValidationResult): void {
    this.validation.className = result.reasons.length ? 'field-error' : '';
    this.validation.textContent = result.reasons.join(' ');
    this.notes.textContent = result.notes.join(' ');
  }

  private previewPosition(): void {
    const position = this.readPosition();
    if (this.restOnTable.checked && Number.isFinite(this.radius)) {
      position[2] = this.radius;
      this.inputs.z.value = fmt(this.units.toDisplay(this.radius), this.units.unit === 'mm' ? 1 : 4);
    }
    const result = this.validationFor(position);
    this.showValidation(result);
    if (!result.accepted) this.marker.setState('fail');
    else this.marker.setState('idle');
  }

  private commitPosition(position: Vec3): void {
    const result = this.validationFor(position);
    this.showValidation(result);
    if (!result.accepted) {
      this.marker.setState('fail');
      return;
    }
    this.sim.setIKTarget({ ...this.sim.ikTarget, position });
    this.marker.setState('idle');
    this.restOnTable.checked = this.isResting(position, this.radius);
  }

  private moveTarget(): void {
    const position = this.readPosition();
    if (this.restOnTable.checked) {
      position[2] = this.radius;
      this.inputs.z.value = fmt(this.units.toDisplay(this.radius), this.units.unit === 'mm' ? 1 : 4);
    }
    const result = this.validationFor(position);
    this.showValidation(result);
    if (result.accepted) this.commitPosition(position);
    else this.marker.setState('fail');
  }

  private reset(): void {
    const position = presetPositions(this.sim.config, this.sim.config.target.defaultRadius)
      .find((preset) => preset.id === 'front')?.position;
    if (!position) throw new Error('The default front target preset is missing.');
    this.radius = this.sim.config.target.defaultRadius;
    this.marker.setRadius(this.radius);
    this.updateRadiusControls();
    this.writePosition(position, true);
    this.commitPosition(position);
  }

  private updateRadiusControls(): void {
    const config = this.sim.config.target;
    const min = this.units.toDisplay(config.minRadius);
    const max = this.units.toDisplay(config.maxRadius);
    const step = this.units.toDisplay(config.step);
    this.radiusSlider.min = String(min);
    this.radiusSlider.max = String(max);
    this.radiusSlider.step = String(step);
    this.radiusSlider.value = String(this.units.toDisplay(this.radius));
    this.radiusNumber.min = String(min);
    this.radiusNumber.max = String(max);
    this.radiusNumber.step = String(step);
    this.radiusNumber.value = fmt(this.units.toDisplay(this.radius), this.units.decimals);
  }

  private changeRadius(displayValue: number): void {
    const radius = this.units.fromDisplay(displayValue);
    const position: Vec3 = [...this.sim.ikTarget.position];
    if (this.restOnTable.checked) position[2] = radius;
    const result = this.validationFor(position, radius);
    if (!result.accepted) {
      this.showValidation(result);
      this.marker.setState('fail');
      this.updateRadiusControls();
      return;
    }
    this.radius = radius;
    this.marker.setRadius(radius);
    this.showValidation(result);
    this.updateRadiusControls();
    this.commitPosition(position);
  }

  private renderPresets(): void {
    const current = this.presetSelect.value || 'front';
    if (this.presetSolveRadius !== this.radius) {
      this.presetSolveCache.clear();
      this.presetSolveRadius = this.radius;
    }
    const presets = presetPositions(this.sim.config, this.radius);
    this.presetSelect.replaceChildren(...presets.map((preset) => {
      const solved = this.presetSolveCache.get(preset.id);
      const suffix = solved === undefined ? '' : solved ? ' — IK solved' : ' — not solved (may be unreachable)';
      return h('option', { value: preset.id }, `${preset.label}${suffix}`);
    }));
    if (presets.some((preset) => preset.id === current)) this.presetSelect.value = current;
  }

  private evaluatePresetSolvability(): void {
    const presets = presetPositions(this.sim.config, this.radius);
    if (this.presetSolveRadius !== this.radius) {
      this.presetSolveCache.clear();
      this.presetSolveRadius = this.radius;
    }
    if (this.presetSolveCache.size === presets.length) return;

    const obstacles = getObstacles(this.sim.config);
    const options = { ...defaultIKOptions(), mode: 'position' as const, randomSeeds: 4 };
    for (const preset of presets) {
      if (this.presetSolveCache.has(preset.id)) continue;
      const result = solveIK(
        this.sim.config.dh,
        this.sim.config.limits,
        { position: preset.position, rpy: this.sim.ikTarget.rpy },
        this.sim.q,
        { ...options, extraSeeds: [this.sim.config.homeAngles] },
      );
      const filtered = filterIKCollisions(
        result,
        (q) => !collides(collisionBodies(this.sim.config, q), obstacles).colliding,
      );
      this.presetSolveCache.set(preset.id, filtered.status === 'converged' && filtered.solutions.length > 0);
    }
    this.renderPresets();
  }

  private selectPreset(): void {
    const preset = presetPositions(this.sim.config, this.radius).find((item) => item.id === this.presetSelect.value);
    if (!preset) return;
    this.writePosition(preset.position, true);
    this.previewPosition();
  }

  private bindControls(): void {
    Object.values(this.inputs).forEach((input) => input.addEventListener('input', () => this.previewPosition()));
    this.restOnTable.addEventListener('change', () => {
      if (this.restOnTable.checked) {
        this.inputs.z.value = fmt(this.units.toDisplay(this.radius), this.units.unit === 'mm' ? 1 : 4);
      }
      this.previewPosition();
    });
    this.presetSelect.addEventListener('change', () => this.selectPreset());
    this.presetSelect.addEventListener('focus', () => this.evaluatePresetSolvability());
    this.presetSelect.addEventListener('pointerdown', () => this.evaluatePresetSolvability());
    this.presetSelect.addEventListener('keydown', (event) => {
      if (event.key === 'ArrowDown' || event.key === 'Enter' || event.key === ' ') this.evaluatePresetSolvability();
    });
    this.radiusSlider.addEventListener('input', () => this.changeRadius(parseFloat(this.radiusSlider.value)));
    this.radiusNumber.addEventListener('change', () => this.changeRadius(parseFloat(this.radiusNumber.value)));
    this.dragInput.addEventListener('change', () => {
      this.dragEnabled = this.dragInput.checked;
      if (!this.dragEnabled) this.scene.renderer.domElement.style.cursor = '';
    });
    this.practiceInput.addEventListener('change', () => this.ikPanel.setPracticeMode(this.practiceInput.checked));
    this.units.on('change', () => {
      this.unitLabels.forEach((label) => { label.textContent = this.units.label; });
      this.radiusUnitLabel.textContent = this.units.label;
      for (const input of Object.values(this.inputs)) input.step = String(this.units.unit === 'mm' ? 1 : 0.001);
      this.writePosition(this.sim.ikTarget.position, true);
      this.updateRadiusControls();
      this.renderPresets();
      this.previewPosition();
      this.refreshFeedback();
    });
  }

  private bindSimulation(): void {
    const refresh = rafThrottle(() => this.refreshFeedback());
    this.sim.on('joints', refresh);
    this.sim.on('target', (target) => {
      this.writePosition(target.position);
      this.renderPresets();
      this.lastResult = null;
      this.solveStatus.className = 'msg warn';
      this.solveStatus.textContent = 'Target changed; solve IK for the new position.';
      this.results.replaceChildren();
      this.showValidation(this.validationFor(target.position));
      this.refreshFeedback();
    });
    this.sim.on('ik', (result) => { if (result) this.displayIKResult(result); });
    this.sim.on('workspace', () => this.showValidation(this.validationFor(this.sim.ikTarget.position)));
    this.sim.on('config', (config) => {
      this.presetSolveCache.clear();
      this.dragObstacleMap = getObstacles(config);
      if (this.radius < config.target.minRadius || this.radius > config.target.maxRadius) {
        this.radius = config.target.defaultRadius;
        this.marker.setRadius(this.radius);
      }
      this.updateRadiusControls();
      this.renderPresets();
      this.showValidation(this.validationFor(this.sim.ikTarget.position));
      this.refreshFeedback();
    });
  }

  private refreshFeedback(): void {
    const tcp = this.sim.fk.position;
    const target = this.sim.ikTarget.position;
    const error = computeTargetError(tcp, target);
    const tcpText = tcp.map((value) => `${fmt(this.units.toDisplay(value), this.units.decimals)} ${this.units.label}`).join(', ');
    const dx = fmt(error.delta[0] * 1000, 1), dy = fmt(error.delta[1] * 1000, 1), dz = fmt(error.delta[2] * 1000, 1);
    const reached = error.magnitude <= this.radius;
    this.feedback.replaceChildren(
      h('div', {}, h('strong', {}, 'TCP: '), `${tcpText}`),
      h('div', {}, h('strong', {}, 'Target − TCP: '), `dX ${dx}, dY ${dy}, dZ ${dz} mm`),
      h('div', {}, h('strong', {}, 'Error: '), `${fmt(error.magnitude * 1000, 1)} mm `, reached ? h('span', { class: 'ok-text' }, 'REACHED') : ''),
    );
    this.marker.setTcpPosition(tcp);
  }

  private solve(): void {
    const position = this.readPosition();
    if (this.restOnTable.checked) position[2] = this.radius;
    const validation = this.validationFor(position);
    this.showValidation(validation);
    if (!validation.accepted) {
      this.marker.setState('fail');
      return;
    }
    this.commitPosition(position);
    const result = this.sim.runIK(this.sim.ikTarget, { mode: 'position' });
    this.displayIKResult(result);
    if (result.status === 'converged' && result.best && this.ikPanel.canAutoApply) this.sim.applySolution(result.best);
  }

  private displayIKResult(result: IKResult): void {
    this.lastResult = result;
    if (result.status === 'converged' && result.best) {
      this.solveStatus.className = 'msg ok';
      this.solveStatus.textContent = 'Success (converged)';
      this.marker.setState('ok');
    } else if (Math.hypot(...this.sim.ikTarget.position) - this.radius > result.maxReach) {
      this.solveStatus.className = 'msg error';
      this.solveStatus.textContent = 'Unreachable';
      this.marker.setState('fail');
    } else {
      this.solveStatus.className = 'msg error';
      this.solveStatus.textContent = 'No valid solution';
      this.marker.setState('fail');
    }
    this.results.replaceChildren(...renderIKResults(result, (solution) => this.sim.applySolution(solution)));
  }

  private showSolution(): void {
    if (this.lastResult?.status !== 'converged' || !this.lastResult.best) {
      this.solveStatus.className = 'msg warn';
      this.solveStatus.textContent = 'Solve the target successfully before showing an IK solution.';
      return;
    }
    this.sim.applySolution(this.lastResult.best);
  }

  private randomTarget(): void {
    const random = mulberry32(Date.now());
    const obstacles = this.dragObstacleMap;
    const options = {
      ...defaultIKOptions(),
      mode: 'position' as const,
      maxIterations: TARGET_SETTINGS.randomSolveIterations,
      randomSeeds: TARGET_SETTINGS.randomSolveSeeds,
    };
    this.solveStatus.className = 'msg warn';
    this.solveStatus.textContent = 'Searching for a valid solvable target…';
    for (let attempt = 0; attempt < TARGET_SETTINGS.randomAttempts; attempt++) {
      const q = this.sim.config.limits.map((limit) => limit.min + random() * (limit.max - limit.min));
      const position = forwardKinematics(this.sim.config.dh, q).position;
      if (!this.validationFor(position).accepted) continue;
      const target: IKTarget = { position, rpy: this.sim.fk.rpy };
      const result = solveIK(this.sim.config.dh, this.sim.config.limits, target, this.sim.q, {
        ...options,
        extraSeeds: [q, this.sim.q],
      });
      const freeSolutions = result.solutions.filter((solution) =>
        !collides(collisionBodies(this.sim.config, solution.q), obstacles).colliding);
      if (result.status !== 'converged' || !freeSolutions.length) continue;
      const accepted: IKResult = { ...result, solutions: freeSolutions, best: freeSolutions[0] };
      this.writePosition(position, true);
      this.commitPosition(position);
      this.displayIKResult(accepted);
      this.solveStatus.textContent = 'Success (converged) — solvable random target ready.';
      return;
    }
    this.solveStatus.className = 'msg error';
    this.solveStatus.textContent = `No valid solvable target found in ${TARGET_SETTINGS.randomAttempts} attempts.`;
  }

  private bindDragging(): void {
    const canvas = this.scene.renderer.domElement;
    canvas.addEventListener('pointerdown', this.onPointerDown);
    canvas.addEventListener('pointermove', this.onPointerMove);
    canvas.addEventListener('pointerup', this.onPointerUp);
    canvas.addEventListener('pointercancel', this.onPointerUp);
    canvas.addEventListener('lostpointercapture', this.onPointerUp);
  }

  private setRay(event: PointerEvent): void {
    const rect = this.scene.renderer.domElement.getBoundingClientRect();
    this.pointer.set(
      ((event.clientX - rect.left) / rect.width) * 2 - 1,
      -((event.clientY - rect.top) / rect.height) * 2 + 1,
    );
    this.raycaster.setFromCamera(this.pointer, this.scene.camera);
  }

  private onPointerDown = (event: PointerEvent): void => {
    if (!this.dragEnabled || event.button !== 0 || !this.marker.group.visible) return;
    this.setRay(event);
    if (!this.raycaster.intersectObject(this.marker.pickObject, true).length) return;
    this.dragPointerId = event.pointerId;
    this.dragStart = [...this.sim.ikTarget.position];
    this.dragStartClientY = event.clientY;
    this.dragControlsEnabled = this.scene.controls.enabled;
    this.scene.controls.enabled = false;
    this.scene.renderer.domElement.style.cursor = 'grabbing';
    this.scene.renderer.domElement.setPointerCapture(event.pointerId);
    event.preventDefault();
  };

  private onPointerMove = (event: PointerEvent): void => {
    if (this.dragPointerId === event.pointerId) {
      this.drag(event);
      return;
    }
    if (this.dragPointerId !== null) return;
    if (!this.dragEnabled) {
      this.scene.renderer.domElement.style.cursor = '';
      return;
    }
    this.setRay(event);
    const hovered = this.marker.group.visible && this.raycaster.intersectObject(this.marker.pickObject, true).length > 0;
    this.scene.renderer.domElement.style.cursor = hovered ? 'grab' : '';
  };

  private drag(event: PointerEvent): void {
    const rect = this.scene.renderer.domElement.getBoundingClientRect();
    let position: Vec3;
    if (event.shiftKey) {
      const p0 = this.robotToThree(this.dragStart);
      const p1 = p0.clone().add(new THREE.Vector3(0, 1, 0));
      p0.project(this.scene.camera);
      p1.project(this.scene.camera);
      const signedPixelsPerMetre = -(p1.y - p0.y) * rect.height / 2 || VISUAL_SETTINGS.targetDragFallbackPixelsPerMetre;
      position = [
        this.dragStart[0],
        this.dragStart[1],
        this.dragStart[2] + (event.clientY - this.dragStartClientY) / signedPixelsPerMetre,
      ];
    } else {
      this.setRay(event);
      this.dragPlane.setFromNormalAndCoplanarPoint(
        new THREE.Vector3(0, 1, 0),
        this.robotToThree([this.dragStart[0], this.dragStart[1], this.dragStart[2]]),
      );
      const point = this.raycaster.ray.intersectPlane(this.dragPlane, new THREE.Vector3());
      if (!point) return;
      position = [point.x, -point.z, point.y];
    }
    this.writePosition(position, true);
    const result = this.validationFor(position);
    this.showValidation(result);
    if (result.accepted) this.commitPosition(position);
    else this.marker.setState('fail');
  }

  private robotToThree(position: Vec3): THREE.Vector3 {
    return new THREE.Vector3(position[0], position[2], -position[1]);
  }

  private onPointerUp = (event: PointerEvent): void => {
    if (this.dragPointerId !== event.pointerId) return;
    this.dragPointerId = null;
    this.scene.controls.enabled = this.dragControlsEnabled;
    this.scene.renderer.domElement.style.cursor = '';
  };
}
