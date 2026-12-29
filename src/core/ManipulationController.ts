import type { ScriptedMotion, Simulation } from './Simulation';
import {
  ManipulationObject,
  defaultManipulationObjects,
  graspSettingsFor,
  setObjectPoseFromMatrix,
} from './ManipulationObject';
import { supportedObjectCenterZM, validateObjectPlacement } from './ManipulationValidation';
import { CollisionHit, getObstacles } from './Collision';
import { CONTACT_TOLERANCE } from '../collision/CollisionChecker';
import { Mat4, Vec3, poseToMatrix } from '../kinematics/Transformation';
import { attachTransform, checkRelease, gripperGeometry, heldObjectPose, SupportSurface } from '../manipulation/Grasp';
import {
  GripperStep, MotionStep, PickPlan, PlanFailure, PlanResult, PlanSteps,
  BIN_SUPPORT_NAME, BinContainment, binContainment, binInterior, binPlacementCandidates,
  fingerTouchAllowance, jointMove, planPickAndPlaceSteps, planPlaceChain, resolveDestination, verticalLine,
} from '../manipulation/ManipulationPlanner';

/**
 * Pick-and-place state machine.
 *
 * Every state below has one entry in TRANSITIONS with its trigger, prerequisites, success criterion,
 * failure handling and collision checks; `go()` refuses any transition not listed there. Failures are
 * terminal for the run ('failed'): the robot stays where it stopped and objects stay where they are
 * (a held object stays held). Nothing is teleported to hide an error; 'recover' is an explicit action.
 */
export type ManipulationPhase =
  | 'idle' | 'selection' | 'validation' | 'feasibility'
  | 'pre-grasp' | 'open' | 'approach' | 'grasp' | 'verify-grasp' | 'lift'
  | 'transfer-planning' | 'transport' | 'pre-place' | 'place' | 'release' | 'verify-release' | 'retreat'
  | 'done' | 'failed' | 'recovery';

export interface TransitionSpec {
  trigger: string;
  prerequisites: string;
  success: string;
  failure: string;
  collision: string;
  next: readonly ManipulationPhase[];
}

const STOP = 'Run ends in "failed" with the reason; robot and objects stay where they are.';

export const TRANSITIONS: Readonly<Record<ManipulationPhase, TransitionSpec>> = Object.freeze({
  idle: { trigger: 'selectObject()', prerequisites: 'Not running.', success: 'Object exists and nothing else is held.', failure: 'Selection ignored.', collision: 'None (no motion).', next: ['selection'] },
  selection: { trigger: 'start()', prerequisites: 'Object selected and destination captured.', success: 'Run starts.', failure: 'Missing object or destination → failed.', collision: 'None (no motion).', next: ['validation', 'selection'] },
  validation: { trigger: 'Automatic.', prerequisites: 'Object exists, is not held; nothing is held.', success: 'Destination resolves to a support surface (table top or bin floor) with the full footprint on it and no overlap with other objects; robot starts collision-free.', failure: STOP, collision: 'Static check of the current configuration.', next: ['feasibility'] },
  feasibility: { trigger: 'Automatic, incremental over frames.', prerequisites: 'Validated request.', success: 'Antipodal grasp candidate exists (Grasp.analyzeGrasp) and the whole motion chain is planned: IK for every key pose and every segment certified collision-free.', failure: STOP + ' Reports the first blocking reason (grasp, IK, or collision pair).', collision: 'Conservative advancement of every joint move and Cartesian sample; static checks of gripper states.', next: ['pre-grasp'] },
  'pre-grasp': { trigger: 'Plan ready.', prerequisites: 'Robot at the plan start configuration.', success: 'Robot reaches the pre-grasp configuration (TCP 0.10 m above the grasp pose).', failure: STOP, collision: 'Every executed step swept-checked against the live world.', next: ['open'] },
  open: { trigger: 'Pre-grasp reached.', prerequisites: 'Robot at pre-grasp.', success: 'Gripper at the pre-open gap (object width + lateral clearance).', failure: STOP, collision: 'Finger sweep checked by conservative advancement.', next: ['approach'] },
  approach: { trigger: 'Gripper open.', prerequisites: 'Pre-open gap set.', success: 'TCP descends on a straight line to the grasp pose.', failure: STOP, collision: 'Every executed step swept-checked; the target object is an obstacle.', next: ['grasp'] },
  grasp: { trigger: 'Grasp pose reached.', prerequisites: 'Robot at grasp configuration.', success: 'Gripper closes to the contact opening.', failure: STOP, collision: 'Finger sweep checked; fingers and pads may touch the target (ACM touch, ≤ 0.1 mm).', next: ['verify-grasp'] },
  'verify-grasp': { trigger: 'Gripper closed.', prerequisites: 'Gripper at contact opening.', success: 'Both finger sides within ±0.1 mm of the object faces; object attached with ^tcp T_obj captured from FK.', failure: STOP + ' Object is not attached.', collision: 'Exact finger–object distances.', next: ['lift'] },
  lift: { trigger: 'Object attached.', prerequisites: 'Payload attached.', success: 'TCP rises 0.12 m on a straight line.', failure: STOP + ' Object stays held.', collision: 'Payload is a robot body; it may touch only the fingers and its support (ACM touch).', next: ['transfer-planning'] },
  'transfer-planning': { trigger: 'Lift complete.', prerequisites: 'Payload attached.', success: 'Place chain reused when the captured transform equals the planned one, else re-planned from the current configuration.', failure: STOP + ' Object stays held.', collision: 'As feasibility, for the place chain.', next: ['transport'] },
  transport: { trigger: 'Place chain ready.', prerequisites: 'Payload attached.', success: 'Robot reaches the pre-place configuration.', failure: STOP + ' Object stays held.', collision: 'Every executed step swept-checked with the payload.', next: ['pre-place'] },
  'pre-place': { trigger: 'Transport complete.', prerequisites: 'Payload attached; robot at pre-place.', success: 'Destination still free and its support unchanged.', failure: STOP + ' Object stays held.', collision: 'Static check of the planned place configuration in the live world.', next: ['place'] },
  place: { trigger: 'Pre-place verified.', prerequisites: 'Payload attached.', success: 'Object lowered onto the support on a straight line.', failure: STOP + ' Object stays held.', collision: 'Every executed step swept-checked; payload–support contact allowed ≤ 0.1 mm.', next: ['release'] },
  release: { trigger: 'Place reached.', prerequisites: 'Object rests on the support: bottom within ±0.1 mm, tilt ≤ 1 mrad, footprint inside.', success: 'Gripper opens to the pre-open gap, then the object is detached and becomes a static obstacle.', failure: STOP + ' Object stays held if the rest check fails (it is never dropped).', collision: 'Finger sweep checked with the payload still attached.', next: ['verify-release'] },
  'verify-release': { trigger: 'Gripper open.', prerequisites: 'Object detached.', success: 'Fingers clear of the object and object pose at the destination.', failure: STOP, collision: 'Exact finger–object distances.', next: ['retreat'] },
  retreat: { trigger: 'Release verified.', prerequisites: 'Object detached.', success: 'TCP rises 0.15 m on a straight line.', failure: STOP, collision: 'Every executed step swept-checked; the placed object is an obstacle.', next: ['done'] },
  done: { trigger: 'Retreat complete.', prerequisites: '—', success: 'Run complete; "complete" event emitted.', failure: '—', collision: '—', next: ['selection'] },
  failed: { trigger: 'Any failed check, block, interruption or cancel while holding.', prerequisites: '—', success: '—', failure: '—', collision: '—', next: ['recovery', 'selection'] },
  recovery: { trigger: 'recover() after a failure.', prerequisites: 'Not running.', success: 'Held object placed back at its pick location and released, or empty gripper retreated; ends in "idle".', failure: STOP, collision: 'Same planning and execution checks as a normal run.', next: ['idle'] },
});

export interface ManipulationStatus {
  phase: ManipulationPhase;
  objectId: string | null;
  message: string;
  error: string | null;
  progress: number;
}

export interface ObjectEditDraft {
  positionXY?: [number, number];
  size?: Vec3;
}

export interface ObjectEditValidation {
  valid: boolean;
  message: string | null;
  position: Vec3 | null;
  size: Vec3 | null;
}

export type ManipulationEvent =
  | { type: 'phase-change'; phase: ManipulationPhase }
  | { type: 'object-selected'; objectId: string }
  | { type: 'object-released'; objectId: string }
  | { type: 'error'; message: string }
  | { type: 'complete' };

export interface ManipulationEventListeners {
  'phase-change': (phase: ManipulationPhase) => void;
  'object-selected': (objectId: string) => void;
  'object-released': (objectId: string) => void;
  'error': (message: string) => void;
  'complete': () => void;
}

/** Tilt tolerance for release: the interactive IK orientation tolerance (defaultIKOptions, 1e-3 rad). */
export const RELEASE_TILT_TOLERANCE_RAD = 1e-3;
/** Planning work per frame before yielding to rendering (ms). The robot is at rest while planning. */
const PLANNING_BUDGET_MS = 40;

type Step = MotionStep | GripperStep;

export class ManipulationController {
  private readonly sim: Simulation;
  private readonly objects: Map<string, ManipulationObject> = new Map();
  private selectedObjectId: string | null = null;
  private destination: Vec3 | null = null;
  /** Further bin positions the planner may use when the first destination's place chain is blocked. */
  private alternativeDestinations: Array<[number, number]> = [];
  private phase: ManipulationPhase = 'idle';
  private error: string | null = null;
  private failure: PlanFailure | null = null;
  private running = false;
  private paused = false;
  private attachedObjectId: string | null = null;
  private plan: PickPlan | null = null;
  private planning: PlanSteps<PlanResult> | PlanSteps<{ ok: true; steps: Step[] } | { ok: false; failure: PlanFailure }> | null = null;
  private queue: Step[] = [];
  private motion: ScriptedMotion | null = null;
  private recovering = false;
  private recoveryRelease: { support: SupportSurface; pose: Mat4 } | null = null;
  private lastContainment: BinContainment | null = null;
  private readonly history: Array<{ from: ManipulationPhase; to: ManipulationPhase }> = [];
  private listeners: Array<(event: ManipulationEvent) => void> = [];

  constructor(sim: Simulation) {
    this.sim = sim;
    for (const obj of defaultManipulationObjects(sim.config)) this.objects.set(obj.id, obj);
  }

  on<K extends keyof ManipulationEventListeners>(type: K, listener: ManipulationEventListeners[K]): () => void {
    const eventListener = (event: ManipulationEvent) => {
      if (event.type !== type) return;
      switch (event.type) {
        case 'phase-change': (listener as ManipulationEventListeners['phase-change'])(event.phase); break;
        case 'object-selected':
        case 'object-released': (listener as ManipulationEventListeners['object-selected'])(event.objectId); break;
        case 'error': (listener as ManipulationEventListeners['error'])(event.message); break;
        case 'complete': (listener as ManipulationEventListeners['complete'])(); break;
      }
    };
    this.listeners.push(eventListener);
    return () => {
      const idx = this.listeners.indexOf(eventListener);
      if (idx >= 0) this.listeners.splice(idx, 1);
    };
  }

  private emit(event: ManipulationEvent): void {
    for (const listener of this.listeners) listener(event);
  }

  /* ---------------------------------------------------------------- queries */

  getPhase(): ManipulationPhase { return this.phase; }
  getStatus(): ManipulationStatus {
    return {
      phase: this.phase,
      objectId: this.selectedObjectId,
      message: this.phaseMessage(),
      error: this.error,
      progress: this.motion ? this.motion.path.duration > 0 ? Math.min(1, this.motion.time / this.motion.path.duration) : 1 : 0,
    };
  }
  getObjects(): ManipulationObject[] { return Array.from(this.objects.values()); }
  getObject(id: string): ManipulationObject | null { return this.objects.get(id) ?? null; }
  getSelectedObjectId(): string | null { return this.selectedObjectId; }
  getDestination(): Vec3 | null { return this.destination ? [...this.destination] : null; }
  getAttachedObjectId(): string | null { return this.attachedObjectId; }
  getFailure(): PlanFailure | null { return this.failure; }
  getPlan(): PickPlan | null { return this.plan; }
  getTransitionHistory(): ReadonlyArray<{ from: ManipulationPhase; to: ManipulationPhase }> { return this.history; }
  isRunningState(): boolean { return this.running; }
  isPausedState(): boolean { return this.paused; }
  canRecover(): boolean { return !this.running && this.phase === 'failed'; }

  /* ---------------------------------------------------------------- object editing */

  validateObjectEdit(id: string, draft: ObjectEditDraft): ObjectEditValidation {
    const obj = this.objects.get(id);
    if (!obj) return { valid: false, message: 'Object: selected object no longer exists.', position: null, size: null };
    if (this.running || obj.grasped || this.attachedObjectId === id) {
      return { valid: false, message: 'Object: editing is unavailable while the object is held or manipulation is running.', position: null, size: null };
    }
    if (Math.abs(obj.orientation.roll) > 1e-8 || Math.abs(obj.orientation.pitch) > 1e-8 || Math.abs(obj.orientation.yaw) > 1e-8) {
      return { valid: false, message: 'Position and dimensions: tabletop editing currently validates axis-aligned object footprints only.', position: null, size: null };
    }
    const size = draft.size ? [...draft.size] as Vec3 : [...obj.size] as Vec3;
    const xy = draft.positionXY ?? [obj.position[0], obj.position[1]];
    const centerZ = supportedObjectCenterZM(size[2]);
    const candidate: ManipulationObject = { ...obj, size, position: [xy[0], xy[1], centerZ ?? Number.NaN], grasped: false };
    const result = validateObjectPlacement(candidate, [...this.objects.values()], this.sim.config.environment, this.sim.config);
    const issue = result.issues[0];
    if (issue) {
      const field = issue.code.includes('dimension') || issue.code.includes('gripper') || issue.code.includes('shape') || issue.code.includes('contact')
        ? issue.axis ? `${issue.axis.toUpperCase()} dimension` : 'Dimensions'
        : issue.code === 'overlapping_object' ? 'Position' : issue.axis ? `${issue.axis.toUpperCase()} position` : 'Position';
      return { valid: false, message: `${field}: ${issue.message}`, position: null, size: null };
    }
    return { valid: true, message: null, position: candidate.position, size: candidate.size };
  }

  commitObjectEdit(id: string, draft: ObjectEditDraft): ObjectEditValidation {
    const validation = this.validateObjectEdit(id, draft);
    if (!validation.valid || !validation.position || !validation.size) return validation;
    const obj = this.objects.get(id)!;
    obj.position = [...validation.position];
    obj.size = [...validation.size];
    obj.committedPose = poseToMatrix([...obj.position], obj.orientation);
    this.sim.refreshManipulationObjects();
    return validation;
  }

  /* ---------------------------------------------------------------- user commands */

  selectObject(id: string): void {
    if (this.running) return;
    if (this.attachedObjectId && this.attachedObjectId !== id) return;
    if (!this.objects.has(id)) return;
    this.selectedObjectId = id;
    this.error = null;
    this.failure = null;
    this.sim.refreshManipulationObjects();
    this.enter('selection');
    this.emit({ type: 'object-selected', objectId: id });
    this.sim.log('info', `Object selected: ${id}`);
  }

  /** Destination of the object centre: (x, y) is used; the height follows the support surface there. */
  setDestination(position: Vec3): void {
    if (!this.selectedObjectId || this.running) return;
    this.destination = [...position];
    this.alternativeDestinations = [];
    this.error = null;
    this.sim.log('info', `Destination set: [${position.map((v) => v.toFixed(3)).join(', ')}]`);
  }

  /**
   * Destination inside the collection bin for the selected object: the free point of the bin floor
   * farthest from the inner walls and from objects already in the bin, with the next-best points as
   * alternatives for the planner (binPlacementCandidates). Returns the first object-centre position
   * (z on the bin floor) or the reason no position exists; the plan reports the one actually used.
   */
  setBinDestination(): { ok: true; position: Vec3 } | { ok: false; message: string } {
    const obj = this.selectedObjectId ? this.objects.get(this.selectedObjectId) : null;
    if (!obj) return { ok: false, message: 'Select an object first.' };
    if (this.running) return { ok: false, message: 'A run is in progress.' };
    const found = binPlacementCandidates(this.sim.config, this.getObjects(), obj);
    if ('message' in found) return { ok: false, message: found.message };
    const [first, ...rest] = found.candidates;
    const position: Vec3 = [first.xy[0], first.xy[1], binInterior(this.sim.config).floorZ + obj.size[2] / 2];
    this.setDestination(position);
    this.alternativeDestinations = rest.map((c) => c.xy);
    return { ok: true, position };
  }

  /** Whole-volume bin check of the last released object, when its destination was the bin floor. */
  getBinContainment(): BinContainment | null { return this.lastContainment; }

  start(): void {
    if (this.running) return;
    if (!this.selectedObjectId) { this.fail('validation', 'No object selected.'); return; }
    if (this.destination === null) { this.fail('validation', 'No destination defined.'); return; }
    this.error = null;
    this.failure = null;
    this.plan = null;
    this.lastContainment = null;
    this.queue = [];
    this.recovering = false;
    this.running = true;
    this.paused = false;
    if (this.phase !== 'selection') this.enter('selection');
    this.sim.refreshManipulationObjects();
    this.go('validation');
    this.sim.log('info', `Pick-and-place started for object ${this.selectedObjectId}`);
  }

  pause(): void {
    if (!this.running || this.paused) return;
    this.paused = true;
    this.sim.pauseScriptedMotion();
    this.sim.log('info', 'Pick-and-place paused.');
  }

  resume(): void {
    if (!this.running || !this.paused) return;
    this.paused = false;
    this.sim.resumeScriptedMotion();
    this.sim.log('info', 'Pick-and-place resumed.');
  }

  /**
   * Stops the run where it is. Nothing is moved back: an object that is not held stays where it is;
   * a held object stays in the gripper and the run ends in 'failed' so that recover() can place it.
   */
  cancel(): void {
    if (!this.running) return;
    this.stopExecution();
    if (this.attachedObjectId) {
      this.fail(this.phase, `Cancelled while holding ${this.attachedObjectId}; use Recover to place it back.`);
      return;
    }
    this.running = false;
    this.paused = false;
    this.error = null;
    this.enter('idle');
    this.sim.setStatus('Ready', 'ok');
    this.sim.log('warn', 'Pick-and-place cancelled.');
  }

  /** Explicit user action: returns every object to its home pose and clears the task. */
  resetObjects(): void {
    if (this.running && !this.paused) return;
    this.stopExecution();
    this.running = false;
    this.paused = false;
    for (const obj of this.objects.values()) {
      obj.position = [...obj.homePosition];
      obj.grasped = false;
      obj.graspOffset = null;
      obj.graspTransform = null;
      obj.graspTcpPose = null;
      obj.orientation = { roll: 0, pitch: 0, yaw: 0 };
      obj.committedPose = poseToMatrix([...obj.homePosition], obj.orientation);
    }
    this.attachedObjectId = null;
    this.selectedObjectId = null;
    this.destination = null;
    this.alternativeDestinations = [];
    this.error = null;
    this.failure = null;
    this.plan = null;
    this.lastContainment = null;
    this.sim.refreshManipulationObjects();
    this.enter('idle');
    this.sim.log('info', 'All objects reset to initial positions.');
  }

  /**
   * Recovery after a failure. Holding an object: plan and execute a place back at the object's pick
   * location (transport, place, release, retreat). Empty gripper: retreat straight up, or move home.
   */
  recover(): void {
    if (!this.canRecover()) return;
    const held = this.attachedObjectId ? this.objects.get(this.attachedObjectId)! : null;
    this.error = null;
    this.failure = null;
    this.recovering = true;
    this.running = true;
    this.paused = false;
    this.queue = [];
    this.go('recovery');
    this.planning = held ? this.planHeldRecovery(held) : this.planEmptyRecovery();
  }

  /* ---------------------------------------------------------------- held-object pose */

  /** World position of the held object from the current TCP (pure; no state is changed). */
  getAttachedObjectPosition(_tcpPosition?: Vec3, tcpPose: Mat4 = this.sim.fk.endEffector): Vec3 | null {
    const obj = this.attachedObjectId ? this.objects.get(this.attachedObjectId) : null;
    if (!obj?.graspTransform) return null;
    const pose = heldObjectPose(tcpPose, obj.graspTransform);
    return [pose[0][3], pose[1][3], pose[2][3]];
  }

  /** Writes the held object's pose from FK (called once per simulation tick). */
  syncAttachedObject(): void {
    const obj = this.attachedObjectId ? this.objects.get(this.attachedObjectId) : null;
    if (!obj?.graspTransform) return;
    setObjectPoseFromMatrix(obj, heldObjectPose(this.sim.fk.endEffector, obj.graspTransform));
  }

  /* ---------------------------------------------------------------- state machine */

  tick(_dt: number): void {
    if (!this.running || this.paused) return;
    const started = performance.now();
    // Several instantaneous transitions may run in one frame; planning and motion yield.
    for (let guard = 0; guard < 32 && this.running && !this.paused; guard++) {
      if (!this.step(started)) break;
    }
  }

  /** Runs the current state once; returns true when it finished immediately and the next can run. */
  private step(started: number): boolean {
    if (this.planning) return this.stepPlanning(started);
    if (this.motion) return this.stepMotion();
    switch (this.phase) {
      case 'validation': return this.validate();
      case 'verify-grasp': return this.verifyGrasp();
      case 'transfer-planning': return this.transferPlanning();
      case 'pre-place': return this.prePlace();
      case 'verify-release': return this.verifyRelease();
      case 'done': this.finish(); return false;
      default: return this.nextStep();
    }
  }

  private validate(): boolean {
    const obj = this.selectedObjectId ? this.objects.get(this.selectedObjectId) : null;
    if (!obj) return this.fail('validation', 'Selected object not found.');
    if (obj.grasped || this.attachedObjectId) return this.fail('validation', 'An object is already held; release it first (Recover).');
    const dest = resolveDestination(this.sim.config, this.getObjects(), obj, [this.destination![0], this.destination![1]]);
    if ('message' in dest) return this.fail('validation', `Invalid destination: ${dest.message}`);
    const now = this.sim.checkCollisionAt();
    if (now.colliding) return this.fail('validation', `The robot is in collision at the start (${describe(now.hits)}).`, now.hits);
    this.go('feasibility');
    this.sim.setStatus('Planning…', 'busy');
    this.planning = planPickAndPlaceSteps({
      config: this.sim.config, objects: this.getObjects(), objectId: obj.id,
      destinationXY: [this.destination![0], this.destination![1]],
      alternativeDestinationsXY: this.alternativeDestinations,
      startQ: this.sim.q.slice(), startOpening: this.sim.gripper, settings: graspSettingsFor(),
    });
    return true;
  }

  private stepPlanning(started: number): boolean {
    const planning = this.planning!;
    for (;;) {
      const next = planning.next();
      if (next.done) {
        this.planning = null;
        const result = next.value as PlanResult | { ok: true; steps: Step[] } | { ok: false; failure: PlanFailure };
        if (!result.ok) return this.fail(result.failure.phase, result.failure.message, result.failure.hits);
        if ('plan' in result) { this.plan = result.plan; this.queue = [...result.plan.pick]; }
        else this.queue = [...result.steps];
        this.sim.log('info', this.phase === 'feasibility' ? 'Pick-and-place plan validated.' : 'Plan updated.');
        return true;
      }
      if (performance.now() - started > PLANNING_BUDGET_MS) return false;
    }
  }

  private stepMotion(): boolean {
    const motion = this.motion!;
    if (motion.state === 'running' || motion.state === 'paused') return false;
    this.motion = null;
    if (motion.state === 'completed') {
      this.afterStep(this.phase);
      return true;
    }
    const message = motion.blocked?.message ?? `Motion "${motion.label}" ${motion.state}.`;
    return this.fail(this.phase, message, motion.blocked?.hits ?? []);
  }

  /** Starts the next queued plan step. */
  private nextStep(): boolean {
    const step = this.queue.shift();
    if (!step) {
      if (this.recovering) { this.finishRecovery(); return false; }
      return this.fail(this.phase, 'Plan exhausted unexpectedly.');
    }
    if (!this.recovering) this.go(step.phase);
    if (step.kind === 'motion') {
      try {
        this.motion = this.sim.startScriptedMotion(step.path, step.phase);
      } catch (error) {
        return this.fail(this.phase, (error as Error).message);
      }
      return false;
    }
    return this.gripperStep(step);
  }

  private gripperStep(step: GripperStep): boolean {
    const obj = this.selectedObjectId ? this.objects.get(this.selectedObjectId) ?? null : null;
    if (step.phase === 'grasp') {
      const result = this.sim.moveGripperChecked(step.toPercent, fingerTouchAllowance(objectName(obj!.id)));
      if (!result.ok) return this.fail('grasp', `Gripper closing blocked at ${result.openingPercent.toFixed(2)} % (${describe(result.hits)}).`, result.hits);
      this.go('verify-grasp');
      return true;
    }
    if (step.phase === 'release') return this.release(step);
    const result = this.sim.moveGripperChecked(step.toPercent);
    if (!result.ok) return this.fail('open', `Gripper opening blocked at ${result.openingPercent.toFixed(2)} % (${describe(result.hits)}).`, result.hits);
    return true;
  }

  private afterStep(phase: ManipulationPhase): void {
    if (this.recovering) return;
    if (phase === 'lift') this.go('transfer-planning');
    else if (phase === 'transport') this.go('pre-place');
    else if (phase === 'retreat') this.go('done');
  }

  private verifyGrasp(): boolean {
    const obj = this.objects.get(this.selectedObjectId!)!;
    const d = this.sim.fingerDistancesTo(objectName(obj.id), fingerTouchAllowance(objectName(obj.id)));
    if (!(Math.abs(d.left) <= CONTACT_TOLERANCE && Math.abs(d.right) <= CONTACT_TOLERANCE)) {
      return this.fail('verify-grasp', `Grasp not verified: finger–face distances ${(d.left * 1000).toFixed(3)} / ${(d.right * 1000).toFixed(3)} mm (need both within ±${(CONTACT_TOLERANCE * 1000).toFixed(1)} mm).`);
    }
    const tcp = this.sim.fk.endEffector;
    const objectPose = poseToMatrix([...obj.position], obj.orientation);
    obj.graspTransform = attachTransform(tcp, objectPose);
    obj.graspTcpPose = tcp.map((row) => [...row]);
    obj.graspOffset = [obj.graspTransform[0][3], obj.graspTransform[1][3], obj.graspTransform[2][3]];
    obj.committedPose = objectPose;
    obj.grasped = true;
    this.attachedObjectId = obj.id;
    this.sim.refreshManipulationObjects();
    this.sim.log('info', `Grasp verified (finger contact ${(d.left * 1000).toFixed(3)} / ${(d.right * 1000).toFixed(3)} mm); ${obj.id} attached.`);
    this.emit({ type: 'object-selected', objectId: obj.id });
    return this.nextStep();
  }

  private transferPlanning(): boolean {
    const obj = this.objects.get(this.attachedObjectId!)!;
    const plan = this.plan!;
    const same = obj.graspTransform!.every((row, i) => row.every((v, j) => Math.abs(v - plan.objectInTcp[i][j]) <= 1e-9));
    const startMatches = this.sim.q.every((v, j) => Math.abs(v - plan.q.lift[j]) <= 1e-9);
    if (same && startMatches) {
      this.queue = [...plan.place];
      return this.nextStep();
    }
    this.sim.log('info', 'Captured grasp differs from the planned one; re-planning the place chain.');
    this.planning = this.placeChainSteps(obj, plan.candidate, plan.support, plan.destinationPose);
    return false;
  }

  private *placeChainSteps(obj: ManipulationObject, candidate: PickPlan['candidate'], support: SupportSurface, pose: Mat4): PlanSteps<{ ok: true; steps: Step[] } | { ok: false; failure: PlanFailure }> {
    const result = yield* planPlaceChain(
      { config: this.sim.config, objects: this.getObjects(), settings: graspSettingsFor() },
      obj, candidate, support, pose, obj.graspTransform!, this.sim.q.slice(),
    );
    if (!result.ok) return result;
    if (this.plan) this.plan = { ...this.plan, place: result.steps, q: { ...this.plan.q, ...result.q } };
    return { ok: true, steps: result.steps };
  }

  private prePlace(): boolean {
    const plan = this.plan!;
    const obj = this.objects.get(this.attachedObjectId!)!;
    const others = this.getObjects().filter((o) => o.id !== obj.id);
    const dest = resolveDestination(this.sim.config, others, obj, [plan.destinationPose[0][3], plan.destinationPose[1][3]]);
    if ('message' in dest) return this.fail('pre-place', `Destination no longer valid: ${dest.message}`);
    const placeHits = this.sim.checkCollisionAt(plan.q.place).hits;
    if (placeHits.length) return this.fail('pre-place', `Place configuration now collides (${describe(placeHits)}).`, placeHits);
    return this.nextStep();
  }

  /** Rest check → open (payload still attached) → detach at the measured pose. */
  private release(step: GripperStep): boolean {
    const obj = this.objects.get(this.attachedObjectId!)!;
    const target = this.recovering ? this.recoveryRelease! : { support: this.plan!.support, pose: this.plan!.destinationPose };
    const pose = heldObjectPose(this.sim.fk.endEffector, obj.graspTransform!);
    const rest = checkRelease(obj, pose, target.support, CONTACT_TOLERANCE, RELEASE_TILT_TOLERANCE_RAD);
    if (!rest.ok) return this.fail('release', `${rest.message} The object is still held.`);
    const open = this.sim.moveGripperChecked(step.toPercent);
    if (!open.ok) return this.fail('release', `Gripper opening blocked at ${open.openingPercent.toFixed(2)} % (${describe(open.hits)}); the object is still held.`, open.hits);
    // Detach. The measured pose differs from resting exactly on the support by at most the checked
    // tolerances (|gap| ≤ 0.1 mm, tilt ≤ 1 mrad); the object is set down on the support with its yaw,
    // and the correction is reported.
    setObjectPoseFromMatrix(obj, pose);
    const settledZ = target.support.z + obj.size[2] / 2;
    const correction = Math.abs(obj.position[2] - settledZ);
    obj.position = [obj.position[0], obj.position[1], settledZ];
    obj.orientation = { roll: 0, pitch: 0, yaw: obj.orientation.yaw };
    obj.committedPose = poseToMatrix([...obj.position], obj.orientation);
    obj.grasped = false;
    obj.graspOffset = null;
    obj.graspTransform = null;
    obj.graspTcpPose = null;
    this.attachedObjectId = null;
    this.sim.refreshManipulationObjects();
    this.sim.log('info', `Released ${obj.id} on ${target.support.name} (settle ${(correction * 1000).toFixed(4)} mm, tilt ${(rest.tiltRad * 1000).toFixed(4)} mrad).`);
    this.emit({ type: 'object-released', objectId: obj.id });
    if (!this.recovering) this.go('verify-release');
    return true;
  }

  private verifyRelease(): boolean {
    const obj = this.objects.get(this.selectedObjectId!)!;
    const d = this.sim.fingerDistancesTo(objectName(obj.id));
    if (!(d.left > 0 && d.right > 0)) {
      return this.fail('verify-release', `Release not verified: fingers still touch the object (${(d.left * 1000).toFixed(3)} / ${(d.right * 1000).toFixed(3)} mm).`);
    }
    const dest = this.plan!.destinationPose;
    const error = Math.hypot(obj.position[0] - dest[0][3], obj.position[1] - dest[1][3], obj.position[2] - dest[2][3]);
    if (error > CONTACT_TOLERANCE) return this.fail('verify-release', `Object is ${(error * 1000).toFixed(3)} mm from the planned destination.`);
    if (this.plan!.support.name === BIN_SUPPORT_NAME) {
      // The released object's actual pose, not the commanded target, must lie wholly inside the bin.
      const containment = binContainment(this.sim.config, obj, CONTACT_TOLERANCE);
      this.lastContainment = containment;
      if (!containment.inside) return this.fail('verify-release', containment.message);
      this.sim.log('info', containment.message);
    }
    this.sim.log('info', `Release verified: object ${(error * 1000).toFixed(4)} mm from the destination; finger clearance ${(Math.min(d.left, d.right) * 1000).toFixed(2)} mm.`);
    return this.nextStep();
  }

  private finish(): void {
    this.running = false;
    this.paused = false;
    this.sim.setStatus('Pick and place complete', 'ok');
    this.sim.log('info', 'Pick-and-place complete.');
    this.emit({ type: 'complete' });
  }

  /* ---------------------------------------------------------------- recovery */

  private *planHeldRecovery(obj: ManipulationObject): PlanSteps<{ ok: true; steps: Step[] } | { ok: false; failure: PlanFailure }> {
    const origin = obj.committedPose;
    const others = this.getObjects().filter((o) => o.id !== obj.id);
    const dest = resolveDestination(this.sim.config, others, obj, [origin[0][3], origin[1][3]]);
    if ('message' in dest) return { ok: false, failure: { phase: 'validation', message: `Recovery: pick location unusable: ${dest.message}`, hits: [] } };
    this.recoveryRelease = dest;
    const opening = this.sim.gripper;
    const result = yield* planPlaceChain(
      { config: this.sim.config, objects: this.getObjects(), settings: graspSettingsFor() },
      obj, { contactPercent: opening, preOpenPercent: this.plan?.candidate.preOpenPercent
        ?? Math.min(100, opening + (100 * graspSettingsFor().lateralClearanceM) / gripperGeometry(this.sim.config).maxGapM) },
      dest.support, dest.pose, obj.graspTransform!, this.sim.q.slice(),
    );
    return result.ok ? { ok: true, steps: result.steps } : result;
  }

  private *planEmptyRecovery(): PlanSteps<{ ok: true; steps: Step[] } | { ok: false; failure: PlanFailure }> {
    const config = this.sim.config;
    const world = { obstacles: getObstacles(config, this.getObjects()), opening: this.sim.gripper, payload: null };
    const up = yield* verticalLine(config, this.sim.q.slice(), graspSettingsFor().retreatHeightM, world);
    if (up.path) return { ok: true, steps: [{ kind: 'motion', phase: 'retreat', path: up.path }] };
    yield;
    const home = jointMove(config, this.sim.q.slice(), config.homeAngles, world);
    if (home.path) return { ok: true, steps: [{ kind: 'motion', phase: 'retreat', path: home.path }] };
    return { ok: false, failure: { phase: 'retreat', message: `Recovery: no collision-free retreat (${up.message}; home: ${home.message}).`, hits: home.hits } };
  }

  private finishRecovery(): void {
    this.recovering = false;
    this.recoveryRelease = null;
    this.running = false;
    this.paused = false;
    this.go('idle');
    this.sim.log('info', 'Recovery complete.');
  }

  /* ---------------------------------------------------------------- transitions */

  private go(next: ManipulationPhase): void {
    if (!TRANSITIONS[this.phase].next.includes(next)) {
      throw new Error(`Illegal manipulation transition ${this.phase} → ${next}.`);
    }
    this.enter(next);
  }

  /** Global transitions (fail, cancel, reset, select) bypass the forward table. */
  private enter(next: ManipulationPhase): void {
    this.history.push({ from: this.phase, to: next });
    if (this.history.length > 200) this.history.shift();
    this.phase = next;
    this.emit({ type: 'phase-change', phase: next });
  }

  private fail(phase: PlanFailure['phase'] | ManipulationPhase, message: string, hits: CollisionHit[] = []): false {
    this.stopExecution();
    this.running = false;
    this.paused = false;
    this.recovering = false;
    this.error = message;
    this.failure = { phase: phase as PlanFailure['phase'], message, hits };
    this.sim.setStatus('Pick and place failed', 'error');
    this.sim.log('error', `Pick and place failed (${phase}): ${message}`);
    this.enter('failed');
    this.emit({ type: 'error', message });
    return false;
  }

  private stopExecution(): void {
    this.planning = null;
    this.queue = [];
    if (this.motion) { this.sim.endScriptedMotion(); this.motion = null; }
  }

  private phaseMessage(): string {
    const messages: Record<ManipulationPhase, string> = {
      idle: 'Idle',
      selection: this.destination ? 'Ready to start' : 'Select a destination',
      validation: 'Validating object and destination',
      feasibility: 'Checking grasp feasibility and planning',
      'pre-grasp': 'Moving to pre-grasp',
      open: 'Opening gripper',
      approach: 'Approaching object',
      grasp: 'Closing gripper',
      'verify-grasp': 'Verifying grasp',
      lift: 'Lifting object',
      'transfer-planning': 'Planning transfer',
      transport: 'Transporting object',
      'pre-place': 'Checking placement',
      place: 'Placing object',
      release: 'Releasing object',
      'verify-release': 'Verifying release',
      retreat: 'Retreating',
      done: 'Complete',
      failed: 'Failed',
      recovery: 'Recovering',
    };
    return messages[this.phase];
  }
}

const objectName = (id: string) => `work object ${id}`;

function describe(hits: readonly CollisionHit[]): string {
  const first = hits[0];
  return first ? `${first.component ?? `J${first.jointIndex}`} vs ${first.obstacle}` : 'no contact reported';
}
