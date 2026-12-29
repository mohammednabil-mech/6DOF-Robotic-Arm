import { DHRow } from '../kinematics/DHParameters';
import { FKResult, forwardKinematics } from '../kinematics/ForwardKinematics';
import { JointLimit } from '../kinematics/Limits';
import {
  Vec3, column, cross3, dot3, mul3, norm3, position, rotationOf, rotationVectorFromMatrix, sub3, transpose3, wrapPi,
} from '../kinematics/Transformation';
import { mulberry32 } from '../math/LinearAlgebra';

export interface StudentFrame {
  z: Vec3;
  x: Vec3;
  o: Vec3;
}

export interface StudentSolution {
  /** Frames 1..6; frame 0 is the fixed base frame. */
  frames: StudentFrame[];
  dh: DHRow[];
}

export interface JointAxis {
  origin: Vec3;
  direction: Vec3;
}

export interface DHReference {
  /** Frames 0..6 computed from the current robot config at q = 0. */
  frames: StudentFrame[];
  /** Physical revolute axes 1..6, each expressed in the base frame at q = 0. */
  jointAxes: JointAxis[];
}

export interface DHExerciseSettings {
  positionTolerance: number;
  angularTolerance: number;
  randomPoseCount: number;
  randomSeed: number;
  unitTolerance: number;
  zeroPoseJointTolerance: number;
  axisVectorInputStep: number;
  jointJogDegrees: number;
  coordinateInputStep: number;
  parameterInputStep: number;
}

export const DH_EXERCISE_SETTINGS: Readonly<DHExerciseSettings> = {
  positionTolerance: 0.001,
  angularTolerance: Math.PI / 360,
  randomPoseCount: 200,
  randomSeed: 0xD4A55,
  unitTolerance: 1e-6,
  zeroPoseJointTolerance: 1e-8,
  axisVectorInputStep: 0.1,
  jointJogDegrees: 10,
  coordinateInputStep: 1,
  parameterInputStep: 1,
};

export interface FrameRuleViolation {
  id: string;
  frame: number;
  joint?: number;
  message: string;
}

export interface FrameRuleResult {
  passed: boolean;
  violations: FrameRuleViolation[];
}

export interface TableParameterDifference {
  parameter: keyof Pick<DHRow, 'thetaOffset' | 'd' | 'a' | 'alpha'>;
  difference: number;
  tolerance: number;
  passed: boolean;
}

export interface TableRowCheck {
  row: number;
  parameters: TableParameterDifference[];
  passed: boolean;
}

export interface TableCheckResult {
  passed: boolean;
  rows: TableRowCheck[];
}

export interface JointAxisError {
  joint: number;
  originDistance: number;
  directionAngle: number;
  passed: boolean;
}

export interface FunctionalEquivalenceOptions {
  limits: readonly JointLimit[];
  sampleCount?: number;
  seed?: number;
  settings?: Partial<Pick<DHExerciseSettings, 'positionTolerance' | 'angularTolerance'>>;
}

export interface FunctionalEquivalenceResult {
  passed: boolean;
  sampleCount: number;
  maxPositionError: number;
  maxOrientationError: number;
  maxAxisOriginError: number;
  maxAxisDirectionError: number;
  firstDivergentJoint: number | null;
  axisErrors: JointAxisError[];
}

export interface DHDifference {
  row: number;
  parameters: TableParameterDifference[];
}

export interface ReferenceComparison {
  verdict: 'identical' | 'equivalent-alternative' | 'different';
  differingRows: DHDifference[];
  explanation: string;
}

export type ExerciseStage = 1 | 2 | 3 | 4;

export type ProgressiveHint =
  | { level: 1; textId: 'dh-rule-reminder' }
  | { level: 2; wrongFrames: number[] }
  | { level: 3; frame: number; expectedAxis: Vec3 }
  | { level: 4; frame: number; referenceFrame: StudentFrame };

export interface VerificationResult {
  rules: FrameRuleResult;
  table: TableCheckResult;
  functional: FunctionalEquivalenceResult;
  comparison: ReferenceComparison;
  passed: boolean;
}

const BASE_FRAME: StudentFrame = { x: [1, 0, 0], z: [0, 0, 1], o: [0, 0, 0] };
const clampUnit = (value: number): number => Math.max(-1, Math.min(1, value));

function frameFromMatrix(matrix: number[][]): StudentFrame {
  return { o: position(matrix), x: column(matrix, 0), z: column(matrix, 2) };
}

function directionAngle(a: Vec3, b: Vec3): number {
  const na = norm3(a);
  const nb = norm3(b);
  if (na < 1e-12 || nb < 1e-12) return Math.PI;
  return Math.acos(clampUnit(dot3(a, b) / (na * nb)));
}

function validateSixRows(dh: readonly DHRow[], label: string): void {
  if (dh.length !== 6) throw new Error(`${label} must contain exactly six DH rows.`);
  for (const [index, row] of dh.entries()) {
    if (![row.thetaOffset, row.d, row.a, row.alpha].every(Number.isFinite)) {
      throw new Error(`${label} row ${index + 1} contains a non-finite value.`);
    }
  }
}

function referenceAxes(fk: FKResult): JointAxis[] {
  return Array.from({ length: 6 }, (_, index) => ({
    origin: position(fk.frames[index]),
    direction: column(fk.frames[index], 2),
  }));
}

/** Builds the live reference geometry from the supplied robot DH table at q = 0. */
export function referenceFrames(dh: readonly DHRow[]): DHReference {
  validateSixRows(dh, 'Reference DH table');
  const fk = forwardKinematics(dh, new Array<number>(6).fill(0));
  return {
    frames: fk.frames.map(frameFromMatrix),
    jointAxes: referenceAxes(fk),
  };
}

/** Checks a stage-one list of joint-axis directions against the physical axes. */
export function checkJointAxisAssignments(
  directions: readonly Vec3[],
  reference: DHReference,
  settings: Pick<DHExerciseSettings, 'angularTolerance' | 'unitTolerance'> = DH_EXERCISE_SETTINGS,
): FrameRuleResult {
  const violations: FrameRuleViolation[] = [];
  if (directions.length !== 6) {
    return {
      passed: false,
      violations: [{
        id: 'joint-axis-count',
        frame: 0,
        message: `Expected six joint-axis directions; received ${directions.length}.`,
      }],
    };
  }
  directions.forEach((direction, index) => {
    const length = norm3(direction);
    if (!Number.isFinite(length) || Math.abs(length - 1) > settings.unitTolerance) {
      violations.push({
        id: 'joint-axis-unit',
        frame: index,
        joint: index + 1,
        message: `The direction assigned to joint ${index + 1} must be a unit vector.`,
      });
      return;
    }
    if (directionAngle(direction, reference.jointAxes[index].direction) > settings.angularTolerance) {
      violations.push({
        id: 'joint-axis-direction',
        frame: index,
        joint: index + 1,
        message: `The assigned z${index} direction does not match the positive axis of joint ${index + 1}.`,
      });
    }
  });
  return { passed: violations.length === 0, violations };
}

/** Validates standard-DH frame geometry and coincidence with each physical joint axis. */
export function checkFrameRules(
  frames: readonly StudentFrame[],
  reference: DHReference,
  settings: Pick<DHExerciseSettings, 'positionTolerance' | 'angularTolerance' | 'unitTolerance'> = DH_EXERCISE_SETTINGS,
): FrameRuleResult {
  const violations: FrameRuleViolation[] = [];
  if (frames.length !== 6) {
    return {
      passed: false,
      violations: [{
        id: 'frame-count',
        frame: frames.length + 1,
        message: `Expected student frames 1..6; received ${frames.length} frames.`,
      }],
    };
  }

  const checkFrameAxes = (frame: StudentFrame, index: number) => {
    const xLength = norm3(frame.x);
    const zLength = norm3(frame.z);
    if (!Number.isFinite(xLength) || Math.abs(xLength - 1) > settings.unitTolerance) {
      violations.push({ id: 'x-axis-unit', frame: index, message: `Frame ${index} x must be a unit vector.` });
    }
    if (!Number.isFinite(zLength) || Math.abs(zLength - 1) > settings.unitTolerance) {
      violations.push({ id: 'z-axis-unit', frame: index, message: `Frame ${index} z must be a unit vector.` });
    }
    if (xLength >= 1e-12 && zLength >= 1e-12 &&
      Math.abs(dot3(frame.x, frame.z) / (xLength * zLength)) > Math.sin(settings.angularTolerance)) {
      violations.push({ id: 'axes-not-orthogonal', frame: index, message: `Frame ${index} x and z must be perpendicular.` });
    }
    if (!frame.o.every(Number.isFinite)) {
      violations.push({ id: 'frame-origin-finite', frame: index, message: `Frame ${index} origin must contain finite coordinates.` });
    }
  };

  frames.forEach((frame, offset) => {
    const index = offset + 1;
    checkFrameAxes(frame, index);
    const previous = index === 1 ? BASE_FRAME : frames[offset - 1];
    const previousAxis = reference.jointAxes[offset];
    const prevLength = norm3(previous.z);
    const xLength = norm3(frame.x);
    if (prevLength >= 1e-12 && xLength >= 1e-12) {
      const perpendicular = Math.abs(dot3(previous.z, frame.x) / (prevLength * xLength));
      if (perpendicular > Math.sin(settings.angularTolerance)) {
        violations.push({
          id: 'dh1',
          frame: index,
          joint: index,
          message: `DH1: x${index} must be perpendicular to z${index - 1}.`,
        });
      }

      const delta = sub3(frame.o, previous.o);
      const normal = cross3(previous.z, frame.x);
      const normalLength = norm3(normal);
      const distanceFromDHPlane = normalLength > 1e-12
        ? Math.abs(dot3(delta, normal)) / normalLength
        : norm3(delta);
      if (distanceFromDHPlane > settings.positionTolerance) {
        violations.push({
          id: 'dh2',
          frame: index,
          joint: index,
          message: `DH2: the x${index} axis does not intersect z${index - 1} at the assigned origin.`,
        });
      }
    }

    const axisLength = norm3(previous.z);
    if (axisLength >= 1e-12) {
      const angle = directionAngle(previous.z, previousAxis.direction);
      if (angle > settings.angularTolerance) {
        violations.push({
          id: 'joint-axis-direction',
          frame: index - 1,
          joint: index,
          message: `The assigned z${index - 1} does not match physical joint ${index}'s positive axis.`,
        });
      }
      const offsetFromAxis = norm3(cross3(sub3(previous.o, previousAxis.origin), previousAxis.direction));
      if (offsetFromAxis > settings.positionTolerance) {
        violations.push({
          id: 'joint-axis-origin',
          frame: index - 1,
          joint: index,
          message: `The origin of frame ${index - 1} is not on physical joint ${index}'s axis.`,
        });
      }
    }
  });

  const givenTool = reference.frames[6];
  const studentTool = frames[5];
  if (norm3(sub3(studentTool.o, givenTool.o)) > settings.positionTolerance) {
    violations.push({
      id: 'tool-frame-position',
      frame: 6,
      message: 'Frame 6 origin must coincide with the given TCP.',
    });
  }
  if (directionAngle(studentTool.x, givenTool.x) > settings.angularTolerance ||
    directionAngle(studentTool.z, givenTool.z) > settings.angularTolerance) {
    violations.push({
      id: 'tool-frame-orientation',
      frame: 6,
      message: 'Frame 6 axes must coincide with the given tool frame.',
    });
  }
  return { passed: violations.length === 0, violations };
}

/** Derives standard-DH rows from student frames 1..6 and the fixed base frame. */
export function extractDH(frames: readonly StudentFrame[]): DHRow[] {
  if (frames.length !== 6) throw new Error('DH extraction requires student frames 1..6.');
  return frames.map((frame, offset) => {
    const index = offset + 1;
    const previous = index === 1 ? BASE_FRAME : frames[offset - 1];
    const delta = sub3(frame.o, previous.o);
    const y = cross3(previous.z, frame.x);
    return {
      name: `J${index}`,
      thetaOffset: Math.atan2(dot3(cross3(previous.x, frame.x), previous.z), dot3(previous.x, frame.x)),
      d: dot3(delta, previous.z),
      a: dot3(delta, frame.x),
      alpha: Math.atan2(dot3(cross3(previous.z, frame.z), frame.x), dot3(previous.z, frame.z)),
    };
  });
}

function parameterDifference(
  parameter: TableParameterDifference['parameter'],
  actual: number,
  expected: number,
  settings: Pick<DHExerciseSettings, 'positionTolerance' | 'angularTolerance'>,
): TableParameterDifference {
  const angular = parameter === 'thetaOffset' || parameter === 'alpha';
  const difference = angular ? wrapPi(actual - expected) : actual - expected;
  const tolerance = angular ? settings.angularTolerance : settings.positionTolerance;
  return { parameter, difference, tolerance, passed: Math.abs(difference) <= tolerance };
}

/** Compares typed rows to the DH table derived from the learner's own frames. */
export function checkTableAgainstFrames(
  table: readonly DHRow[],
  frames: readonly StudentFrame[],
  settings: Pick<DHExerciseSettings, 'positionTolerance' | 'angularTolerance'> = DH_EXERCISE_SETTINGS,
): TableCheckResult {
  if (table.length !== 6 || frames.length !== 6) {
    return { passed: false, rows: [] };
  }
  const derived = extractDH(frames);
  const rows = table.map((row, index) => {
    const expected = derived[index];
    const parameters = (['thetaOffset', 'd', 'a', 'alpha'] as const).map((parameter) =>
      parameterDifference(parameter, row[parameter], expected[parameter], settings));
    return { row: index + 1, parameters, passed: parameters.every((item) => item.passed) };
  });
  return { passed: rows.every((row) => row.passed), rows };
}

function jointAxesAt(fk: FKResult): JointAxis[] {
  return Array.from({ length: 6 }, (_, index) => ({
    origin: position(fk.frames[index]),
    direction: column(fk.frames[index], 2),
  }));
}

/** Checks final-pose and per-joint-axis equivalence over deterministic in-limit poses. */
export function functionalEquivalence(
  studentDH: readonly DHRow[],
  referenceDH: readonly DHRow[],
  options: FunctionalEquivalenceOptions,
): FunctionalEquivalenceResult {
  validateSixRows(studentDH, 'Student DH table');
  validateSixRows(referenceDH, 'Reference DH table');
  if (options.limits.length !== 6 || options.limits.some((limit) =>
    !Number.isFinite(limit.min) || !Number.isFinite(limit.max) || limit.min > limit.max)) {
    throw new Error('Functional equivalence requires six valid joint limits.');
  }
  const sampleCount = options.sampleCount ?? DH_EXERCISE_SETTINGS.randomPoseCount;
  if (!Number.isInteger(sampleCount) || sampleCount < 1) throw new Error('Sample count must be a positive integer.');
  const settings = { ...DH_EXERCISE_SETTINGS, ...options.settings };
  const random = mulberry32(options.seed ?? DH_EXERCISE_SETTINGS.randomSeed);
  let maxPositionError = 0;
  let maxOrientationError = 0;
  const axisErrors = Array.from({ length: 6 }, (_, index) => ({
    joint: index + 1,
    originDistance: 0,
    directionAngle: 0,
    passed: true,
  }));
  let firstDivergentJoint: number | null = null;

  for (let sample = 0; sample < sampleCount; sample++) {
    const q = options.limits.map((limit) => limit.min + random() * (limit.max - limit.min));
    const student = forwardKinematics(studentDH, q);
    const reference = forwardKinematics(referenceDH, q);
    maxPositionError = Math.max(maxPositionError, norm3(sub3(student.position, reference.position)));
    const relativeRotation = mul3(rotationOf(student.endEffector), transpose3(rotationOf(reference.endEffector)));
    maxOrientationError = Math.max(maxOrientationError, norm3(rotationVectorFromMatrix(relativeRotation)));

    const studentAxes = jointAxesAt(student);
    const referenceAxes = jointAxesAt(reference);
    studentAxes.forEach((axis, index) => {
      const expected = referenceAxes[index];
      const originDistance = norm3(cross3(sub3(axis.origin, expected.origin), expected.direction));
      const angle = directionAngle(axis.direction, expected.direction);
      const result = axisErrors[index];
      result.originDistance = Math.max(result.originDistance, originDistance);
      result.directionAngle = Math.max(result.directionAngle, angle);
      result.passed = result.originDistance <= settings.positionTolerance &&
        result.directionAngle <= settings.angularTolerance;
      if (!result.passed && firstDivergentJoint === null) firstDivergentJoint = index + 1;
    });
  }

  const maxAxisOriginError = Math.max(...axisErrors.map((axis) => axis.originDistance));
  const maxAxisDirectionError = Math.max(...axisErrors.map((axis) => axis.directionAngle));
  return {
    passed: maxPositionError <= settings.positionTolerance &&
      maxOrientationError <= settings.angularTolerance &&
      axisErrors.every((axis) => axis.passed),
    sampleCount,
    maxPositionError,
    maxOrientationError,
    maxAxisOriginError,
    maxAxisDirectionError,
    firstDivergentJoint,
    axisErrors,
  };
}

function differingRows(
  table: readonly DHRow[],
  reference: readonly DHRow[],
  settings: Pick<DHExerciseSettings, 'positionTolerance' | 'angularTolerance'>,
): DHDifference[] {
  return table.flatMap((row, index) => {
    const expected = reference[index];
    const parameters = (['thetaOffset', 'd', 'a', 'alpha'] as const).map((parameter) =>
      parameterDifference(parameter, row[parameter], expected[parameter], settings));
    const significant = parameters.filter((item) => Math.abs(item.difference) > 1e-10);
    return significant.length ? [{ row: index + 1, parameters: significant }] : [];
  });
}

/** Reports table differences without treating row equality as the functional grading rule. */
export function compareWithReference(
  studentDH: readonly DHRow[],
  referenceDH: readonly DHRow[],
  equivalence?: FunctionalEquivalenceResult,
): ReferenceComparison {
  validateSixRows(studentDH, 'Student DH table');
  validateSixRows(referenceDH, 'Reference DH table');
  const differences = differingRows(studentDH, referenceDH, DH_EXERCISE_SETTINGS);
  if (differences.length === 0) {
    return {
      verdict: 'identical',
      differingRows: [],
      explanation: 'The submitted table matches the live robot table (angles compared modulo 2π).',
    };
  }
  if (equivalence?.passed) {
    return {
      verdict: 'equivalent-alternative',
      differingRows: differences,
      explanation: 'The sampled poses and joint axes are functionally equivalent. Equivalent DH tables can arise by sliding an origin along parallel joint axes (opposite d offsets, such as d2 = δ and d3 = −δ) or by choosing equivalent x-axis signs.',
    };
  }
  return {
    verdict: 'different',
    differingRows: differences,
    explanation: equivalence?.firstDivergentJoint
      ? `The sampled forward kinematics differ; the first divergent physical axis is joint ${equivalence.firstDivergentJoint}.`
      : 'The submitted table differs from the live robot table and functional equivalence has not been demonstrated.',
  };
}

export class ExerciseSession {
  stage: ExerciseStage = 1;
  hintLevel = 0;
  attempts = 0;
  hintsUsed = 0;
  checkResults: {
    axes?: FrameRuleResult;
    frames?: FrameRuleResult;
    table?: TableCheckResult;
    verification?: VerificationResult;
  } = {};
  private solutionRevealed = false;
  private lastViolations: FrameRuleViolation[] = [];
  private readonly reference: DHReference;
  private readonly referenceDH: readonly DHRow[];
  private readonly limits: readonly JointLimit[];
  private readonly settings: DHExerciseSettings;

  constructor(
    referenceDH: readonly DHRow[],
    limits: readonly JointLimit[],
    settings: DHExerciseSettings = DH_EXERCISE_SETTINGS,
  ) {
    this.referenceDH = referenceDH.map((row) => ({ ...row }));
    this.limits = limits.map((limit) => ({ ...limit }));
    this.settings = { ...settings };
    this.reference = referenceFrames(this.referenceDH);
  }

  get revealed(): boolean { return this.solutionRevealed; }
  get isRevealed(): boolean { return this.solutionRevealed; }

  checkAxes(directions: readonly Vec3[]): FrameRuleResult {
    this.attempts++;
    const result = checkJointAxisAssignments(directions, this.reference, this.settings);
    this.checkResults.axes = result;
    this.lastViolations = result.violations;
    if (result.passed) this.stage = Math.max(this.stage, 2) as ExerciseStage;
    return result;
  }

  checkFrames(frames: readonly StudentFrame[]): FrameRuleResult {
    this.attempts++;
    const result = checkFrameRules(frames, this.reference, this.settings);
    this.checkResults.frames = result;
    this.lastViolations = result.violations;
    if (result.passed) this.stage = Math.max(this.stage, 3) as ExerciseStage;
    return result;
  }

  checkTable(table: readonly DHRow[], frames: readonly StudentFrame[]): TableCheckResult {
    this.attempts++;
    const result = checkTableAgainstFrames(table, frames, this.settings);
    this.checkResults.table = result;
    if (result.passed) this.stage = 4;
    return result;
  }

  verify(solution: StudentSolution): VerificationResult {
    this.attempts++;
    const rules = checkFrameRules(solution.frames, this.reference, this.settings);
    const table = checkTableAgainstFrames(solution.dh, solution.frames, this.settings);
    const functional = functionalEquivalence(solution.dh, this.referenceDH, {
      limits: this.limits,
      sampleCount: this.settings.randomPoseCount,
      seed: this.settings.randomSeed,
      settings: this.settings,
    });
    const comparison = compareWithReference(solution.dh, this.referenceDH, functional);
    const result = { rules, table, functional, comparison, passed: rules.passed && table.passed && functional.passed };
    this.checkResults.verification = result;
    this.lastViolations = rules.violations;
    this.stage = 4;
    return result;
  }

  nextHint(): ProgressiveHint {
    this.hintLevel = Math.min(4, this.hintLevel + 1);
    this.hintsUsed++;
    if (this.hintLevel === 1) return { level: 1, textId: 'dh-rule-reminder' };

    const wrongFrames = Array.from(new Set(this.lastViolations.map((violation) => violation.frame))).sort((a, b) => a - b);
    if (this.hintLevel === 2) return { level: 2, wrongFrames };

    const frame = wrongFrames.find((index) => index >= 0 && index < this.reference.frames.length) ?? 1;
    if (this.hintLevel === 3) {
      const joint = Math.min(Math.max(frame, 0), this.reference.jointAxes.length - 1);
      return { level: 3, frame, expectedAxis: [...this.reference.jointAxes[joint].direction] as Vec3 };
    }
    const referenceIndex = Math.max(0, Math.min(6, frame));
    return { level: 4, frame: referenceIndex, referenceFrame: { ...this.reference.frames[referenceIndex] } };
  }

  reveal(): void {
    this.solutionRevealed = true;
  }

  revealedSolution(): {
    frames: StudentFrame[];
    dh: DHRow[];
    derivation: DHRow[];
    comparison: ReferenceComparison;
  } | null {
    if (!this.solutionRevealed) return null;
    const frames = this.reference.frames.slice(1).map((frame) => ({
      x: [...frame.x] as Vec3,
      z: [...frame.z] as Vec3,
      o: [...frame.o] as Vec3,
    }));
    const dh = this.referenceDH.map((row) => ({ ...row }));
    const derivation = extractDH(frames);
    return {
      frames,
      dh,
      derivation,
      comparison: compareWithReference(derivation, this.referenceDH),
    };
  }
}
