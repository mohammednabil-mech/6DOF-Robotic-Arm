import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { FEATURES, ModeController } from '../src/core/Modes';
import { cloneDH } from '../src/kinematics/DHParameters';
import {
  ExerciseSession, StudentFrame, checkFrameRules, checkJointAxisAssignments, checkTableAgainstFrames,
  compareWithReference, extractDH, functionalEquivalence, referenceFrames,
} from '../src/learning/DHExercise';

const config = createDefaultConfig();
const reference = referenceFrames(config.dh);
const referenceStudentFrames = reference.frames.slice(1);
const solutionDH = extractDH(referenceStudentFrames);

describe('DH frame assignment exercise', () => {
  it('derives reference frames that satisfy frame rules and reproduces the live DH table', () => {
    expect(checkFrameRules(referenceStudentFrames, reference).passed).toBe(true);
    const extracted = extractDH(referenceStudentFrames);
    extracted.forEach((row, index) => {
      expect(row.thetaOffset).toBeCloseTo(config.dh[index].thetaOffset, 10);
      expect(row.d).toBeCloseTo(config.dh[index].d, 10);
      expect(row.a).toBeCloseTo(config.dh[index].a, 10);
      expect(row.alpha).toBeCloseTo(config.dh[index].alpha, 10);
    });
    expect(compareWithReference(extracted, config.dh).verdict).toBe('identical');
    expect(checkTableAgainstFrames(extracted, referenceStudentFrames).passed).toBe(true);
  });

  it('accepts a parallel-axis origin slide with opposite d offsets', () => {
    const alternative = cloneDH(config.dh);
    alternative[1].d = 0.05;
    alternative[2].d = -0.05;
    const result = functionalEquivalence(alternative, config.dh, {
      limits: config.limits,
      sampleCount: 200,
      seed: 812,
    });

    expect(result.passed).toBe(true);
    expect(result.firstDivergentJoint).toBeNull();
    expect(compareWithReference(alternative, config.dh, result).verdict).toBe('equivalent-alternative');
  });

  it('rejects a changed link length and identifies the first divergent joint axis', () => {
    const wrong = cloneDH(config.dh);
    wrong[1].a += 0.05;
    const result = functionalEquivalence(wrong, config.dh, {
      limits: config.limits,
      sampleCount: 50,
      seed: 37,
    });

    expect(result.passed).toBe(false);
    expect(result.firstDivergentJoint).toBe(3);
    expect(compareWithReference(wrong, config.dh, result).verdict).toBe('different');
  });

  it('checks assigned axis direction and reports DH2 when an x-axis misses the previous z-axis', () => {
    const axes = reference.jointAxes.map((axis) => axis.direction);
    expect(checkJointAxisAssignments(axes, reference).passed).toBe(true);
    const wrongAxes = axes.map((axis) => [...axis] as [number, number, number]);
    wrongAxes[1] = [0, 0, 1];
    expect(checkJointAxisAssignments(wrongAxes, reference).violations.some((item) =>
      item.id === 'joint-axis-direction' && item.joint === 2)).toBe(true);

    const wrongFrames = referenceStudentFrames.map((frame) => ({
      x: [...frame.x] as [number, number, number],
      z: [...frame.z] as [number, number, number],
      o: [...frame.o] as [number, number, number],
    }));
    wrongFrames[1].o = [wrongFrames[1].o[0] + 0.02, wrongFrames[1].o[1] + 0.03, wrongFrames[1].o[2]];
    expect(checkFrameRules(wrongFrames, reference).violations.some((item) => item.id === 'dh2')).toBe(true);
  });

  it('checks table angle differences modulo 2π and reports altered alpha', () => {
    const equivalentAngles = solutionDH.map((row) => ({ ...row }));
    equivalentAngles[0].thetaOffset += 2 * Math.PI;
    expect(checkTableAgainstFrames(equivalentAngles, referenceStudentFrames).passed).toBe(true);

    const wrong = cloneDH(config.dh);
    wrong[3].alpha *= -1;
    const result = functionalEquivalence(wrong, config.dh, { limits: config.limits, sampleCount: 20 });
    expect(result.passed).toBe(false);
    expect(result.firstDivergentJoint).toBe(5);
  });

  it('advances the exercise stages and verifies a functionally correct solution', () => {
    const session = new ExerciseSession(config.dh, config.limits);
    expect(session.stage).toBe(1);
    expect(session.checkAxes(reference.jointAxes.map((axis) => axis.direction)).passed).toBe(true);
    expect(session.stage).toBe(2);
    expect(session.checkFrames(referenceStudentFrames).passed).toBe(true);
    expect(session.stage).toBe(3);
    expect(session.checkTable(config.dh, referenceStudentFrames).passed).toBe(true);
    expect(session.stage).toBe(4);
    expect(session.verify({ frames: referenceStudentFrames, dh: config.dh }).passed).toBe(true);
    expect(session.attempts).toBe(4);
  });

  it('keeps progressive hints scoped to their level and only exposes full frames after reveal', () => {
    const session = new ExerciseSession(config.dh, config.limits);
    const level1 = session.nextHint();
    expect(level1).toEqual({ level: 1, textId: 'dh-rule-reminder' });

    session.checkFrames(referenceStudentFrames.map((frame, index) => index === 1
      ? { ...frame, o: [frame.o[0] + 0.02, frame.o[1] + 0.03, frame.o[2]] }
      : frame));
    const level2 = session.nextHint();
    expect(level2.level).toBe(2);
    if (level2.level === 2) expect(level2).toHaveProperty('wrongFrames');
    const level3 = session.nextHint();
    expect(level3.level).toBe(3);
    if (level3.level === 3) {
      expect(level3).toHaveProperty('expectedAxis');
      expect(level3).not.toHaveProperty('referenceFrame');
    }
    const level4 = session.nextHint();
    expect(level4.level).toBe(4);
    if (level4.level === 4) {
      expect(level4).toHaveProperty('referenceFrame');
      expect(level4.referenceFrame).toEqual(reference.frames[level4.frame]);
    }
    expect(session.revealedSolution()).toBeNull();
    session.reveal();
    expect(session.revealedSolution()?.frames).toHaveLength(6);
    expect(session.hintsUsed).toBe(4);
  });

  it('keeps the DH spoilers hidden only during the active unrevealed exercise', () => {
    const controller = new ModeController('basic');
    const spoiler = FEATURES.find((rule) => rule.id === 'tab:dhParameters');
    const unrelated = FEATURES.find((rule) => rule.id === 'tab:ikGuide');
    if (!spoiler || !unrelated) throw new Error('Expected mode feature rules are missing.');

    controller.startExercise('dh-frame-assignment');
    expect(controller.isVisible(spoiler)).toBe(false);
    expect(controller.isVisible(unrelated)).toBe(true);
    controller.reveal();
    expect(controller.isVisible(spoiler)).toBe(true);
    controller.finishExercise();
    expect(controller.isVisible(spoiler)).toBe(true);
  });
});
