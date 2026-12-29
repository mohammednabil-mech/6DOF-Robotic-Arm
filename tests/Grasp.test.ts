import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { MANIPULATION_OBJECT_PRESETS } from '../src/core/ManipulationObject';
import {
  DEFAULT_GRASP_SETTINGS, analyzeGrasp, attachTransform, boxWidthAlong, checkRelease, gripperGeometry, heldObjectPose,
} from '../src/manipulation/Grasp';
import { robotBodies } from '../src/collision/RobotGeometry';
import { shapeDistance } from '../src/collision/Gjk';
import { ConvexShape } from '../src/collision/ConvexShapes';
import { solveIK } from '../src/kinematics/InverseKinematics';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { Mat4, poseToMatrix, position, rotationToRPY } from '../src/kinematics/Transformation';

const config = createDefaultConfig();
/** A smaller gripper (80 mm jaw, 70 mm length: palm face 49.8 mm behind the tips) that cannot take the catalog objects. */
const smallGripper = (() => {
  const c = createDefaultConfig();
  c.visual.gripperFingerMaxTravel = 0.04;
  c.visual.gripperCollisionLength = 0.07;
  c.visual.gripperFingerLength = 0.05;
  return c;
})();
/** Palm face depth for the default gripper: 0.74096 · 83 mm − (0.45 · 83 mm · 0.13387) / 2 ≈ 59.0 mm. */
const PALM_FACE = 0.083 * 0.74096 - (0.083 * 0.45 * 0.13387) / 2;
/** Deepest admissible pinch: palm face − 5 mm vertical clearance (objects taller than 60 mm). */
const PINCH = PALM_FACE - 0.005;
const preset = (id: string) => {
  const p = MANIPULATION_OBJECT_PRESETS.find((entry) => entry.id === id)!;
  return { id: p.id, shape: p.shape, size: [...p.size] as [number, number, number], position: [...p.position] as [number, number, number] };
};
const rot3 = (T: Mat4) => T.map((row) => row.slice(0, 3));

describe('gripper geometry from the rendered model', () => {
  it('derives opening, finger, pad and palm dimensions from configuration', () => {
    const g = gripperGeometry(config);
    expect(g.maxGapM).toBeCloseTo(0.105, 12);
    expect(g.fingerLengthM).toBeCloseTo(0.0615, 12);
    expect(g.fingerWidthM).toBeCloseTo(0.012, 12);
    expect(g.padDepthM.near).toBeCloseTo(0.56 * 0.0615, 12);
    expect(g.padDepthM.far).toBeCloseTo(0.68 * 0.0615, 12);
    expect(g.palmFaceDepthM).toBeCloseTo(PALM_FACE, 12);
    expect(g.palmFaceDepthM).toBeCloseTo(0.059, 5);
    expect(g.palmFaceDepthM).toBeGreaterThan(0.05 + 0.005 + 0.0039); // 100 mm sphere: equator + clearance + 4 mm finger overlap
    expect(gripperGeometry(smallGripper).palmFaceDepthM).toBeCloseTo(0.07 * 0.74096 - (0.07 * 0.45 * 0.13387) / 2, 12);
    g.gripperInTcp.forEach((row, i) => row.forEach((v, j) => expect(v).toBeCloseTo(i === j ? 1 : 0, 12)));
  });
});

describe('catalog objects vs the 100 mm / 105 mm capacity', () => {
  it('accepts the 60 mm cube across either face pair with the deepest admissible pinch', () => {
    const analysis = analyzeGrasp(preset('cube-1'), config);
    expect(analysis.feasible).toBe(true);
    expect(analysis.candidates).toHaveLength(4);
    const c = analysis.candidates[0];
    expect(c.widthM).toBeCloseTo(0.06, 12);
    expect(c.preOpenGapM).toBeCloseTo(0.065, 12);
    expect(c.preOpenPercent).toBeCloseTo(100 * 0.065 / 0.105, 9);
    expect(c.contactPercent).toBeCloseTo(100 * 0.06 / 0.105, 9);
    // 60 mm tall: the fingertips stop 5 mm above the table, which coincides with the palm limit here.
    expect(c.pinchDepthM).toBeCloseTo(Math.min(0.055, PINCH), 9);
    expect(c.contact).toMatchObject({ kind: 'face', padEngagement: 1 });
    expect(c.contact.widthM).toBeCloseTo(0.012, 12);
    expect(c.contact.heightM).toBeCloseTo(Math.min(0.055, PINCH), 9);
    // Antipodal: opposite, collinear normals through the object centre.
    const [n0, n1] = c.contact.normals;
    expect(n0.map((v, i) => v + n1[i]).every((v) => Math.abs(v) < 1e-12)).toBe(true);
    // Top-down: tool z points down, TCP (fingertip plane) about 55 mm below the 60 mm top.
    expect(c.graspTcp[2][2]).toBeCloseTo(-1, 12);
    expect(position(c.graspTcp)[2]).toBeCloseTo(0.06 - Math.min(0.055, PINCH), 9);
    expect(position(c.preGraspTcp)[2]).toBeCloseTo(0.06 + DEFAULT_GRASP_SETTINGS.approachHeightM, 9);
  });

  it('accepts the 80 mm cylinder with 2.5 mm approach clearance per side and line contacts covering the pads', () => {
    const analysis = analyzeGrasp(preset('cylinder-1'), config);
    expect(analysis.feasible).toBe(true);
    expect(analysis.candidates).toHaveLength(12);
    const c = analysis.candidates[0];
    expect(c.widthM).toBeCloseTo(0.08, 12);
    expect(c.preOpenGapM).toBeCloseTo(0.085, 12);
    expect(c.pinchDepthM).toBeCloseTo(PINCH, 9);
    expect(c.contact).toMatchObject({ kind: 'line', padEngagement: 1 });
    // Fingertips stay well above the table: 80 mm − pinch.
    expect(position(c.graspTcp)[2]).toBeCloseTo(0.08 - PINCH, 9);
    // Without lateral clearance the jaw would touch the cylinder while descending: rejected as settings.
    const noClearance = analyzeGrasp(preset('cylinder-1'), config, { ...DEFAULT_GRASP_SETTINGS, lateralClearanceM: 0 });
    expect(noClearance.issues.map((i) => i.code)).toEqual(['invalid_settings']);
  });

  it('accepts the 100 mm sphere with antipodal equator contacts about 4 mm above the fingertips', () => {
    const analysis = analyzeGrasp(preset('sphere-1'), config);
    expect(analysis.feasible).toBe(true);
    const c = analysis.candidates[0];
    expect(c.widthM).toBeCloseTo(0.1, 12);
    expect(c.preOpenGapM).toBeCloseTo(0.105, 12);
    expect(c.preOpenPercent).toBeCloseTo(100, 9);
    expect(c.contact.kind).toBe('point');
    // Contacts on the equator (sphere centre height), horizontal and opposite.
    c.contact.centres.forEach((p) => expect(p[2]).toBeCloseTo(0.05, 12));
    expect(c.contact.normals[0][2]).toBe(0);
    const tipBelowEquator = c.pinchDepthM - 0.05;
    expect(tipBelowEquator).toBeCloseTo(PINCH - 0.05, 9);
    expect(tipBelowEquator).toBeGreaterThan(0.0039);
    // Point contact on the rigid finger face near the tip; the rubber pad strip is higher up.
    expect(c.contact.padEngagement).toBe(0);
  });

  it('rejects both objects with a smaller 80 mm gripper (width, and the sphere equator out of reach)', () => {
    const cylinder = analyzeGrasp(preset('cylinder-1'), smallGripper);
    expect(cylinder.issues.map((i) => i.code)).toEqual(['width_exceeds_opening']);
    const sphere = analyzeGrasp(preset('sphere-1'), smallGripper);
    expect(sphere.issues.map((i) => i.code).sort()).toEqual(['no_equatorial_contact', 'width_exceeds_opening']);
    const reach = gripperGeometry(smallGripper).palmFaceDepthM - 0.005;
    expect(Math.sin(sphere.details.sphereNormalInclinationRad!)).toBeCloseTo((0.05 - reach) / 0.05, 9);
  });

  it('accepts a 70 mm sphere (equator 35 mm down) and a 70 mm cylinder', () => {
    const sphere = { ...preset('sphere-1'), size: [0.07, 0.07, 0.07] as [number, number, number], position: [0.45, 0, 0.035] as [number, number, number] };
    const s = analyzeGrasp(sphere, config);
    expect(s.feasible).toBe(true);
    expect(s.candidates[0].contact.kind).toBe('point');
    expect(s.candidates[0].contact.centres[0][2]).toBeCloseTo(0.035, 12);
    const cylinder = { ...preset('cylinder-1'), size: [0.07, 0.07, 0.08] as [number, number, number] };
    expect(analyzeGrasp(cylinder, config).feasible).toBe(true);
  });
});

describe('orientation and alignment', () => {
  it('aligns the closing direction with the box faces for any yaw and rejects tilted objects', () => {
    const cube = { ...preset('cube-1'), orientation: { roll: 0, pitch: 0, yaw: Math.PI / 6 } };
    const analysis = analyzeGrasp(cube, config);
    expect(analysis.candidates.map((c) => c.closingYaw)).toEqual([0, 1, 2, 3].map((k) => Math.PI / 6 + (k * Math.PI) / 2));
    // A misaligned closing direction would see the projected width, up to 60·√2 = 84.9 mm.
    expect(boxWidthAlong(0.06, 0.06, Math.PI / 4)).toBeCloseTo(0.06 * Math.SQRT2, 12);
    const tilted = { ...preset('cube-1'), orientation: { roll: 0.1, pitch: 0, yaw: 0 } };
    expect(analyzeGrasp(tilted, config).issues[0].code).toBe('not_upright');
  });

  it('picks the narrow side of a rectangular box only', () => {
    const box = { ...preset('cube-1'), size: [0.05, 0.12, 0.06] as [number, number, number] };
    const analysis = analyzeGrasp(box, config);
    expect(analysis.candidates.map((c) => c.widthM)).toEqual([0.05, 0.05]);
    expect(analysis.candidates.map((c) => c.closingYaw)).toEqual([0, Math.PI]);
  });

  it('rejects an object too short for fingertip clearance', () => {
    const flat = { ...preset('cube-1'), size: [0.06, 0.06, 0.004] as [number, number, number], position: [0.55, 0.25, 0.002] as [number, number, number] };
    expect(analyzeGrasp(flat, config).issues[0].code).toBe('object_too_short');
  });
});

describe('grasp geometry agrees with the collision engine at an IK solution', () => {
  it('touches at the contact opening, clears by 2.5 mm per side when pre-opened, and keeps palm and fingertip clearances', () => {
    const cube = preset('cube-1');
    const candidate = analyzeGrasp(cube, config).candidates[0];
    const target = { position: position(candidate.graspTcp), rpy: rotationToRPY(rot3(candidate.graspTcp)) };
    const ik = solveIK(config.dh, config.limits, target, config.homeAngles, { mode: 'pose' });
    expect(ik.status).toBe('converged');
    const q = ik.best!.q;
    const objectShape: ConvexShape = { kind: 'box', center: cube.position, axes: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], half: [0.03, 0.03, 0.03] };
    const distanceTo = (percent: number, component: string) =>
      shapeDistance(robotBodies(config, q, percent).find((b) => b.component === component)!.shape, objectShape).distance;
    // IK reproduces the pose to its 0.1 mm tolerance, so compare at that resolution.
    expect(Math.abs(distanceTo(candidate.contactPercent, 'gripper left finger'))).toBeLessThan(1e-4);
    expect(Math.abs(distanceTo(candidate.contactPercent, 'gripper right finger'))).toBeLessThan(1e-4);
    expect(distanceTo(candidate.preOpenPercent, 'gripper left finger')).toBeCloseTo(0.0025, 3);
    expect(distanceTo(candidate.preOpenPercent, 'gripper palm')).toBeCloseTo(0.005, 3);
    const table: ConvexShape = { kind: 'box', center: [0.55, 0.25, -0.02], axes: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], half: [0.5, 0.5, 0.02] };
    const finger = robotBodies(config, q, candidate.contactPercent).find((b) => b.component === 'gripper left finger')!;
    expect(shapeDistance(finger.shape, table).distance).toBeCloseTo(0.06 - candidate.pinchDepthM, 3);
  });
});

describe('attachment and release transforms', () => {
  it('keeps the object fixed in the TCP frame and recovers it exactly at the grasp pose', () => {
    const tcp = poseToMatrix([0.55, 0.25, 0.0248], { roll: Math.PI, pitch: 0, yaw: 0.3 });
    const object = poseToMatrix([0.55, 0.25, 0.03], { roll: 0, pitch: 0, yaw: 0 });
    const inTcp = attachTransform(tcp, object);
    heldObjectPose(tcp, inTcp).forEach((row, i) => row.forEach((v, j) => expect(v).toBeCloseTo(object[i][j], 12)));
    const moved = poseToMatrix([0.4, -0.2, 0.2], { roll: Math.PI, pitch: 0, yaw: -0.5 });
    const carried = heldObjectPose(moved, inTcp);
    expect(position(carried)[2]).toBeCloseTo(0.2 + 0.0052, 12);
    expect(carried[2][2]).toBeCloseTo(1, 12); // still upright under a top-down tool
  });

  it('accepts a supported upright release and rejects tilt, float, penetration and overhang', () => {
    const cube = { shape: 'box' as const, size: [0.06, 0.06, 0.06] as [number, number, number] };
    const table = { name: 'table top', z: 0, bounds: [-0.3, 1.0, -1.0, 1.0] as [number, number, number, number] };
    const ok = checkRelease(cube, poseToMatrix([0.4, 0, 0.03], { roll: 0, pitch: 0, yaw: 0.4 }), table, 1e-4, 1e-3);
    expect(ok.ok).toBe(true);
    expect(checkRelease(cube, poseToMatrix([0.4, 0, 0.03], { roll: 0.05, pitch: 0, yaw: 0 }), table, 1e-4, 1e-3).ok).toBe(false);
    expect(checkRelease(cube, poseToMatrix([0.4, 0, 0.032], { roll: 0, pitch: 0, yaw: 0 }), table, 1e-4, 1e-3).message).toMatch(/above table top/);
    expect(checkRelease(cube, poseToMatrix([0.4, 0, 0.029], { roll: 0, pitch: 0, yaw: 0 }), table, 1e-4, 1e-3).message).toMatch(/into table top/);
    expect(checkRelease(cube, poseToMatrix([0.99, 0, 0.03], { roll: 0, pitch: 0, yaw: 0 }), table, 1e-4, 1e-3).footprintInside).toBe(false);
  });
});

describe('IK frame used by the planner', () => {
  it('the grasp TCP pose round-trips through FK', () => {
    const candidate = analyzeGrasp(preset('cube-1'), config).candidates[1];
    const ik = solveIK(config.dh, config.limits, { position: position(candidate.graspTcp), rpy: rotationToRPY(rot3(candidate.graspTcp)) }, config.homeAngles, { mode: 'pose' });
    const fk = forwardKinematics(config.dh, ik.best!.q).endEffector;
    expect(Math.hypot(...position(fk).map((v, i) => v - position(candidate.graspTcp)[i]))).toBeLessThan(1e-4);
  });
});
