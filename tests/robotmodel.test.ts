import { describe, it, expect } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { RobotModel } from '../src/visualization/RobotModel';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { mulberry32 } from '../src/math/LinearAlgebra';
import * as THREE from 'three';

describe('3D model is consistent with DH forward kinematics', () => {
  const cfg = createDefaultConfig();
  const model = new RobotModel(cfg, { labels: false });
  it('every DH frame group in the scene graph equals the FK frame', () => {
    const rand = mulberry32(11);
    let maxErr = 0;
    for (let k = 0; k < 30; k++) {
      const q = cfg.limits.map((l) => l.min + rand() * (l.max - l.min));
      model.setJointAngles(q);
      const fk = forwardKinematics(cfg.dh, q);
      for (let i = 0; i <= 6; i++) {
        const e = model.frameMatrix(i).elements; // column-major
        for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) maxErr = Math.max(maxErr, Math.abs(e[c * 4 + r] - fk.frames[i][r][c]));
      }
    }
    console.info(`[3D model vs FK] max matrix element deviation = ${maxErr.toExponential(2)}`);
    expect(maxErr).toBeLessThan(1e-6);
  });
  it('keeps the J2 upper-arm endpoint joined to the J3 pivot across joint limits', () => {
    const config = createDefaultConfig();
    const geometryModel = new RobotModel(config, { labels: false });
    const endCap = geometryModel.root.getObjectByName('a link end cap 2');
    const link = geometryModel.root.getObjectByName('a link 2');
    expect(endCap).toBeInstanceOf(THREE.Mesh);
    expect(link).not.toBeNull();
    const samples = [
      config.limits.map((limit) => limit.min),
      config.homeAngles,
      config.limits.map((limit) => limit.max),
      [0, -1.2, 1.1, 0.7, -0.8, 1.4],
    ];
    for (const q of samples) {
      geometryModel.setJointAngles(q);
      geometryModel.root.updateMatrixWorld(true);
      const end = endCap!.getWorldPosition(new THREE.Vector3());
      const j3 = new THREE.Vector3().setFromMatrixPosition(geometryModel.frameMatrix(2));
      expect(end.distanceTo(j3)).toBeLessThan(1e-8);
    }
  });
  it('rebuild after editing DH keeps model and FK in agreement', () => {
    const c2 = createDefaultConfig();
    c2.dh[1].a = 0.6; c2.dh[3].d = 0.3; c2.dh[0].alpha = Math.PI / 2 * 0.9;
    model.rebuild(c2);
    const q = [0.5, -0.3, 0.7, 0.2, -0.4, 0.9];
    model.setJointAngles(q);
    const fk = forwardKinematics(c2.dh, q);
    const e = model.frameMatrix(6).elements;
    for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) expect(Math.abs(e[c * 4 + r] - fk.frames[6][r][c])).toBeLessThan(1e-6);
  });
  it('default gripper contact geometry is documented relative to Frame 6', () => {
    const config = createDefaultConfig();
    const contactModel = new RobotModel(config, { labels: false });
    contactModel.setJointAngles(new Array(6).fill(0));
    contactModel.setGripperOpening(0);
    contactModel.root.updateMatrixWorld(true);
    const frame6Inverse = contactModel.frameMatrix(6).invert();
    const localPosition = (object: THREE.Object3D) => object.getWorldPosition(new THREE.Vector3()).applyMatrix4(frame6Inverse);
    const markerPosition = localPosition(contactModel.root.getObjectByName('visual TCP marker')!);
    expect(markerPosition.x).toBeCloseTo(0);
    expect(markerPosition.y).toBeCloseTo(0);
    expect(markerPosition.z).toBeCloseTo(0);

    const fingers: THREE.Mesh[] = [];
    const pads: THREE.Mesh[] = [];
    contactModel.root.traverse((object) => {
      if (object.name === 'gripper finger') fingers.push(object as THREE.Mesh);
      if (object.name === 'rubber finger pad') pads.push(object as THREE.Mesh);
    });
    expect(fingers).toHaveLength(2);
    expect(pads).toHaveLength(2);
    for (const finger of fingers) {
      const center = localPosition(finger);
      expect(center.z - (finger.geometry as THREE.BoxGeometry).parameters.depth / 2).toBeCloseTo(-0.0615);
    }
    for (const [index, pad] of pads.entries()) {
      const side = index === 0 ? -1 : 1;
      const center = localPosition(pad);
      const halfThickness = (pad.geometry as THREE.BoxGeometry).parameters.height / 2;
      expect(center.z).toBeCloseTo(-0.62 * 0.0615); // pad centre 0.5 + 0.12 of the 61.5 mm finger behind the tips
      expect(center.y).toBeCloseTo(side * 0.003);
      expect(center.y - side * halfThickness).toBeCloseTo(0);
    }

    contactModel.setGripperOpening(100);
    contactModel.root.updateMatrixWorld(true);
    const openFrameInverse = contactModel.frameMatrix(6).invert();
    for (const [index, pad] of pads.entries()) {
      const side = index === 0 ? -1 : 1;
      const center = pad.getWorldPosition(new THREE.Vector3()).applyMatrix4(openFrameInverse);
      const halfThickness = (pad.geometry as THREE.BoxGeometry).parameters.height / 2;
      expect(center.z).toBeCloseTo(-0.62 * 0.0615); // pad centre 0.5 + 0.12 of the 61.5 mm finger behind the tips
      expect(center.y - side * halfThickness).toBeCloseTo(side * config.visual.gripperFingerMaxTravel);
    }
  });

  it('keeps the gripper attached before the final DH a6 and alpha6 transforms', () => {
    for (const [field, value] of [['a', 0.02], ['alpha', 0.2]] as const) {
      const config = createDefaultConfig();
      config.dh[5][field] = value;
      const contactModel = new RobotModel(config, { labels: false });
      contactModel.setJointAngles(new Array(6).fill(0));
      contactModel.root.updateMatrixWorld(true);
      const marker = contactModel.root.getObjectByName('visual TCP marker')!;
      const markerPosition = marker.getWorldPosition(new THREE.Vector3());
      const frame6Position = new THREE.Vector3().setFromMatrixPosition(contactModel.frameMatrix(6));
      if (field === 'a') expect(markerPosition.distanceTo(frame6Position)).toBeCloseTo(value);
      else expect(markerPosition.distanceTo(frame6Position)).toBeCloseTo(0);
      const markerElements = marker.matrixWorld.elements;
      const frameElements = contactModel.frameMatrix(6).elements;
      expect(markerElements.some((element, index) => Math.abs(element - frameElements[index]) > 1e-6)).toBe(true);
    }
  });
  it('gripper opening moves the visual fingers without changing the TCP frame', () => {
    model.setJointAngles(cfg.homeAngles);
    model.setGripperOpening(0);
    const closedY = model.root.getObjectByName('gripper finger')!.position.y;
    const before = model.frameMatrix(6).elements;
    model.setGripperOpening(100);
    const openY = model.root.getObjectByName('gripper finger')!.position.y;
    const after = model.frameMatrix(6).elements;
    expect(Math.abs(openY - closedY)).toBeCloseTo(cfg.visual.gripperFingerMaxTravel);
    expect(after).toEqual(before);
  });
});
