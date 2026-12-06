import { describe, it, expect } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { RobotModel } from '../src/visualization/RobotModel';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { mulberry32 } from '../src/math/LinearAlgebra';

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
