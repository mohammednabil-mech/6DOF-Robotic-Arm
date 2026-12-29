/**
 * Phase 3 — consistency between the mathematical model and the other subsystems that use it:
 * rendering (Three.js), collision geometry, grasp/attachment transforms and trajectory execution.
 */
import { describe, expect, it } from 'vitest';
import * as THREE from 'three';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { Simulation } from '../src/core/Simulation';
import { forwardKinematics } from '../src/kinematics/ForwardKinematics';
import { poseToMatrix, rpyToRotation } from '../src/kinematics/Transformation';
import { RobotModel } from '../src/visualization/RobotModel';
import { EnvironmentModel } from '../src/visualization/Environment';
import { robotBodies } from '../src/collision/RobotGeometry';
import { attachTransform, heldObjectPose } from '../src/manipulation/Grasp';
import { planMove } from '../src/trajectory/MotionProfile';
import { TimedJointPath } from '../src/trajectory/TimedJointPath';
import { lcg, maxAbs, mm, pos } from './phase3Reference';

const config = createDefaultConfig();
const rand = lcg(1618);
const randomQ = () => config.limits.map((l) => l.min + rand() * (l.max - l.min));
const worldOf = (o: THREE.Object3D) => o.getWorldPosition(new THREE.Vector3()).toArray();

describe('Phase 3 · math ↔ rendering', () => {
  it('the scene z-up group is a proper rotation mapping robot (x, y, z) to Three.js (x, z, −y)', () => {
    // Scene.ts: zUp.rotation.x = −π/2 (the only robot↔view conversion in the renderer).
    const zUp = new THREE.Group();
    zUp.rotation.x = -Math.PI / 2;
    zUp.updateMatrixWorld(true);
    expect(zUp.matrixWorld.determinant()).toBeCloseTo(1, 15);
    const mapped = new THREE.Vector3(0.1, 0.2, 0.3).applyMatrix4(zUp.matrixWorld).toArray();
    [0.1, 0.3, -0.2].forEach((v, i) => expect(mapped[i]).toBeCloseTo(v, 15));
  });

  it('rendered TCP marker = FK TCP for random q, both in the robot frame and through the z-up view transform', () => {
    const model = new RobotModel(config, { labels: false });
    const zUp = new THREE.Group();
    zUp.rotation.x = -Math.PI / 2;
    zUp.add(model.root);
    const marker = model.root.getObjectByName('visual TCP marker')!;
    let worst = 0;
    for (let k = 0; k < 50; k++) {
      const q = randomQ();
      model.setJointAngles(q);
      zUp.updateMatrixWorld(true);
      const p = forwardKinematics(config.dh, q).position;
      const viewed = worldOf(marker);
      worst = Math.max(worst, Math.abs(viewed[0] - p[0]), Math.abs(viewed[1] - p[2]), Math.abs(viewed[2] + p[1]));
    }
    expect(worst).toBeLessThan(1e-12);
  });

  it('work-object box meshes use the same RPY rotation as the math layer (Euler "ZYX" = Rz·Ry·Rx)', () => {
    const object = { id: 'b', shape: 'box' as const, size: [0.06, 0.04, 0.02] as [number, number, number], position: [0.4, 0.1, 0.05] as [number, number, number], color: '#fff', orientation: { roll: 0.3, pitch: -0.2, yaw: 1.1 } };
    const env = new EnvironmentModel(config, [object]);
    env.syncWorkObjects([object], null, null);
    const mesh = env.root.getObjectByName('work object b')!;
    const R = new THREE.Matrix4().makeRotationFromQuaternion(mesh.quaternion).elements; // column-major
    const expected = rpyToRotation(object.orientation);
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) expect(R[c * 4 + r]).toBeCloseTo(expected[r][c], 14);
    env.dispose();
  });
});

describe('Phase 3 · math ↔ collision geometry ↔ rendering', () => {
  it('link bodies lie on the DH axes: d-links along z_{i−1} from o_{i−1}, a-links ending at o_i', () => {
    for (let k = 0; k < 50; k++) {
      const q = randomQ();
      const fk = forwardKinematics(config.dh, q);
      for (const body of robotBodies(config, q)) {
        const m = /^J(\d) (d|a)-link$/.exec(body.component);
        if (!m || body.shape.kind !== 'frustum') continue;
        const i = Number(m[1]) - 1;
        const o = pos(fk.frames[i]), z = [fk.frames[i][0][2], fk.frames[i][1][2], fk.frames[i][2][2]];
        if (m[2] === 'd') {
          for (const p of [body.shape.a, body.shape.b]) {
            const rel = p.map((v, r) => v - o[r]);
            const along = rel.reduce((s, v, r) => s + v * z[r], 0);
            expect(Math.hypot(...rel.map((v, r) => v - along * z[r]))).toBeLessThan(1e-14);
          }
        } else {
          expect(Math.hypot(...body.shape.b.map((v, r) => v - pos(fk.frames[i + 1])[r]))).toBeLessThan(1e-14);
        }
      }
    }
  });

  it('gripper palm, fingers and pads in the collision model coincide with the rendered meshes at any opening', () => {
    const model = new RobotModel(config, { labels: false });
    let worst = 0;
    for (let k = 0; k < 20; k++) {
      const q = randomQ(), opening = rand() * 100;
      model.setJointAngles(q);
      model.setGripperOpening(opening);
      model.root.updateMatrixWorld(true);
      const bodies = robotBodies(config, q, opening);
      const centre = (name: string) => { const s = bodies.find((b) => b.component === name)!.shape; return (s as { center: number[] }).center; };
      const fingers: THREE.Object3D[] = [], pads: THREE.Object3D[] = [];
      model.root.traverse((o) => { if (o.name === 'gripper finger') fingers.push(o); if (o.name === 'rubber finger pad') pads.push(o); });
      const nearest = (p: number[], meshes: THREE.Object3D[]) => Math.min(...meshes.map((m) => Math.hypot(...worldOf(m).map((v, r) => v - p[r]))));
      worst = Math.max(worst,
        Math.hypot(...worldOf(model.root.getObjectByName('gripper palm')!).map((v, r) => v - centre('gripper palm')[r])),
        nearest(centre('gripper left finger'), fingers), nearest(centre('gripper right finger'), fingers),
        nearest(centre('gripper left pad'), pads), nearest(centre('gripper right pad'), pads));
    }
    expect(worst).toBeLessThan(1e-12);
  });
});

describe('Phase 3 · attachment and execution', () => {
  it('attach/detach transforms: T_obj = T_tcp·(T_tcp⁻¹·T_obj) exactly, and the relative pose is invariant under motion', () => {
    for (let k = 0; k < 50; k++) {
      const Ttcp = forwardKinematics(config.dh, randomQ()).endEffector;
      const Tobj = poseToMatrix([rand(), rand(), rand()], { roll: rand(), pitch: rand() - 0.5, yaw: rand() * 3 });
      const rel = attachTransform(Ttcp, Tobj);
      expect(maxAbs(heldObjectPose(Ttcp, rel), Tobj)).toBeLessThan(1e-14);
      const moved = forwardKinematics(config.dh, randomQ()).endEffector;
      const held = heldObjectPose(moved, rel);
      // ^tcp T_obj recovered from the moved poses equals the captured one.
      expect(maxAbs(attachTransform(moved, held), rel)).toBeLessThan(1e-13);
    }
  });

  it('the payload collision body follows the held-object pose T_tcp·^tcpT_obj', () => {
    const q = randomQ();
    const Ttcp = forwardKinematics(config.dh, q).endEffector;
    const objectInTcp = poseToMatrix([0.01, -0.02, 0.03], { roll: 0.1, pitch: 0.2, yaw: 0.3 });
    const body = robotBodies(config, q, 50, { objectId: 'c', objectInTcp, shape: 'box', size: [0.06, 0.06, 0.06] }).find((b) => b.kind === 'payload')!;
    const T = mm(Ttcp, objectInTcp);
    const shape = body.shape as { center: number[]; axes: number[][] };
    expect(Math.hypot(...shape.center.map((v, r) => v - T[r][3]))).toBeLessThan(1e-14);
    shape.axes.forEach((axis, c) => axis.forEach((v, r) => expect(v).toBeCloseTo(T[r][c], 14)));
  });

  it('scripted execution passes through every planned knot exactly (the executed path is the validated one)', () => {
    const sim = new Simulation();
    sim.setMotionMode('instant');
    const q0 = sim.q.slice();
    const knots = [q0, q0.map((v, i) => v + (i === 0 ? 0.2 : 0)), q0.map((v, i) => v + (i === 0 ? 0.2 : i === 4 ? -0.1 : 0))];
    const times = [0];
    const profiles = knots.slice(1).map((q, i) => planMove(knots[i], q, config.dynamics, 1));
    profiles.forEach((p) => times.push(times[times.length - 1] + p.duration));
    const visited: number[][] = [];
    sim.on('joints', (q) => visited.push([...q]));
    const motion = sim.startScriptedMotion(new TimedJointPath(times, knots, profiles), 'knots');
    sim.tick(1 / 60);
    expect(motion.state).toBe('completed');
    for (const knot of knots.slice(1)) expect(visited.some((q) => q.every((v, i) => v === knot[i]))).toBe(true);
    expect(sim.q).toEqual(knots[2]);
  });
});
