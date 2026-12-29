import { describe, expect, it } from 'vitest';
import { ManipulationController } from '../src/core/ManipulationController';
import { Simulation } from '../src/core/Simulation';
import {
  applyObjectToTcpTransform,
  captureObjectToTcpTransform,
} from '../src/core/ManipulationObject';
import { invertRigid, mul4, poseToMatrix, position } from '../src/kinematics/Transformation';
import { getObstacles } from '../src/core/Collision';

describe('full-transform object attachment', () => {
  it('captures and reapplies the complete relative transform through translation and rotation', () => {
    const tcpAtGrasp = poseToMatrix([0.4, -0.2, 0.7], { roll: 0.2, pitch: -0.3, yaw: 0.5 });
    const objectAtGrasp = poseToMatrix([0.43, -0.16, 0.61], { roll: -0.1, pitch: 0.4, yaw: -0.2 });
    const relative = captureObjectToTcpTransform(objectAtGrasp, tcpAtGrasp);
    const closeMatrix = (actual: number[][], expected: number[][]) => actual.forEach((row, i) => row.forEach((value, j) => expect(value).toBeCloseTo(expected[i][j], 12)));
    closeMatrix(mul4(tcpAtGrasp, relative), objectAtGrasp);

    const movedTcp = poseToMatrix([-0.1, 0.8, 1.1], { roll: -0.5, pitch: 0.1, yaw: 1.2 });
    const expected = mul4(movedTcp, relative);
    closeMatrix(applyObjectToTcpTransform(movedTcp, relative), expected);
    expect(position(expected)).not.toEqual(position(objectAtGrasp));
    expect(expected[0][0]).not.toBeCloseTo(objectAtGrasp[0][0], 4);
    closeMatrix(mul4(tcpAtGrasp, relative), mul4(tcpAtGrasp, mul4(invertRigid(tcpAtGrasp), objectAtGrasp)));
  });

  it('cancels before grasp without changing the selected object pose or state', () => {
    const sim = new Simulation();
    const controller = new ManipulationController(sim);
    const internal = controller as unknown as { running: boolean; selectedObjectId: string | null };
    const obj = controller.getObject('cube-1')!;
    const pose = [...obj.position];
    internal.selectedObjectId = obj.id;
    internal.running = true;
    controller.cancel();
    expect(obj.position).toEqual(pose);
    expect(obj.grasped).toBe(false);
    expect(obj.graspTransform).toBeNull();
    expect(controller.getAttachedObjectId()).toBeNull();
    expect(controller.getPhase()).toBe('idle');
  });

  // Phase 2C: cancellation no longer teleports a held object back to its committed pose (that hid the
  // interrupted state). The object stays in the gripper, the run ends in 'failed', and recover() or the
  // explicit "Reset objects" action moves it. Reset still restores home poses and keeps objects independent.
  it('keeps a held object in the gripper on cancellation; reset restores home poses independently', () => {
    const sim = new Simulation();
    const controller = new ManipulationController(sim);
    const internal = controller as unknown as { running: boolean; attachedObjectId: string; selectedObjectId: string };
    const held = controller.getObject('cube-1')!;
    const other = controller.getObject('cylinder-1')!;
    const otherHome = [...other.position];
    held.committedPose = poseToMatrix([...held.position], held.orientation);
    held.graspTransform = poseToMatrix([0, 0, 0], { roll: 0, pitch: 0, yaw: 0 });
    held.grasped = true;
    held.position = [0.2, 0.3, 0.4];
    internal.attachedObjectId = held.id;
    internal.selectedObjectId = held.id;
    internal.running = true;

    controller.cancel();
    expect(controller.getAttachedObjectId()).toBe(held.id);
    expect(held.grasped).toBe(true);
    expect(held.position).toEqual([0.2, 0.3, 0.4]);
    expect(controller.getPhase()).toBe('failed');
    expect(controller.isRunningState()).toBe(false);
    expect(other.position).toEqual(otherHome);

    controller.resetObjects();
    expect(controller.getAttachedObjectId()).toBeNull();
    expect(controller.isRunningState()).toBe(false);
    expect(held.position).toEqual(held.homePosition);
    expect(held.graspTransform).toBeNull();
    expect(other.position).toEqual(otherHome);
  });

  it('leaves the held identity unchanged when selection attempts to switch objects', () => {
    const sim = new Simulation();
    const controller = new ManipulationController(sim);
    const internal = controller as unknown as { attachedObjectId: string | null };
    const held = controller.getObject('cube-1')!;
    internal.attachedObjectId = held.id;
    held.grasped = true;
    controller.selectObject('cylinder-1');
    expect(controller.getAttachedObjectId()).toBe(held.id);
    expect(controller.getSelectedObjectId()).not.toBe('cylinder-1');
    expect(controller.getObject('cylinder-1')!.grasped).toBe(false);
  });

  it('uses the attached world position in collision obstacles and restores the static obstacle on release', () => {
    const sim = new Simulation();
    const controller = sim.manipulation;
    const obj = controller.getObject('cube-1')!;
    const base = getObstacles(sim.config, controller.getObjects());
    const baseCube = base.find((obstacle) => obstacle.name === `work object ${obj.id}`)!;
    obj.grasped = true;
    obj.graspTransform = poseToMatrix([0.1, 0, 0], { roll: 0, pitch: 0, yaw: 0 });
    const internal = controller as unknown as { attachedObjectId: string | null };
    internal.attachedObjectId = obj.id;
    const attached = controller.getAttachedObjectPosition(sim.fk.position)!;
    const during = getObstacles(sim.config, controller.getObjects(), obj.id, attached);
    const attachedCube = during.find((obstacle) => obstacle.name === `work object ${obj.id}`)!;
    expect(attachedCube).not.toEqual(baseCube);
    internal.attachedObjectId = null;
    obj.grasped = false;
    obj.graspTransform = null;
    const released = getObstacles(sim.config, controller.getObjects());
    expect(released.find((obstacle) => obstacle.name === `work object ${obj.id}`)).toEqual(baseCube);
  });
});
