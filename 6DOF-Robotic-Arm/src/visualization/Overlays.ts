import * as THREE from 'three';
import { Vec3, RPY, poseToMatrix } from '../kinematics/Transformation';
import { makeAxes } from './CoordinateFrames';
import { toThreeMatrix } from './convert';

export type TargetState = 'idle' | 'ok' | 'fail';

/** IK target marker: sphere + axes at the requested pose. Colour = last IK outcome. */
export class TargetMarker {
  readonly group = new THREE.Group();
  private mat = new THREE.MeshBasicMaterial({ color: '#f59e0b', transparent: true, opacity: 0.85, depthTest: false });
  constructor() {
    const s = new THREE.Mesh(new THREE.SphereGeometry(0.025, 20, 14), this.mat);
    s.renderOrder = 15;
    this.group.add(s, makeAxes(0.1));
    this.group.matrixAutoUpdate = false;
  }
  setPose(p: Vec3, rpy: RPY): void {
    this.group.matrix.copy(toThreeMatrix(poseToMatrix(p, rpy)));
    this.group.matrixWorldNeedsUpdate = true;
  }
  setState(s: TargetState): void { this.mat.color.set(s === 'ok' ? '#22c55e' : s === 'fail' ? '#ef4444' : '#f59e0b'); }
  setVisible(v: boolean): void { this.group.visible = v; }
}

/** Polyline of the planned end-effector path. */
export class PathLine {
  readonly line = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#06b6d4', depthTest: false, transparent: true }));
  constructor() { this.line.renderOrder = 14; this.line.frustumCulled = false; }
  setPoints(pts: Vec3[]): void {
    this.line.geometry.dispose();
    this.line.geometry = new THREE.BufferGeometry().setFromPoints(pts.map((p) => new THREE.Vector3(p[0], p[1], p[2])));
  }
  setVisible(v: boolean): void { this.line.visible = v; }
}
