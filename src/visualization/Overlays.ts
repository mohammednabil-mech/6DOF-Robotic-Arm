import * as THREE from 'three';
import { Vec3, RPY, poseToMatrix } from '../kinematics/Transformation';
import { makeAxes } from './CoordinateFrames';
import { toThreeMatrix } from './convert';
import { VISUAL_SETTINGS } from './VisualSettings';

export type TargetState = 'idle' | 'ok' | 'fail';

/** IK target marker: sphere + axes at the requested pose. Colour = last IK outcome. */
export class TargetMarker {
  readonly group = new THREE.Group();
  readonly projection = new THREE.Group();
  private sphere: THREE.Mesh;
  private mat = new THREE.MeshStandardMaterial({
    color: '#f59e0b', roughness: VISUAL_SETTINGS.targetMaterialRoughness, metalness: VISUAL_SETTINGS.targetMaterialMetalness,
  });
  private ringMat = new THREE.MeshBasicMaterial({
    color: '#f59e0b', side: THREE.DoubleSide, transparent: true, opacity: VISUAL_SETTINGS.targetProjectionOpacity, depthWrite: false,
  });
  private dotMat = new THREE.MeshBasicMaterial({
    color: '#f59e0b', side: THREE.DoubleSide, transparent: true, opacity: VISUAL_SETTINGS.targetProjectionOpacity, depthWrite: false,
  });
  private lineMat = new THREE.LineDashedMaterial({
    color: '#f59e0b', dashSize: VISUAL_SETTINGS.targetProjectionDashSize, gapSize: VISUAL_SETTINGS.targetProjectionGapSize,
    transparent: true, opacity: VISUAL_SETTINGS.targetProjectionLineOpacity, depthTest: false,
  });
  private position: Vec3 = [0, 0, 0];
  private tcp: Vec3 = [0, 0, 0];
  private projectionRing: THREE.Mesh;
  private projectionDot: THREE.Mesh;
  private tcpLine = new THREE.Line(new THREE.BufferGeometry(), this.lineMat);

  constructor(radius: number = VISUAL_SETTINGS.targetFallbackRadius, axisLength: number = VISUAL_SETTINGS.targetFallbackAxisLength) {
    this.sphere = new THREE.Mesh(
      new THREE.SphereGeometry(1, VISUAL_SETTINGS.targetSphereWidthSegments, VISUAL_SETTINGS.targetSphereHeightSegments),
      this.mat,
    );
    this.sphere.scale.setScalar(radius);
    this.sphere.castShadow = true;
    this.sphere.receiveShadow = true;
    this.sphere.renderOrder = 15;
    this.projectionRing = new THREE.Mesh(
      new THREE.RingGeometry(VISUAL_SETTINGS.targetProjectionRingInnerRatio, 1, VISUAL_SETTINGS.targetProjectionSegments),
      this.ringMat,
    );
    this.projectionDot = new THREE.Mesh(
      new THREE.CircleGeometry(1, VISUAL_SETTINGS.targetProjectionSegments),
      this.dotMat,
    );
    this.projection.add(this.projectionRing, this.projectionDot, this.tcpLine);
    this.group.add(this.sphere, makeAxes(axisLength * VISUAL_SETTINGS.targetAxisScale));
    this.group.matrixAutoUpdate = false;
    this.setRadius(radius);
  }
  get pickObject(): THREE.Object3D { return this.sphere; }
  setPose(p: Vec3, rpy: RPY): void {
    this.position = [...p];
    this.group.matrix.copy(toThreeMatrix(poseToMatrix(p, rpy)));
    this.group.matrixWorldNeedsUpdate = true;
    this.updateProjection();
  }
  setTcpPosition(p: Vec3): void { this.tcp = [...p]; this.updateProjection(); }
  setRadius(radius: number): void {
    this.sphere.scale.setScalar(radius);
    this.projectionRing.scale.setScalar(radius);
    this.projectionDot.scale.setScalar(radius * VISUAL_SETTINGS.targetProjectionDotRatio);
    this.projectionRing.position.set(this.position[0], this.position[1], VISUAL_SETTINGS.targetProjectionOffset);
    this.projectionDot.position.copy(this.projectionRing.position);
  }
  setState(s: TargetState): void {
    const color = s === 'ok' ? '#22c55e' : s === 'fail' ? '#ef4444' : '#f59e0b';
    this.mat.color.set(color);
    this.dotMat.color.set(color);
    this.lineMat.color.set(color);
  }
  setWorkspaceMembership(inside: boolean | null): void {
    this.ringMat.color.set(inside ? '#22c55e' : '#f59e0b');
  }
  setVisible(v: boolean): void { this.group.visible = v; this.projection.visible = v; }

  private updateProjection(): void {
    this.projectionRing.position.set(this.position[0], this.position[1], VISUAL_SETTINGS.targetProjectionOffset);
    this.projectionDot.position.copy(this.projectionRing.position);
    this.tcpLine.geometry.dispose();
    this.tcpLine.geometry = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(this.position[0], this.position[1], this.position[2]),
      new THREE.Vector3(this.tcp[0], this.tcp[1], this.tcp[2]),
    ]);
    this.tcpLine.computeLineDistances();
  }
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
