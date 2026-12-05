import * as THREE from 'three';
import { RobotConfig } from '../core/RobotConfig';
import { CoordinateFrames } from './CoordinateFrames';

/**
 * Procedural 3D robot built DIRECTLY from the DH table, so the visual geometry can never disagree
 * with the kinematics. Per joint i (parent = frame i−1):
 *
 *   rot_i  (Rz θ_i)  →  dNode (Tz d_i)  →  aNode (Tx a_i)  →  frame_i (Rx α_i)
 *
 * which composes to A_i = Rz(θ)·Tz(d)·Tx(a)·Rx(α). Link/joint meshes are children of these nodes.
 * To use an imported CAD model later, replace the meshes added in `build()` and attach them to
 * `frames[i]` (the exposed DH frame groups) — no kinematic code needs to change.
 */
export class RobotModel {
  readonly root = new THREE.Group();
  /** frames[0] = base frame (root) … frames[6] = tool frame. */
  readonly frames: THREE.Object3D[] = [];
  private rotNodes: THREE.Object3D[] = [];
  private gripperFingers: THREE.Mesh[] = [];
  private config: RobotConfig;
  private frameViz: CoordinateFrames;

  constructor(config: RobotConfig, options: { labels?: boolean } = {}) {
    this.config = config;
    this.root.name = 'robot';
    this.frameViz = new CoordinateFrames(config.visual.frameAxisLength, options.labels ?? true);
    this.build();
  }

  rebuild(config: RobotConfig): void {
    this.config = config;
    this.clear();
    this.build();
  }

  /** Sets joint variables q (rad); θ_i = q_i + offset_i. */
  setJointAngles(q: readonly number[]): void {
    this.rotNodes.forEach((n, i) => { n.rotation.z = q[i] + this.config.dh[i].thetaOffset; });
  }

  setFramesVisible(v: boolean): void { this.frameViz.setVisible(v); }

  /** Sets the two-finger gripper opening; 0 is closed and 100 is fully open. */
  setGripperOpening(openPercent: number): void {
    const opening = Math.max(0, Math.min(100, openPercent)) / 100;
    const fingerOffset = 0.012 + opening * 0.043;
    this.gripperFingers.forEach((finger, i) => {
      finger.position.y = (i === 0 ? -1 : 1) * fingerOffset;
    });
  }

  /** World matrix of DH frame i relative to the robot root (call after setJointAngles). */
  frameMatrix(i: number): THREE.Matrix4 {
    this.root.updateMatrixWorld(true);
    return this.frames[i].matrixWorld.clone();
  }

  dispose(): void { this.clear(); }

  // ------------------------------------------------------------------------
  private clear(): void {
    this.frameViz.clear();
    this.root.traverse((o) => {
      const m = o as THREE.Mesh;
      if (m.geometry) m.geometry.dispose();
      const mat = m.material as THREE.Material | THREE.Material[] | undefined;
      if (mat) (Array.isArray(mat) ? mat : [mat]).forEach((x) => x.dispose());
    });
    this.root.clear();
    this.frames.length = 0;
    this.rotNodes = [];
    this.gripperFingers = [];
  }

  private std(color: string, metalness = 0.35, roughness = 0.45): THREE.MeshStandardMaterial {
    return new THREE.MeshStandardMaterial({ color, metalness, roughness });
  }

  private cylZ(r: number, z0: number, z1: number, mat: THREE.Material): THREE.Mesh {
    const lo = Math.min(z0, z1), hi = Math.max(z0, z1);
    const g = new THREE.CylinderGeometry(r, r, hi - lo, 32);
    g.rotateX(Math.PI / 2);
    const m = new THREE.Mesh(g, mat);
    m.position.z = (lo + hi) / 2;
    m.castShadow = m.receiveShadow = true;
    return m;
  }

  private cylX(r: number, x0: number, x1: number, mat: THREE.Material): THREE.Mesh {
    const lo = Math.min(x0, x1), hi = Math.max(x0, x1);
    const g = new THREE.CylinderGeometry(r, r, hi - lo, 32);
    g.rotateZ(-Math.PI / 2);
    const m = new THREE.Mesh(g, mat);
    m.position.x = (lo + hi) / 2;
    m.castShadow = m.receiveShadow = true;
    return m;
  }

  private box(x: number, y: number, z: number, mat: THREE.Material): THREE.Mesh {
    const m = new THREE.Mesh(new THREE.BoxGeometry(x, y, z), mat);
    m.castShadow = m.receiveShadow = true;
    return m;
  }

  private build(): void {
    const v = this.config.visual;
    const n = this.config.dh.length;
    const linkMat = this.std(v.linkColor, 0.25, 0.45);
    const bodyMat = this.std(v.jointBodyColor, 0.5, 0.4);
    const baseMat = this.std(v.baseColor, 0.4, 0.55);

    // static base plate (ground at z = 0)
    this.root.add(this.cylZ(v.baseRadius, 0, v.baseHeight, baseMat));
    this.frames.push(this.root);

    let parent: THREE.Object3D = this.root;
    this.config.dh.forEach((row, i) => {
      const rot = new THREE.Group();
      rot.name = `rot${i + 1}`;
      parent.add(rot);
      this.rotNodes.push(rot);

      // joint body (axis = local z = z_{i-1}) with coloured end caps
      const jr = v.jointRadius[i], jl = v.jointLength[i];
      const z0 = i === 0 ? 0 : -jl / 2, z1 = i === 0 ? jl : jl / 2;
      rot.add(this.cylZ(jr, z0, z1, bodyMat));
      const cap = this.std(v.jointColors[i], 0.2, 0.35);
      rot.add(this.cylZ(jr * 1.04, z1 - 0.012, z1, cap));
      if (i !== 0) rot.add(this.cylZ(jr * 1.04, z0, z0 + 0.012, cap));

      const dNode = new THREE.Group();
      dNode.position.z = row.d;
      rot.add(dNode);
      const lr = v.linkRadius[i];
      const isLast = i === n - 1;
      const dEnd = isLast ? Math.max(0, row.d - 0.07) : row.d;
      if (Math.abs(dEnd) > 1e-6) rot.add(this.cylZ(lr, 0, dEnd, linkMat));

      const aNode = new THREE.Group();
      aNode.position.x = row.a;
      dNode.add(aNode);
      if (Math.abs(row.a) > 1e-6) dNode.add(this.cylX(lr, 0, row.a, linkMat));

      const frame = new THREE.Group();
      frame.name = `frame${i + 1}`;
      frame.rotation.x = row.alpha;
      aNode.add(frame);
      this.frames.push(frame);
      parent = frame;

      if (isLast) this.addGripper(dNode, bodyMat, cap);
    });

    this.frameViz.attach(this.frames);
    this.setJointAngles(new Array(n).fill(0));
  }

  /** Simple two-finger gripper; its fingertip plane is the TCP (origin of the tool frame). */
  private addGripper(dNode: THREE.Object3D, mat: THREE.Material, accent: THREE.Material): void {
    const palm = this.box(0.03, 0.1, 0.02, mat);
    palm.position.z = -0.06;
    dNode.add(palm);
    for (const s of [-1, 1]) {
      const f = this.box(0.02, 0.012, 0.05, accent);
      f.position.set(0, s * 0.04, -0.025);
      dNode.add(f);
      this.gripperFingers.push(f);
    }
    const tcp = new THREE.Mesh(new THREE.SphereGeometry(0.01, 16, 12), new THREE.MeshBasicMaterial({ color: '#22d3ee' }));
    dNode.add(tcp);
  }
}
