import * as THREE from 'three';
import { WorkspaceSamples } from '../kinematics/WorkspaceSampler';

/** Point-cloud view of the sampled (approximate) reachable workspace, coloured by height. */
export class WorkspaceView {
  readonly points = new THREE.Points(
    new THREE.BufferGeometry(),
    new THREE.PointsMaterial({ size: 0.012, vertexColors: true, transparent: true, opacity: 0.55, depthWrite: false }),
  );
  constructor() { this.points.visible = false; this.points.frustumCulled = false; }

  setSamples(ws: WorkspaceSamples | null): void {
    this.points.geometry.dispose();
    const g = new THREE.BufferGeometry();
    if (ws) {
      g.setAttribute('position', new THREE.BufferAttribute(ws.points, 3));
      const zmin = ws.bounds.min[2], zr = Math.max(1e-6, ws.bounds.max[2] - zmin);
      const col = new Float32Array(ws.count * 3);
      const c = new THREE.Color();
      for (let i = 0; i < ws.count; i++) {
        const t = (ws.points[3 * i + 2] - zmin) / zr;
        c.setHSL(0.62 - 0.55 * t, 0.85, 0.5);
        col[3 * i] = c.r; col[3 * i + 1] = c.g; col[3 * i + 2] = c.b;
      }
      g.setAttribute('color', new THREE.BufferAttribute(col, 3));
    }
    this.points.geometry = g;
  }
  setVisible(v: boolean): void { this.points.visible = v; }
}
