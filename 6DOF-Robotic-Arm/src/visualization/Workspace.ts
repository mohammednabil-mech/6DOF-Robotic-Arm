import * as THREE from 'three';
import { sliceWorkspace, WorkspaceSlicePlane } from '../kinematics/WorkspaceSlice';
import { WorkspaceSamples } from '../kinematics/WorkspaceSampler';
import { VISUAL_SETTINGS } from './VisualSettings';

/** Point-cloud view of the sampled (approximate) reachable workspace, coloured by height. */
export class WorkspaceView {
  readonly root = new THREE.Group();
  readonly slice = new THREE.Group();
  readonly points = new THREE.Points(
    new THREE.BufferGeometry(),
    new THREE.PointsMaterial({ size: 0.012, vertexColors: true, transparent: true, opacity: 0.55, depthWrite: false }),
  );
  private sliceSettings: { plane: WorkspaceSlicePlane; offset: number; thickness: number } | null = null;

  constructor() {
    this.points.visible = false;
    this.points.frustumCulled = false;
    this.slice.visible = false;
    this.root.add(this.points, this.slice);
  }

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
    if (!ws) this.clearSlice();
    else if (this.sliceSettings) this.buildSlice(ws, this.sliceSettings);
  }

  setSlice(ws: WorkspaceSamples | null, plane: WorkspaceSlicePlane, offset: number, thickness: number): void {
    this.sliceSettings = { plane, offset, thickness };
    if (ws) this.buildSlice(ws, this.sliceSettings);
    else this.clearSlice();
  }
  setVisible(v: boolean): void { this.points.visible = v; }
  setSliceVisible(v: boolean): void { this.slice.visible = v; }

  private buildSlice(ws: WorkspaceSamples, settings: { plane: WorkspaceSlicePlane; offset: number; thickness: number }): void {
    this.clearSlice();
    const { min, max } = ws.bounds;
    const x0 = min[0], x1 = Math.max(max[0], x0 + ws.voxelSize);
    const y0 = min[1], y1 = Math.max(max[1], y0 + ws.voxelSize);
    const z0 = min[2], z1 = Math.max(max[2], z0 + ws.voxelSize);
    const vertices = settings.plane === 'XY'
      ? [[x0, y0, settings.offset], [x1, y0, settings.offset], [x1, y1, settings.offset], [x0, y1, settings.offset]]
      : settings.plane === 'XZ'
        ? [[x0, settings.offset, z0], [x1, settings.offset, z0], [x1, settings.offset, z1], [x0, settings.offset, z1]]
        : [[settings.offset, y0, z0], [settings.offset, y1, z0], [settings.offset, y1, z1], [settings.offset, y0, z1]];
    const planeGeometry = new THREE.BufferGeometry();
    planeGeometry.setAttribute('position', new THREE.Float32BufferAttribute(vertices.flat(), 3));
    planeGeometry.setIndex([0, 1, 2, 0, 2, 3]);
    planeGeometry.computeVertexNormals();
    const planeMaterial = new THREE.MeshBasicMaterial({
      color: VISUAL_SETTINGS.workspaceSlicePointColor,
      transparent: true,
      opacity: VISUAL_SETTINGS.workspaceSliceOpacity,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const planeMesh = new THREE.Mesh(planeGeometry, planeMaterial);
    planeMesh.renderOrder = 8;
    this.slice.add(planeMesh);

    const points = sliceWorkspace(ws, settings.plane, settings.offset, settings.thickness);
    const pointGeometry = new THREE.BufferGeometry();
    pointGeometry.setAttribute('position', new THREE.Float32BufferAttribute(points.flat(), 3));
    const pointMaterial = new THREE.PointsMaterial({
      color: VISUAL_SETTINGS.workspaceSlicePointColor,
      size: VISUAL_SETTINGS.workspaceSlicePointSize,
      sizeAttenuation: true,
      depthWrite: false,
    });
    const highlight = new THREE.Points(pointGeometry, pointMaterial);
    highlight.frustumCulled = false;
    highlight.renderOrder = 9;
    this.slice.add(highlight);
  }

  private clearSlice(): void {
    this.slice.traverse((object) => {
      const renderable = object as THREE.Mesh;
      if (renderable.geometry) renderable.geometry.dispose();
      const material = renderable.material as THREE.Material | THREE.Material[] | undefined;
      if (material) (Array.isArray(material) ? material : [material]).forEach((item) => item.dispose());
    });
    this.slice.clear();
  }
}
