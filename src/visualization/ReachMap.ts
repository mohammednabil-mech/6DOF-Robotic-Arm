import * as THREE from 'three';
import { RobotConfig, tableCenter } from '../core/RobotConfig';
import { TableReachMapResult } from '../kinematics/TableReachMap';
import { VISUAL_SETTINGS } from './VisualSettings';

/** Instanced green/red cell overlay for the sampled tabletop IK reach map. */
export class ReachMapView {
  readonly root = new THREE.Group();
  private mesh: THREE.InstancedMesh | null = null;
  private visible = false;

  setVisible(visible: boolean): void {
    this.visible = visible;
    this.root.visible = visible;
  }

  setResult(result: TableReachMapResult | null, config: RobotConfig): void {
    this.clear();
    if (!result || result.cells.length === 0) return;

    const { table, mount } = config.environment;
    const [cx, cy] = tableCenter(table, mount);
    const xMin = cx - table.depth / 2, xMax = cx + table.depth / 2;
    const yMin = cy - table.width / 2, yMax = cy + table.width / 2;
    const xCenters = [...new Set(result.cells.map((cell) => cell.x))].sort((a, b) => a - b);
    const yCenters = [...new Set(result.cells.map((cell) => cell.y))].sort((a, b) => a - b);
    const intervals = (centers: number[], low: number, high: number): Map<number, [number, number]> => {
      return new Map(centers.map((center, i) => [
        center,
        [
          i === 0 ? low : (centers[i - 1] + center) / 2,
          i === centers.length - 1 ? high : (center + centers[i + 1]) / 2,
        ],
      ]));
    };
    const xIntervals = intervals(xCenters, xMin, xMax);
    const yIntervals = intervals(yCenters, yMin, yMax);
    const geometry = new THREE.BoxGeometry(1, 1, 1);
    const material = new THREE.MeshBasicMaterial({
      color: 0xffffff,
      transparent: true,
      opacity: VISUAL_SETTINGS.reachMapOpacity,
      depthWrite: false,
    });
    const mesh = new THREE.InstancedMesh(geometry, material, result.cells.length);
    const transform = new THREE.Matrix4();
    const position = new THREE.Vector3();
    const scale = new THREE.Vector3();
    const color = new THREE.Color();
    const gap = VISUAL_SETTINGS.reachMapCellGapRatio;

    result.cells.forEach((cell, index) => {
      const [x0, x1] = xIntervals.get(cell.x)!;
      const [y0, y1] = yIntervals.get(cell.y)!;
      position.set(cell.x, cell.y, VISUAL_SETTINGS.reachMapHeight);
      scale.set((x1 - x0) * (1 - gap), (y1 - y0) * (1 - gap), VISUAL_SETTINGS.reachMapHeight);
      transform.compose(position, new THREE.Quaternion(), scale);
      mesh.setMatrixAt(index, transform);
      color.set(cell.solved ? VISUAL_SETTINGS.reachMapSolvedColor : VISUAL_SETTINGS.reachMapUnsolvedColor);
      mesh.setColorAt(index, color);
    });

    mesh.instanceMatrix.needsUpdate = true;
    if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
    mesh.renderOrder = 3;
    mesh.computeBoundingSphere();
    this.mesh = mesh;
    this.root.add(mesh);
    this.root.visible = this.visible;
  }

  dispose(): void { this.clear(); this.root.clear(); }

  private clear(): void {
    if (!this.mesh) return;
    this.mesh.geometry.dispose();
    const material = this.mesh.material;
    (Array.isArray(material) ? material : [material]).forEach((item) => item.dispose());
    this.root.remove(this.mesh);
    this.mesh = null;
  }
}
