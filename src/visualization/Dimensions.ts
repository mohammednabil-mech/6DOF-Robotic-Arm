import * as THREE from 'three';
import { RobotConfig, tableCenter } from '../core/RobotConfig';
import { Units } from '../core/Units';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { maxReach } from '../kinematics/InverseKinematics';
import { WorkspaceSamples } from '../kinematics/WorkspaceSampler';
import { workspaceExtents } from '../kinematics/WorkspaceSlice';
import { Vec3, add3, column, position, scale3 } from '../kinematics/Transformation';
import { makeLabelSprite } from './CoordinateFrames';
import { VISUAL_SETTINGS } from './VisualSettings';

/** Formats an SI length in the selected display unit (millimetres by default). */
export function formatLength(metres: number, units?: Units): string {
  const value = units ? units.toDisplay(metres) : metres * 1000;
  const decimals = units ? units.decimals : 0;
  const label = units ? units.label : 'mm';
  return `${value.toFixed(decimals)} ${label}`;
}

export class DimensionOverlay {
  readonly root = new THREE.Group();
  readonly workspace = new THREE.Group();
  private tableDimensions = new THREE.Group();
  private robotDimensions = new THREE.Group();
  private tcpDimension = new THREE.Group();
  private config: RobotConfig;
  private tableVisible = false;
  private robotVisible = false;
  private workspaceBoxVisible = false;
  private workspaceDimsVisible = false;

  constructor(config: RobotConfig, private units: Units = new Units()) {
    this.config = config;
    this.workspace.name = 'workspace dimensions';
    this.root.add(this.tableDimensions, this.robotDimensions, this.workspace);
    this.rebuild(config);
  }

  rebuild(config: RobotConfig): void {
    this.config = config;
    this.clearGroup(this.tableDimensions);
    this.clearGroup(this.robotDimensions);
    this.clearGroup(this.tcpDimension);
    this.buildTableDimensions();
    this.buildRobotDimensions();
    this.robotDimensions.add(this.tcpDimension);
    this.setTableVisible(this.tableVisible);
    this.setRobotVisible(this.robotVisible);
  }

  setTableVisible(visible: boolean): void {
    this.tableVisible = visible;
    this.tableDimensions.visible = visible;
  }

  setRobotVisible(visible: boolean): void {
    this.robotVisible = visible;
    this.robotDimensions.visible = visible;
  }

  setWorkspaceSamples(ws: WorkspaceSamples | null): void {
    this.clearGroup(this.workspace);
    if (!ws) return;
    const { min, max, extent } = workspaceExtents(ws);
    const corners: Vec3[] = [
      [min[0], min[1], min[2]], [max[0], min[1], min[2]],
      [max[0], max[1], min[2]], [min[0], max[1], min[2]],
      [min[0], min[1], max[2]], [max[0], min[1], max[2]],
      [max[0], max[1], max[2]], [min[0], max[1], max[2]],
    ];
    const edges = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7],
    ];
    const positions = edges.flatMap(([a, b]) => [...corners[a], ...corners[b]]);
    const boxGeometry = new THREE.BufferGeometry();
    boxGeometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    const box = new THREE.LineSegments(boxGeometry, new THREE.LineBasicMaterial({
      color: VISUAL_SETTINGS.workspaceBoxColor,
      transparent: true,
      opacity: 0.85,
      depthTest: false,
    }));
    this.workspace.add(box);

    const offset = this.config.visual.frameAxisLength * VISUAL_SETTINGS.tableDimensionOffsetScale;
    this.addDimension(this.workspace, [min[0], min[1] - offset, min[2] - offset],
      [max[0], min[1] - offset, min[2] - offset], `X sampled extent ${formatLength(extent[0], this.units)}`);
    this.addDimension(this.workspace, [min[0] - offset, min[1], min[2] - offset],
      [min[0] - offset, max[1], min[2] - offset], `Y sampled extent ${formatLength(extent[1], this.units)}`);
    this.addDimension(this.workspace, [min[0] - offset, min[1] - offset, min[2]],
      [min[0] - offset, min[1] - offset, max[2]], `Z sampled extent ${formatLength(extent[2], this.units)}`);
    const label = makeLabelSprite(
      'Sampled extent — approximation (lower bound of true extent)',
      this.config.visual.frameAxisLength * VISUAL_SETTINGS.dimensionLabelScale,
      { canvasWidth: VISUAL_SETTINGS.dimensionCanvasWidth * 2 },
    );
    if (label) {
      label.position.set((min[0] + max[0]) / 2, (min[1] + max[1]) / 2, max[2] + offset);
      this.workspace.add(label);
    }
    this.setWorkspaceBoxVisible(this.workspaceBoxVisible);
    this.setWorkspaceDimsVisible(this.workspaceDimsVisible);
  }

  setWorkspaceBoxVisible(visible: boolean): void {
    this.workspaceBoxVisible = visible;
    if (this.workspace.children[0]) this.workspace.children[0].visible = visible;
  }

  setWorkspaceDimsVisible(visible: boolean): void {
    this.workspaceDimsVisible = visible;
    this.workspace.children.slice(1).forEach((child) => { child.visible = visible; });
  }

  updateTcpHeight(q: readonly number[]): void {
    this.clearGroup(this.tcpDimension);
    const tcp = forwardKinematics(this.config.dh, q).position;
    const foot: Vec3 = [tcp[0], tcp[1], 0];
    this.addDimension(this.tcpDimension, foot, tcp, `TCP height ${formatLength(tcp[2], this.units)}`,
      VISUAL_SETTINGS.robotDimensionLabelScale, this.robotLabelOffset('tcpHeight'));
  }

  dispose(): void {
    this.clearGroup(this.tableDimensions);
    this.clearGroup(this.robotDimensions);
    this.clearGroup(this.workspace);
    this.root.clear();
  }

  private clearGroup(group: THREE.Group): void {
    group.traverse((object) => {
      const renderable = object as THREE.Mesh;
      if (renderable.geometry) renderable.geometry.dispose();
      const material = renderable.material as THREE.Material | THREE.Material[] | undefined;
      if (material) (Array.isArray(material) ? material : [material]).forEach((item) => {
        (item as THREE.Material & { map?: THREE.Texture }).map?.dispose();
        item.dispose();
      });
    });
    group.clear();
  }

  private addDimension(
    group: THREE.Group,
    start: Vec3,
    end: Vec3,
    label: string,
    labelScale = 1,
    labelOffset: Vec3 = [0, 0, 0],
  ): void {
    const dx = end[0] - start[0], dy = end[1] - start[1], dz = end[2] - start[2];
    const length = Math.hypot(dx, dy, dz) || 1;
    let tick: Vec3 = Math.abs(dz / length) > 0.9 ? [1, 0, 0] : [0, 0, 1];
    const tickLength = this.config.visual.frameAxisLength * VISUAL_SETTINGS.dimensionTickScale;
    tick = scale3(tick, tickLength);
    const points = [
      ...start, ...end,
      start[0] - tick[0], start[1] - tick[1], start[2] - tick[2],
      start[0] + tick[0], start[1] + tick[1], start[2] + tick[2],
      end[0] - tick[0], end[1] - tick[1], end[2] - tick[2],
      end[0] + tick[0], end[1] + tick[1], end[2] + tick[2],
    ];
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(points, 3));
    group.add(new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ color: '#0891b2', depthTest: false })));
    const sprite = makeLabelSprite(
      label,
      this.config.visual.frameAxisLength * VISUAL_SETTINGS.dimensionLabelScale * labelScale,
      { canvasWidth: VISUAL_SETTINGS.dimensionCanvasWidth },
    );
    if (sprite) {
      sprite.position.set(
        (start[0] + end[0]) / 2 + tick[0] * 2,
        (start[1] + end[1]) / 2 + tick[1] * 2,
        (start[2] + end[2]) / 2 + tick[2] * 2,
      );
      sprite.position.add(new THREE.Vector3(...labelOffset));
      group.add(sprite);
    }
  }

  private robotLabelOffset(name: keyof typeof VISUAL_SETTINGS.robotDimensionLabelOffsets): Vec3 {
    const [x, y, z] = VISUAL_SETTINGS.robotDimensionLabelOffsets[name];
    const scale = this.config.visual.frameAxisLength * VISUAL_SETTINGS.robotDimensionCalloutScale;
    return [x * scale, y * scale, z * scale];
  }

  private buildTableDimensions(): void {
    const { table, mount } = this.config.environment;
    const [cx, cy] = tableCenter(table, mount);
    const x0 = cx - table.depth / 2, x1 = cx + table.depth / 2;
    const y0 = cy - table.width / 2, y1 = cy + table.width / 2;
    const offset = this.config.visual.frameAxisLength * VISUAL_SETTINGS.tableDimensionOffsetScale;
    this.addDimension(this.tableDimensions, [x0, y0 - offset, 0], [x1, y0 - offset, 0], `Depth ${formatLength(table.depth, this.units)}`);
    this.addDimension(this.tableDimensions, [x0 - offset, y0, 0], [x0 - offset, y1, 0], `Width ${formatLength(table.width, this.units)}`);
    this.addDimension(this.tableDimensions, [x0 - offset, y0 - offset, -table.height], [x0 - offset, y0 - offset, 0], `Height ${formatLength(table.height, this.units)}`);
    this.addDimension(this.tableDimensions, [x1 + offset, y1 + offset, -table.topThickness], [x1 + offset, y1 + offset, 0],
      `Top thickness ${formatLength(table.topThickness, this.units)}`);
  }

  private buildRobotDimensions(): void {
    const { dh } = this.config;
    const fk = forwardKinematics(dh, dh.map(() => 0));
    const endpoint = (i: number): Vec3 => add3(position(fk.frames[i]), scale3(column(fk.frames[i], 2), dh[i].d));
    const offset = this.config.visual.frameAxisLength * VISUAL_SETTINGS.robotDimensionOffsetScale;
    const { table, mount } = this.config.environment;
    const [cx, cy] = tableCenter(table, mount);
    const backEdge = cx - table.depth / 2;
    const leftEdge = cy + table.width / 2;
    const rightEdge = cy - table.width / 2;
    const mountY = cy - offset;
    this.addDimension(this.robotDimensions, [backEdge, mountY, offset], [0, mountY, offset],
      `From back edge ${formatLength(mount.backInset, this.units)}`, VISUAL_SETTINGS.robotDimensionLabelScale,
      this.robotLabelOffset('backEdge'));
    this.addDimension(this.robotDimensions, [offset, 0, offset], [offset, leftEdge, offset],
      `From left edge ${formatLength(leftEdge, this.units)}`, VISUAL_SETTINGS.robotDimensionLabelScale,
      this.robotLabelOffset('leftEdge'));
    this.addDimension(this.robotDimensions, [-offset, 0, offset], [-offset, rightEdge, offset],
      `From right edge ${formatLength(-rightEdge, this.units)}`, VISUAL_SETTINGS.robotDimensionLabelScale,
      this.robotLabelOffset('rightEdge'));
    this.addDimension(this.robotDimensions, [0, 0, 0], endpoint(0),
      `Shoulder height d1 ${formatLength(dh[0].d, this.units)}`, VISUAL_SETTINGS.robotDimensionLabelScale,
      this.robotLabelOffset('shoulderHeight'));
    this.addDimension(this.robotDimensions, endpoint(0), position(fk.frames[1]),
      `Shoulder offset a1 ${formatLength(dh[0].a, this.units)}`, VISUAL_SETTINGS.robotDimensionLabelScale,
      this.robotLabelOffset('shoulderOffset'));
    this.addDimension(this.robotDimensions, endpoint(1), position(fk.frames[2]),
      `Upper arm a2 ${formatLength(dh[1].a, this.units)}`, VISUAL_SETTINGS.robotDimensionLabelScale,
      this.robotLabelOffset('upperArm'));
    this.addDimension(this.robotDimensions, position(fk.frames[3]), endpoint(3),
      `Forearm d4 ${formatLength(dh[3].d, this.units)}`, VISUAL_SETTINGS.robotDimensionLabelScale,
      this.robotLabelOffset('forearm'));
    this.addDimension(this.robotDimensions, position(fk.frames[5]), endpoint(5),
      `Tool d6 ${formatLength(dh[5].d, this.units)}`, VISUAL_SETTINGS.robotDimensionLabelScale,
      this.robotLabelOffset('tool'));
    const reach = maxReach(dh);
    this.addDimension(this.robotDimensions, [0, -offset, 0], [reach, -offset, 0],
      `Reach bound ${formatLength(reach, this.units)}`, VISUAL_SETTINGS.robotDimensionLabelScale,
      this.robotLabelOffset('reach'));
  }
}
