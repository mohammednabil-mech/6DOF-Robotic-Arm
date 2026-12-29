import * as THREE from 'three';
import { RobotConfig, WorkObject, tableCenter } from '../core/RobotConfig';
import { Vec3 } from '../kinematics/Transformation';
import { ENVIRONMENT_SETTINGS } from '../core/EnvironmentSettings';
import { VISUAL_SETTINGS } from './VisualSettings';

/** Procedural workbench and floor, positioned in the robot's z-up base frame. */
export class EnvironmentModel {
  readonly root = new THREE.Group();
  private table = new THREE.Group();
  private floor!: THREE.Mesh;
  private config: RobotConfig;
  private workObjects: RobotConfig['environment']['objects'];
  private workObjectMeshes = new Map<string, THREE.Mesh>();
  private selectedWorkObjectId: string | null = null;

  constructor(config: RobotConfig, workObjects: RobotConfig['environment']['objects'] = config.environment.objects) {
    this.config = config;
    this.workObjects = workObjects;
    this.build();
  }

  rebuild(config: RobotConfig, workObjects: RobotConfig['environment']['objects'] = this.workObjects): void {
    this.clear();
    this.config = config;
    this.workObjects = workObjects;
    this.build();
  }

  setTableVisible(visible: boolean): void { this.table.visible = visible; }

  syncWorkObjects(objects: readonly (WorkObject & { orientation?: { roll: number; pitch: number; yaw: number } })[], attachedObjectId: string | null, attachedPosition: Vec3 | null): void {
    for (const object of objects) {
      const mesh = this.workObjectMeshes.get(object.id);
      if (mesh) {
        mesh.position.set(...(object.id === attachedObjectId && attachedPosition ? attachedPosition : object.position));
        if (object.shape === 'box') {
          const geometry = mesh.geometry as THREE.BoxGeometry;
          const { width, height, depth } = geometry.parameters;
          mesh.scale.set(object.size[0] / width, object.size[1] / height, object.size[2] / depth);
        } else if (object.shape === 'sphere') {
          mesh.scale.set(...object.size);
        } else {
          mesh.scale.set(object.size[0], object.size[2], object.size[1]);
        }
        if (object.orientation && object.shape === 'box') {
          mesh.rotation.set(object.orientation.roll, object.orientation.pitch, object.orientation.yaw, 'ZYX');
        }
      }
    }
  }

  setSelectedWorkObject(id: string | null): void {
    this.selectedWorkObjectId = id;
    for (const [objectId, mesh] of this.workObjectMeshes) {
      const material = mesh.material as THREE.MeshStandardMaterial;
      material.emissive.set(objectId === id ? material.color : 0x000000);
      material.emissiveIntensity = objectId === id ? 0.22 : 0;
    }
  }

  dispose(): void { this.clear(); }

  private clear(): void {
    this.root.traverse((object) => {
      const renderable = object as THREE.Mesh;
      if (renderable.geometry) renderable.geometry.dispose();
      const materials = renderable.material as THREE.Material | THREE.Material[] | undefined;
      if (materials) (Array.isArray(materials) ? materials : [materials]).forEach((material) => material.dispose());
    });
    this.root.clear();
    this.table.clear();
    this.workObjectMeshes.clear();
  }

  private box(parent: THREE.Object3D, size: [number, number, number], position: [number, number, number], material: THREE.Material): THREE.Mesh {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(...size), material);
    mesh.position.set(...position);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    parent.add(mesh);
    return mesh;
  }

  private build(): void {
    const { table, mount } = this.config.environment;
    const [cx, cy] = tableCenter(table, mount);
    const top = new THREE.MeshStandardMaterial({
      color: VISUAL_SETTINGS.tableTopColor,
      roughness: VISUAL_SETTINGS.tableTopRoughness,
      metalness: VISUAL_SETTINGS.tableTopMetalness,
    });
    const frame = new THREE.MeshStandardMaterial({
      color: VISUAL_SETTINGS.tableFrameColor,
      roughness: VISUAL_SETTINGS.tableFrameRoughness,
      metalness: VISUAL_SETTINGS.tableFrameMetalness,
    });
    const plateMaterial = new THREE.MeshStandardMaterial({
      color: VISUAL_SETTINGS.mountingPlateColor,
      roughness: VISUAL_SETTINGS.mountingPlateRoughness,
      metalness: VISUAL_SETTINGS.mountingPlateMetalness,
    });
    const floorMaterial = new THREE.MeshStandardMaterial({
      color: VISUAL_SETTINGS.floorColor,
      roughness: VISUAL_SETTINGS.floorRoughness,
      metalness: VISUAL_SETTINGS.floorMetalness,
    });
    this.table.name = 'workbench';
    this.root.add(this.table);

    this.box(this.table, [table.depth, table.width, table.topThickness], [cx, cy, -table.topThickness / 2], top);
    const legHeight = Math.max(0, table.height - table.topThickness);
    const footHeight = table.legSize * VISUAL_SETTINGS.levelerHeightRatio;
    const legOffsetX = table.depth / 2 - table.legSize / 2;
    const legOffsetY = table.width / 2 - table.legSize / 2;
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
      const x = cx + sx * legOffsetX, y = cy + sy * legOffsetY;
      const foot = new THREE.Mesh(
        new THREE.CylinderGeometry(
          table.legSize * VISUAL_SETTINGS.levelerTopRadiusRatio,
          table.legSize * VISUAL_SETTINGS.levelerBottomRadiusRatio,
          footHeight,
          VISUAL_SETTINGS.levelerSegments,
        ),
        frame,
      );
      foot.rotation.x = Math.PI / 2;
      foot.position.set(x, y, -table.height + footHeight / 2);
      foot.castShadow = foot.receiveShadow = true;
      this.table.add(foot);
      const visibleLegHeight = Math.max(0, legHeight - footHeight);
      this.box(this.table, [table.legSize, table.legSize, visibleLegHeight], [
        x, y, -table.topThickness - visibleLegHeight / 2,
      ], frame);
    }

    const railZ = -table.height / 2;
    const railThickness = table.legSize;
    for (const sy of [-1, 1]) {
      const y = cy + sy * (table.width / 2 - table.railInset - railThickness / 2);
      this.box(this.table, [
        Math.max(0, table.depth - 2 * table.railInset), railThickness, table.railHeight,
      ], [cx, y, railZ], frame);
    }
    for (const sx of [-1, 1]) {
      const x = cx + sx * (table.depth / 2 - table.railInset - railThickness / 2);
      this.box(this.table, [
        railThickness, Math.max(0, table.width - 2 * table.railInset), table.railHeight,
      ], [x, cy, railZ], frame);
    }

    const plateSize = 2 * (this.config.visual.baseRadius + ENVIRONMENT_SETTINGS.basePlateMargin);
    const plateThickness = Math.min(
      table.topThickness * VISUAL_SETTINGS.mountingPlateThicknessRatio,
      this.config.visual.baseHeight * VISUAL_SETTINGS.mountingPlateThicknessRatio,
    );
    const plate = this.box(this.table, [plateSize, plateSize, plateThickness], [
      0, 0, VISUAL_SETTINGS.tableSurfaceOffset + plateThickness / 2,
    ], plateMaterial);
    plate.name = 'robot mounting plate';

    const boltOffset = plateSize * VISUAL_SETTINGS.mountingBoltOffsetRatio;
    const boltRadius = this.config.visual.baseRadius * VISUAL_SETTINGS.mountingBoltRadiusRatio;
    for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
      const bolt = new THREE.Mesh(
        new THREE.CylinderGeometry(boltRadius, boltRadius, VISUAL_SETTINGS.mountingBoltHeight, VISUAL_SETTINGS.mountingBoltSegments),
        plateMaterial,
      );
      bolt.rotation.x = Math.PI / 2;
      bolt.position.set(
        sx * boltOffset,
        sy * boltOffset,
        VISUAL_SETTINGS.tableSurfaceOffset + plateThickness + VISUAL_SETTINGS.mountingBoltHeight / 2,
      );
      bolt.castShadow = bolt.receiveShadow = true;
      this.table.add(bolt);
    }

    const edgeGeometry = new THREE.BufferGeometry();
    const x0 = cx - table.depth / 2, x1 = cx + table.depth / 2;
    const y0 = cy - table.width / 2, y1 = cy + table.width / 2;
    edgeGeometry.setAttribute('position', new THREE.Float32BufferAttribute([
      x0, y0, VISUAL_SETTINGS.tableSurfaceOffset, x1, y0, VISUAL_SETTINGS.tableSurfaceOffset,
      x1, y0, VISUAL_SETTINGS.tableSurfaceOffset, x1, y1, VISUAL_SETTINGS.tableSurfaceOffset,
      x1, y1, VISUAL_SETTINGS.tableSurfaceOffset, x0, y1, VISUAL_SETTINGS.tableSurfaceOffset,
      x0, y1, VISUAL_SETTINGS.tableSurfaceOffset, x0, y0, VISUAL_SETTINGS.tableSurfaceOffset,
    ], 3));
    const edges = new THREE.LineSegments(edgeGeometry, new THREE.LineBasicMaterial({ color: VISUAL_SETTINGS.tableEdgeColor }));
    edges.castShadow = edges.receiveShadow = true;
    edges.renderOrder = 2;
    this.table.add(edges);

    const gridPositions: number[] = [];
    const gridSpacing = VISUAL_SETTINGS.tableGridSpacing;
    const gridStartX = Math.ceil(x0 / gridSpacing) * gridSpacing;
    const gridStartY = Math.ceil(y0 / gridSpacing) * gridSpacing;
    for (let x = gridStartX; x <= x1 + VISUAL_SETTINGS.tableGridExtentTolerance; x += gridSpacing) {
      gridPositions.push(x, y0, VISUAL_SETTINGS.tableSurfaceOffset, x, y1, VISUAL_SETTINGS.tableSurfaceOffset);
    }
    for (let y = gridStartY; y <= y1 + VISUAL_SETTINGS.tableGridExtentTolerance; y += gridSpacing) {
      gridPositions.push(x0, y, VISUAL_SETTINGS.tableSurfaceOffset, x1, y, VISUAL_SETTINGS.tableSurfaceOffset);
    }
    const gridGeometry = new THREE.BufferGeometry();
    gridGeometry.setAttribute('position', new THREE.Float32BufferAttribute(gridPositions, 3));
    const grid = new THREE.LineSegments(gridGeometry, new THREE.LineBasicMaterial({
      color: VISUAL_SETTINGS.tableGridColor,
      transparent: true,
      opacity: VISUAL_SETTINGS.tableGridOpacity,
      depthWrite: false,
    }));
    grid.castShadow = grid.receiveShadow = true;
    grid.renderOrder = 1;
    this.table.add(grid);

    this.buildWorkObjects();
    this.buildCollectionBin();

    const reach = this.config.dh.reduce((sum, row) => sum + Math.hypot(row.a, row.d), 0);
    const floorSize = Math.max(table.depth, table.width) + 2 * reach;
    this.floor = new THREE.Mesh(new THREE.PlaneGeometry(floorSize, floorSize), floorMaterial);
    this.floor.name = 'environment floor';
    this.floor.position.set(cx, cy, -table.height);
    this.floor.castShadow = true;
    this.floor.receiveShadow = true;
    this.root.add(this.floor);
  }

  private buildWorkObjects(): void {
    for (const object of this.workObjects) {
      const [sizeX, sizeY, sizeZ] = object.size;
      const geometry = object.shape === 'box'
        ? new THREE.BoxGeometry(sizeX, sizeY, sizeZ)
        : object.shape === 'sphere'
          ? new THREE.SphereGeometry(VISUAL_SETTINGS.workObjectUnitRadius, VISUAL_SETTINGS.targetSphereWidthSegments, VISUAL_SETTINGS.targetSphereHeightSegments)
          : new THREE.CylinderGeometry(
            VISUAL_SETTINGS.workObjectUnitRadius,
            VISUAL_SETTINGS.workObjectUnitRadius,
            VISUAL_SETTINGS.workObjectUnitHeight,
            VISUAL_SETTINGS.workObjectCylinderSegments,
          );
      const material = new THREE.MeshStandardMaterial({
          color: object.color,
          roughness: VISUAL_SETTINGS.workObjectRoughness,
          metalness: VISUAL_SETTINGS.workObjectMetalness,
      });
      const mesh = new THREE.Mesh(geometry, material);
      mesh.name = `work object ${object.id}`;
      mesh.position.set(...object.position);
      if (object.shape === 'sphere') mesh.scale.set(sizeX, sizeY, sizeZ);
      if (object.shape === 'cylinder') {
        mesh.rotation.x = Math.PI / 2;
        mesh.scale.set(sizeX, sizeZ, sizeY);
      }
      mesh.castShadow = mesh.receiveShadow = true;
      this.table.add(mesh);
      this.workObjectMeshes.set(object.id, mesh);
    }
    this.setSelectedWorkObject(this.selectedWorkObjectId);
  }

  private buildCollectionBin(): void {
    const { bin } = this.config.environment;
    const [x, y, tabletopZ] = bin.position;
    const material = new THREE.MeshStandardMaterial({ color: '#334155', roughness: 0.72, metalness: 0.12 });
    const bottomTop = tabletopZ + bin.bottomThickness;
    this.box(this.table, [bin.width, bin.depth, bin.bottomThickness], [x, y, tabletopZ + bin.bottomThickness / 2], material).name = 'collection bin bottom';
    const wallHeight = bin.wallHeight;
    this.box(this.table, [bin.width, bin.wallThickness, wallHeight], [x, y - bin.depth / 2 + bin.wallThickness / 2, bottomTop + wallHeight / 2], material).name = 'collection bin front wall';
    this.box(this.table, [bin.width, bin.wallThickness, wallHeight], [x, y + bin.depth / 2 - bin.wallThickness / 2, bottomTop + wallHeight / 2], material).name = 'collection bin back wall';
    this.box(this.table, [bin.wallThickness, bin.depth - 2 * bin.wallThickness, wallHeight], [x - bin.width / 2 + bin.wallThickness / 2, y, bottomTop + wallHeight / 2], material).name = 'collection bin left wall';
    this.box(this.table, [bin.wallThickness, bin.depth - 2 * bin.wallThickness, wallHeight], [x + bin.width / 2 - bin.wallThickness / 2, y, bottomTop + wallHeight / 2], material).name = 'collection bin right wall';
  }
}
