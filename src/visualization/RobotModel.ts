import * as THREE from 'three';
import { RobotConfig } from '../core/RobotConfig';
import { CoordinateFrames } from './CoordinateFrames';
import { VISUAL_SETTINGS } from './VisualSettings';

/**
 * Procedural joint frames and link placement follow the DH table; visual mesh dimensions are
 * illustrative and are not constrained by FK. Per joint i (parent = frame i−1):
 *
 *   rot_i (Rz θ_i) → dNode (Tz d_i) → aNode (Tx a_i) → frame_i (Rx α_i)
 *
 * This composes to A_i = Rz(θ)·Tz(d)·Tx(a)·Rx(α). `frames[i]` exposes each DH frame. Frame 6
 * is the simulator's primary TCP. The gripper is attached to the final dNode, before Tx(a6) and
 * Rx(α6). In the default configuration a6 = 0 and α6 = 0, so the gripper origin and TCP marker
 * coincide with Frame 6. If a6 is nonzero, Frame 6 is translated from the gripper origin by Tx(a6).
 * If α6 is nonzero, the origins remain co-located but Frame 6 is twisted relative to the gripper.
 * The gripper remains parented to dNode in both cases; this preserves existing editable-DH behavior.
 * Visual mesh dimensions are not a mechanical CAD representation.
 */
export class RobotModel {
  readonly root = new THREE.Group();
  /** frames[0] = base frame (root) … frames[6] = tool frame. */
  readonly frames: THREE.Object3D[] = [];
  private rotNodes: THREE.Object3D[] = [];
  private gripperFingers: THREE.Mesh[] = [];
  private jointMeshes: THREE.Mesh[][] = [];
  private jointLimitGroups: THREE.Object3D[] = [];
  private collisionOriginalMaterials = new Map<THREE.Mesh, THREE.Material | THREE.Material[]>();
  private proceduralTextures: THREE.Texture[] = [];
  private jointLimitsVisible = false;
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
  setJointLimitsVisible(visible: boolean): void {
    this.jointLimitsVisible = visible;
    this.jointLimitGroups.forEach((group) => { group.visible = visible; });
  }

  setCollisionHighlight(jointIndices: readonly number[]): void {
    this.clearCollisionHighlight();
    for (const index of new Set(jointIndices)) {
      const meshes = this.jointMeshes[index - 1] ?? [];
      for (const mesh of meshes) {
        const original = mesh.material;
        const tint = (material: THREE.Material): THREE.Material => {
          const clone = material.clone();
          (clone as THREE.Material & { color?: THREE.Color }).color?.set(VISUAL_SETTINGS.collisionHighlightColor);
          return clone;
        };
        mesh.material = Array.isArray(original) ? original.map(tint) : tint(original);
        this.collisionOriginalMaterials.set(mesh, original);
      }
    }
  }

  /** Sets the two-finger gripper opening; 0 is closed and 100 is fully open. */
  setGripperOpening(openPercent: number): void {
    const opening = Math.max(0, Math.min(100, openPercent)) / 100;
    const fingerOffset = this.config.visual.gripperFingerWidth / 4 + opening * this.config.visual.gripperFingerMaxTravel;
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
    this.clearCollisionHighlight();
    this.frameViz.clear();
    this.root.traverse((o) => {
      const m = o as THREE.Mesh;
      if (m.geometry) m.geometry.dispose();
      const mat = m.material as THREE.Material | THREE.Material[] | undefined;
      if (mat) (Array.isArray(mat) ? mat : [mat]).forEach((x) => x.dispose());
    });
    this.root.clear();
    this.proceduralTextures.forEach((texture) => texture.dispose());
    this.proceduralTextures = [];
    this.frames.length = 0;
    this.rotNodes = [];
    this.gripperFingers = [];
    this.jointMeshes = [];
    this.jointLimitGroups = [];
  }

  private paint(color: string): THREE.MeshPhysicalMaterial {
    return new THREE.MeshPhysicalMaterial({
      color,
      metalness: VISUAL_SETTINGS.paintMetalness,
      roughness: VISUAL_SETTINGS.paintRoughness,
      clearcoat: VISUAL_SETTINGS.paintClearcoat,
      clearcoatRoughness: VISUAL_SETTINGS.paintClearcoatRoughness,
    });
  }

  private brushedTexture(): THREE.Texture {
    const size = VISUAL_SETTINGS.proceduralTextureSize;
    let texture: THREE.Texture;
    if (typeof document !== 'undefined') {
      const canvas = document.createElement('canvas');
      canvas.width = canvas.height = size;
      const context = canvas.getContext('2d');
      if (context) {
        context.fillStyle = VISUAL_SETTINGS.brushedTextureColor;
        context.fillRect(0, 0, size, size);
        for (let y = 0; y < size; y += 1) {
          const wave = 0.5 + 0.5 * Math.sin(y * VISUAL_SETTINGS.brushedStripePeriod);
          context.strokeStyle = `rgba(0,0,0,${wave * VISUAL_SETTINGS.brushedStripeAmplitude})`;
          context.beginPath();
          context.moveTo(0, y + 0.5);
          context.lineTo(size, y + 0.5);
          context.stroke();
        }
        texture = new THREE.CanvasTexture(canvas);
      } else {
        texture = this.brushedDataTexture(size);
      }
    } else {
      texture = this.brushedDataTexture(size);
    }
    texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
    texture.repeat.set(VISUAL_SETTINGS.brushedTextureRepeatX, VISUAL_SETTINGS.brushedTextureRepeatY);
    texture.needsUpdate = true;
    this.proceduralTextures.push(texture);
    return texture;
  }

  private brushedDataTexture(size: number): THREE.DataTexture {
    const data = new Uint8Array(size * size * 4);
    for (let y = 0; y < size; y += 1) for (let x = 0; x < size; x += 1) {
      const wave = 0.5 + 0.5 * Math.sin(y * VISUAL_SETTINGS.brushedStripePeriod);
      const value = Math.max(0, Math.min(255, Math.round(
        255 * (VISUAL_SETTINGS.brushedTextureBaseValue -
          wave * VISUAL_SETTINGS.brushedStripeAmplitude * VISUAL_SETTINGS.brushedDataTextureAmplitudeRatio),
      )));
      const index = (y * size + x) * 4;
      data[index] = data[index + 1] = data[index + 2] = value;
      data[index + 3] = 255;
    }
    return new THREE.DataTexture(data, size, size, THREE.RGBAFormat);
  }

  private housingMaterial(color: string, roughnessMap: THREE.Texture): THREE.MeshPhysicalMaterial {
    return new THREE.MeshPhysicalMaterial({
      color,
      metalness: VISUAL_SETTINGS.housingMetalness,
      roughness: VISUAL_SETTINGS.housingRoughness,
      roughnessMap,
    });
  }

  private latheZ(radius: number, length: number, material: THREE.Material): THREE.Mesh {
    const half = length / 2;
    const chamfer = Math.min(
      length * VISUAL_SETTINGS.jointHousingChamferLengthRatio,
      radius * VISUAL_SETTINGS.jointHousingMaxChamferRadiusRatio,
    );
    const points = [
      new THREE.Vector2(0, -half),
      new THREE.Vector2(radius * VISUAL_SETTINGS.jointHousingEndRadiusRatio, -half),
      new THREE.Vector2(radius * VISUAL_SETTINGS.jointHousingChamferRadiusRatio, -half + chamfer),
      new THREE.Vector2(radius, -half + chamfer * 2),
      new THREE.Vector2(radius, half - chamfer * 2),
      new THREE.Vector2(radius * VISUAL_SETTINGS.jointHousingChamferRadiusRatio, half - chamfer),
      new THREE.Vector2(radius * VISUAL_SETTINGS.jointHousingEndRadiusRatio, half),
      new THREE.Vector2(0, half),
    ];
    const geometry = new THREE.LatheGeometry(points, VISUAL_SETTINGS.robotRadialSegments);
    geometry.rotateX(Math.PI / 2);
    const mesh = new THREE.Mesh(geometry, material);
    mesh.castShadow = mesh.receiveShadow = true;
    return mesh;
  }

  private taperedZ(radius: number, z0: number, z1: number, material: THREE.Material): THREE.Mesh {
    const low = Math.min(z0, z1), high = Math.max(z0, z1);
    const geometry = new THREE.CylinderGeometry(
      radius * VISUAL_SETTINGS.linkTaperEndRatio,
      radius,
      high - low,
      VISUAL_SETTINGS.robotRadialSegments,
    );
    geometry.rotateX(Math.PI / 2);
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.z = (low + high) / 2;
    mesh.castShadow = mesh.receiveShadow = true;
    return mesh;
  }

  private taperedX(radius: number, x0: number, x1: number, material: THREE.Material): THREE.Mesh {
    const low = Math.min(x0, x1), high = Math.max(x0, x1);
    const positive = x1 >= x0;
    const geometry = new THREE.CylinderGeometry(
      radius * (positive ? VISUAL_SETTINGS.linkTaperEndRatio : 1),
      radius * (positive ? 1 : VISUAL_SETTINGS.linkTaperEndRatio),
      high - low,
      VISUAL_SETTINGS.robotRadialSegments,
    );
    geometry.rotateZ(-Math.PI / 2);
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.x = (low + high) / 2;
    mesh.castShadow = mesh.receiveShadow = true;
    return mesh;
  }

  private box(x: number, y: number, z: number, material: THREE.Material): THREE.Mesh {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(x, y, z), material);
    mesh.castShadow = mesh.receiveShadow = true;
    return mesh;
  }

  private registerMesh(mesh: THREE.Mesh, jointIndex: number): void {
    this.jointMeshes[jointIndex]?.push(mesh);
  }

  private addBoltCircle(
    parent: THREE.Object3D,
    geometry: THREE.BufferGeometry,
    material: THREE.Material,
    count: number,
    radius: number,
    boltRadius: number,
    height: number,
    z: number,
    jointIndex: number,
  ): void {
    const bolts = new THREE.InstancedMesh(geometry, material, count);
    const matrix = new THREE.Matrix4();
    const position = new THREE.Vector3();
    const scale = new THREE.Vector3(boltRadius, boltRadius, height);
    for (let i = 0; i < count; i += 1) {
      const angle = (2 * Math.PI * i) / count;
      position.set(radius * Math.cos(angle), radius * Math.sin(angle), z);
      matrix.compose(position, new THREE.Quaternion(), scale);
      bolts.setMatrixAt(i, matrix);
    }
    bolts.instanceMatrix.needsUpdate = true;
    bolts.castShadow = bolts.receiveShadow = true;
    parent.add(bolts);
    if (jointIndex >= 0) this.registerMesh(bolts, jointIndex);
  }

  private addJointLimitArc(parent: THREE.Object3D, jointIndex: number, radius: number): void {
    const limit = this.config.limits[jointIndex];
    const offset = this.config.dh[jointIndex].thetaOffset;
    const span = limit.max - limit.min;
    const segments = Math.max(2, Math.ceil(
      (span / (2 * Math.PI)) * VISUAL_SETTINGS.jointLimitLineSegmentsPerRevolution,
    ));
    const points: THREE.Vector3[] = [];
    for (let step = 0; step <= segments; step += 1) {
      const angle = offset + limit.min + span * step / segments;
      points.push(new THREE.Vector3(
        radius * Math.cos(angle),
        radius * Math.sin(angle),
        this.config.visual.jointLength[jointIndex] * VISUAL_SETTINGS.jointLimitArcAxialRatio,
      ));
    }
    const geometry = new THREE.BufferGeometry().setFromPoints(points);
    const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({
      color: VISUAL_SETTINGS.jointLimitColor,
      transparent: true,
      opacity: VISUAL_SETTINGS.jointLimitArcOpacity,
      depthWrite: false,
      linewidth: VISUAL_SETTINGS.jointLimitLineWidth,
    }));
    line.name = `joint limit arc ${jointIndex + 1}`;
    line.visible = this.jointLimitsVisible;
    parent.add(line);
    this.jointLimitGroups.push(line);
  }

  private clearCollisionHighlight(): void {
    for (const [mesh, original] of this.collisionOriginalMaterials) {
      const current = mesh.material;
      (Array.isArray(current) ? current : [current]).forEach((material) => material.dispose());
      mesh.material = original;
    }
    this.collisionOriginalMaterials.clear();
  }

  private build(): void {
    const visual = this.config.visual;
    const count = this.config.dh.length;
    this.jointMeshes = Array.from({ length: count }, () => []);
    const roughnessMap = this.brushedTexture();
    const linkMaterial = new THREE.MeshPhysicalMaterial({
      color: visual.linkColor,
      metalness: VISUAL_SETTINGS.paintMetalness,
      roughness: VISUAL_SETTINGS.paintRoughness,
      clearcoat: VISUAL_SETTINGS.paintClearcoat,
      clearcoatRoughness: VISUAL_SETTINGS.paintClearcoatRoughness,
    });
    const housing = this.housingMaterial(visual.jointBodyColor, roughnessMap);
    const metal = this.housingMaterial(visual.metalColor, roughnessMap);
    const baseMaterial = this.housingMaterial(visual.baseColor, roughnessMap);
    const rubber = new THREE.MeshPhysicalMaterial({
      color: visual.rubberColor,
      metalness: 0,
      roughness: VISUAL_SETTINGS.rubberRoughness,
    });
    const accentMaterials = visual.jointColors.map((color) => this.paint(color));
    const boltGeometry = new THREE.CylinderGeometry(1, 1, 1, VISUAL_SETTINGS.jointFlangeSegments);
    boltGeometry.rotateX(Math.PI / 2);
    const boltMaterial = this.housingMaterial(visual.metalColor, roughnessMap);

    const pedestal = this.latheZ(visual.baseRadius, visual.baseHeight, baseMaterial);
    pedestal.position.z = visual.baseHeight / 2;
    pedestal.name = 'filleted base pedestal';
    this.root.add(pedestal);
    const baseFlange = new THREE.Mesh(
      new THREE.TorusGeometry(
        visual.baseRadius * VISUAL_SETTINGS.basePedestalTopRadiusRatio,
        visual.baseRadius * VISUAL_SETTINGS.jointFlangeTubeRatio,
        VISUAL_SETTINGS.jointFlangeSegments,
        VISUAL_SETTINGS.robotRadialSegments,
      ),
      metal,
    );
    baseFlange.position.z = visual.baseHeight * VISUAL_SETTINGS.baseFlangeAxialRatio;
    baseFlange.castShadow = baseFlange.receiveShadow = true;
    this.root.add(baseFlange);
    this.addBoltCircle(
      this.root, boltGeometry, boltMaterial, VISUAL_SETTINGS.baseBoltCount,
      visual.baseRadius * VISUAL_SETTINGS.baseBoltCircleRatio,
      visual.baseRadius * VISUAL_SETTINGS.baseBoltRadiusRatio,
      VISUAL_SETTINGS.baseBoltHeight,
      visual.baseHeight * VISUAL_SETTINGS.baseBoltAxialRatio,
      -1,
    );
    this.frames.push(this.root);

    let parent: THREE.Object3D = this.root;
    this.config.dh.forEach((row, i) => {
      const jointRadius = visual.jointRadius[i];
      const jointLength = visual.jointLength[i];
      this.addJointLimitArc(parent, i, jointRadius * VISUAL_SETTINGS.jointLimitArcRadiusRatio);

      const rot = new THREE.Group();
      rot.name = `rot${i + 1}`;
      parent.add(rot);
      this.rotNodes.push(rot);

      const centerZ = i === 0 ? jointLength / 2 : 0;
      const body = this.latheZ(jointRadius, jointLength, housing);
      body.position.z = centerZ;
      body.name = `joint housing ${i + 1}`;
      rot.add(body);
      this.registerMesh(body, i);

      const accent = accentMaterials[i];
      const capDepth = jointLength * VISUAL_SETTINGS.jointCapDepthRatio;
      const capRadius = jointRadius * VISUAL_SETTINGS.jointCapRadiusRatio;
      const capPositions = i === 0
        ? [capDepth / 2, jointLength - capDepth / 2]
        : [-jointLength / 2 + capDepth / 2, jointLength / 2 - capDepth / 2];
      capPositions.forEach((z, capIndex) => {
        const cap = this.latheZ(capRadius, capDepth, accent);
        cap.position.z = z;
        cap.name = `joint accent cap ${i + 1}.${capIndex + 1}`;
        rot.add(cap);
        this.registerMesh(cap, i);
      });

      const flangeRadius = jointRadius * VISUAL_SETTINGS.jointFlangeRadiusRatio;
      const flangeTube = jointRadius * VISUAL_SETTINGS.jointFlangeTubeRatio;
      const flangeOffset = Math.max(0, jointLength / 2 - flangeTube);
      for (const side of i === 0 ? [0, 1] : [-1, 1]) {
        const z = i === 0 ? (side === 0 ? 0 : jointLength) : side * flangeOffset;
        const flange = new THREE.Mesh(
          new THREE.TorusGeometry(flangeRadius - flangeTube, flangeTube, VISUAL_SETTINGS.jointFlangeSegments, VISUAL_SETTINGS.robotRadialSegments),
          metal,
        );
        flange.position.z = z;
        flange.castShadow = flange.receiveShadow = true;
        rot.add(flange);
        this.registerMesh(flange, i);
        this.addBoltCircle(
          rot, boltGeometry, boltMaterial, VISUAL_SETTINGS.jointBoltCount,
          jointRadius * VISUAL_SETTINGS.jointBoltCircleRatio,
          jointRadius * VISUAL_SETTINGS.jointBoltRadiusRatio,
          jointLength * VISUAL_SETTINGS.jointBoltHeightRatio,
          z,
          i,
        );
      }

      const motor = new THREE.Mesh(
        new THREE.SphereGeometry(
          jointRadius * VISUAL_SETTINGS.jointMotorRadiusRatio,
          VISUAL_SETTINGS.motorSphereWidthSegments,
          VISUAL_SETTINGS.motorSphereHeightSegments,
        ),
        housing,
      );
      motor.position.set(
        jointRadius * VISUAL_SETTINGS.jointMotorCenterRatio,
        0,
        centerZ + jointLength * VISUAL_SETTINGS.jointMotorAxialRatio,
      );
      motor.name = `motor cap ${i + 1}`;
      motor.castShadow = motor.receiveShadow = true;
      rot.add(motor);
      this.registerMesh(motor, i);

      const seam = new THREE.Mesh(
        new THREE.TorusGeometry(
          jointRadius * VISUAL_SETTINGS.jointSeamRadiusRatio,
          jointRadius * VISUAL_SETTINGS.jointSeamTubeRatio,
          VISUAL_SETTINGS.jointFlangeSegments,
          VISUAL_SETTINGS.robotRadialSegments,
        ),
        rubber,
      );
      seam.position.z = centerZ + jointLength * VISUAL_SETTINGS.jointSeamAxialRatio;
      rot.add(seam);
      this.registerMesh(seam, i);

      const gland = new THREE.Mesh(
        new THREE.CylinderGeometry(
          jointRadius * VISUAL_SETTINGS.jointConnectorRadiusRatio,
          jointRadius * VISUAL_SETTINGS.jointConnectorRadiusRatio,
          jointRadius * VISUAL_SETTINGS.jointConnectorLengthRatio,
          VISUAL_SETTINGS.jointFlangeSegments,
        ),
        metal,
      );
      gland.rotation.z = -Math.PI / 2;
      gland.position.set(
        jointRadius * VISUAL_SETTINGS.jointConnectorCenterRatio,
        0,
        centerZ - jointLength * VISUAL_SETTINGS.jointConnectorAxialRatio,
      );
      gland.castShadow = gland.receiveShadow = true;
      rot.add(gland);
      this.registerMesh(gland, i);

      if (i === 1 || i === 2) {
        const roundedHousing = new THREE.Mesh(
          new THREE.SphereGeometry(
            jointRadius * VISUAL_SETTINGS.shoulderBulgeRadiusRatio,
            VISUAL_SETTINGS.roundedHousingWidthSegments,
            VISUAL_SETTINGS.roundedHousingHeightSegments,
          ),
          housing,
        );
        roundedHousing.name = i === 1 ? 'rounded shoulder housing' : 'rounded elbow housing';
        roundedHousing.castShadow = roundedHousing.receiveShadow = true;
        rot.add(roundedHousing);
        this.registerMesh(roundedHousing, i);
      } else if (i >= 3) {
        const wrist = new THREE.Mesh(
          new THREE.SphereGeometry(
            jointRadius * VISUAL_SETTINGS.wristHousingRadiusRatio,
            VISUAL_SETTINGS.wristSphereWidthSegments,
            VISUAL_SETTINGS.wristSphereHeightSegments,
          ),
          housing,
        );
        wrist.name = `compact spherical wrist ${i + 1}`;
        wrist.castShadow = wrist.receiveShadow = true;
        rot.add(wrist);
        this.registerMesh(wrist, i);
      }

      const dNode = new THREE.Group();
      dNode.position.z = row.d;
      rot.add(dNode);
      const linkRadius = visual.linkRadius[i];
      const isLast = i === count - 1;
      const dEnd = isLast ? Math.max(0, row.d - visual.gripperCollisionLength) : row.d;
      const dStart = i === 0 ? visual.baseHeight + linkRadius : 0;
      if (Math.abs(dEnd - dStart) > 1e-6) {
        const dLink = this.taperedZ(linkRadius, dStart, dEnd, linkMaterial);
        dLink.name = `d link ${i + 1}`;
        rot.add(dLink);
        this.registerMesh(dLink, i);
        const endCap = new THREE.Mesh(
          new THREE.SphereGeometry(linkRadius * VISUAL_SETTINGS.linkTaperEndRatio, 16, 12),
          linkMaterial,
        );
        endCap.position.z = dEnd;
        endCap.castShadow = endCap.receiveShadow = true;
        rot.add(endCap);
        this.registerMesh(endCap, i);
      }

      const aNode = new THREE.Group();
      aNode.position.x = row.a;
      dNode.add(aNode);
      if (Math.abs(row.a) > 1e-6) {
        const aLink = this.taperedX(linkRadius, 0, row.a, linkMaterial);
        aLink.name = `a link ${i + 1}`;
        dNode.add(aLink);
        this.registerMesh(aLink, i);
        const endCap = new THREE.Mesh(
          new THREE.SphereGeometry(linkRadius * VISUAL_SETTINGS.linkTaperEndRatio, 16, 12),
          linkMaterial,
        );
        endCap.position.x = row.a;
        endCap.name = `a link end cap ${i + 1}`;
        endCap.castShadow = endCap.receiveShadow = true;
        dNode.add(endCap);
        this.registerMesh(endCap, i);
      }

      const frame = new THREE.Group();
      frame.name = `frame${i + 1}`;
      frame.rotation.x = row.alpha;
      aNode.add(frame);
      this.frames.push(frame);
      parent = frame;

      if (isLast) this.addGripper(dNode, housing, accent, rubber, i);
    });

    this.frameViz.attach(this.frames);
    this.setJointAngles(new Array(count).fill(0));
    this.setJointLimitsVisible(this.jointLimitsVisible);
  }

  /** The finger pad faces meet at the TCP plane; opening is visual-only and never changes FK. */
  private addGripper(
    dNode: THREE.Object3D,
    palmMaterial: THREE.Material,
    fingerMaterial: THREE.Material,
    rubberMaterial: THREE.Material,
    jointIndex: number,
  ): void {
    const visual = this.config.visual;
    const radius = visual.gripperCollisionRadius;
    const palmWidth = 2 * radius * VISUAL_SETTINGS.gripperPalmWidthRatio;
    const palmDepth = visual.gripperCollisionLength * VISUAL_SETTINGS.gripperPalmDepthRatio;
    const palm = this.box(palmDepth, palmWidth, palmDepth * VISUAL_SETTINGS.gripperPalmHeightRatio, palmMaterial);
    palm.position.set(0, 0, -visual.gripperCollisionLength * VISUAL_SETTINGS.gripperPalmAxialRatio);
    palm.name = 'gripper palm';
    dNode.add(palm);
    this.registerMesh(palm, jointIndex);

    const fingerLength = Math.min(visual.gripperFingerLength, visual.gripperCollisionLength);
    const fingerThickness = visual.gripperFingerWidth / 2;
    for (const side of [-1, 1]) {
      const finger = this.box(
        visual.gripperFingerWidth,
        fingerThickness,
        fingerLength,
        fingerMaterial,
      );
      finger.position.set(0, side * fingerThickness / 2, -fingerLength / 2);
      finger.name = 'gripper finger';
      dNode.add(finger);
      this.gripperFingers.push(finger);
      this.registerMesh(finger, jointIndex);

      const padThickness = Math.min(visual.gripperPadThickness, fingerThickness);
      const pad = this.box(
        visual.gripperFingerWidth * VISUAL_SETTINGS.gripperPadWidthRatio,
        padThickness,
        fingerLength * VISUAL_SETTINGS.gripperFingerPadInsetRatio,
        rubberMaterial,
      );
      pad.position.set(
        0,
        side * (fingerThickness / 2 - padThickness / 2),
        -fingerLength * VISUAL_SETTINGS.gripperPadAxialOffsetRatio,
      );
      pad.name = 'rubber finger pad';
      finger.add(pad);
      this.registerMesh(pad, jointIndex);
    }

    const tcp = new THREE.Mesh(
      new THREE.SphereGeometry(
        radius * VISUAL_SETTINGS.visualTcpMarkerRadiusRatio,
        VISUAL_SETTINGS.tcpMarkerWidthSegments,
        VISUAL_SETTINGS.tcpMarkerHeightSegments,
      ),
      new THREE.MeshBasicMaterial({ color: visual.metalColor }),
    );
    tcp.name = 'visual TCP marker';
    dNode.add(tcp);
    this.registerMesh(tcp, jointIndex);
  }
}
