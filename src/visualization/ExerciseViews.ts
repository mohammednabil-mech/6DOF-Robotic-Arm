import * as THREE from 'three';
import { DHRow } from '../kinematics/DHParameters';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { Vec3, cross3 } from '../kinematics/Transformation';
import { DH_EXERCISE_SETTINGS, DHReference, StudentFrame } from '../learning/DHExercise';
import { makeAxes, makeLabelSprite } from './CoordinateFrames';

export const EXERCISE_VIEW_SETTINGS = {
  jointAxisMinimumLength: 0.3,
  jointAxisLengthFactor: 5,
  studentLinkRadius: 0.008,
  frameLabelSize: 0.045,
  frameLabelOffsetRatio: 0.35,
  studentFrameAxisLengthRatio: 0.7,
  selectedArrowLength: 0.25,
  selectedArrowHeadLength: 0.05,
  selectedArrowHeadWidth: 0.025,
  revealedOpacity: 0.22,
  dimmedOpacity: 0.3,
  vectorMinimumNorm: 1e-8,
  jointAxisDashRatio: 0.35,
  jointAxisGapRatio: 0.2,
  jointAxisOpacity: 0.75,
  chainRadialSegments: 10,
  chainHeightSegments: 8,
  chainLineWidth: 2,
  selectedArrowColor: 0xffc247,
  chainColor: '#f0a000',
  jointAxisColor: '#8993a3',
  studentNodeColor: '#f0a000',
  revealedColor: '#7b8797',
} as const;

function disposeGroup(group: THREE.Group): void {
  group.traverse((object) => {
    const renderable = object as THREE.Mesh | THREE.Line;
    renderable.geometry?.dispose();
    const material = renderable.material as THREE.Material | THREE.Material[] | undefined;
    if (material) (Array.isArray(material) ? material : [material]).forEach((item) => item.dispose());
    if (object instanceof THREE.Sprite) object.material.map?.dispose();
  });
  group.clear();
}

function vector(value: Vec3): THREE.Vector3 {
  return new THREE.Vector3(value[0], value[1], value[2]);
}

function frameGroup(frame: StudentFrame, label: string, axisLength: number): THREE.Group {
  const group = new THREE.Group();
  group.position.copy(vector(frame.o));
  const x = vector(frame.x);
  const z = vector(frame.z);
  const y = vector(cross3(frame.z, frame.x));
  group.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(x, y, z));
  group.add(makeAxes(axisLength));
  const sprite = makeLabelSprite(label, EXERCISE_VIEW_SETTINGS.frameLabelSize);
  if (sprite) {
    sprite.position.set(
      axisLength * EXERCISE_VIEW_SETTINGS.frameLabelOffsetRatio,
      axisLength * EXERCISE_VIEW_SETTINGS.frameLabelOffsetRatio,
      axisLength * EXERCISE_VIEW_SETTINGS.frameLabelOffsetRatio,
    );
    group.add(sprite);
  }
  return group;
}

function setOpacity(group: THREE.Group, opacity: number): void {
  group.traverse((object) => {
    const renderable = object as THREE.Line | THREE.Sprite;
    const material = renderable.material as THREE.Material | undefined;
    if (material) {
      material.transparent = opacity < 1;
      material.opacity = opacity;
    }
  });
}

function setColor(group: THREE.Group, color: string, opacity: number): void {
  group.traverse((object) => {
    const renderable = object as THREE.Line | THREE.Mesh;
    const materials = renderable.material
      ? (Array.isArray(renderable.material) ? renderable.material : [renderable.material])
      : [];
    materials.forEach((material) => {
      const colored = material as THREE.Material & { color?: THREE.Color };
      colored.color?.set(color);
      material.transparent = opacity < 1;
      material.opacity = opacity;
    });
  });
}

export class StudentFramesView extends THREE.Group {
  constructor(private readonly frameAxisLength: number) {
    super();
    this.name = 'student frames';
  }

  setFrames(frames: readonly StudentFrame[], dimmed: boolean): void {
    disposeGroup(this);
    frames.forEach((frame, index) => {
      if (frame.x.some((value) => !Number.isFinite(value)) ||
        frame.z.some((value) => !Number.isFinite(value)) ||
        frame.o.some((value) => !Number.isFinite(value))) return;
      if (Math.hypot(...frame.x) < EXERCISE_VIEW_SETTINGS.vectorMinimumNorm ||
        Math.hypot(...frame.z) < EXERCISE_VIEW_SETTINGS.vectorMinimumNorm) return;
      this.add(frameGroup(frame, `student ${index + 1}`, this.frameAxisLength));
    });
    this.setDimmed(dimmed);
  }

  setDimmed(dimmed: boolean): void {
    setOpacity(this, dimmed ? EXERCISE_VIEW_SETTINGS.dimmedOpacity : 1);
  }
}

export class GivenFramesView extends THREE.Group {
  constructor(private readonly frameAxisLength: number) {
    super();
    this.name = 'given frames';
  }

  setFrames(reference: DHReference): void {
    disposeGroup(this);
    this.add(frameGroup(reference.frames[0], '0 · base', this.frameAxisLength));
    this.add(frameGroup(reference.frames[6], '6 · given TCP', this.frameAxisLength));
  }
}

export class ReferenceOverlay extends THREE.Group {
  constructor(private readonly frameAxisLength: number) {
    super();
    this.name = 'reference overlay';
  }

  setFrames(reference: DHReference): void {
    disposeGroup(this);
    reference.frames.forEach((frame, index) => {
      const ghost = frameGroup(frame, `reference ${index}`, this.frameAxisLength);
      setColor(ghost, EXERCISE_VIEW_SETTINGS.revealedColor, EXERCISE_VIEW_SETTINGS.revealedOpacity);
      this.add(ghost);
    });
  }
}

export class JointAxesView extends THREE.Group {
  constructor(private readonly frameAxisLength: number) {
    super();
    this.name = 'physical joint axes';
  }

  setAxes(reference: DHReference): void {
    disposeGroup(this);
    const halfLength = Math.max(
      this.frameAxisLength * EXERCISE_VIEW_SETTINGS.jointAxisLengthFactor,
      EXERCISE_VIEW_SETTINGS.jointAxisMinimumLength,
    ) / 2;
    reference.jointAxes.forEach((axis, index) => {
      const start = vector(axis.origin).addScaledVector(vector(axis.direction), -halfLength);
      const end = vector(axis.origin).addScaledVector(vector(axis.direction), halfLength);
      const geometry = new THREE.BufferGeometry().setFromPoints([start, end]);
      const line = new THREE.Line(geometry, new THREE.LineDashedMaterial({
        color: EXERCISE_VIEW_SETTINGS.jointAxisColor,
        dashSize: this.frameAxisLength * EXERCISE_VIEW_SETTINGS.jointAxisDashRatio,
        gapSize: this.frameAxisLength * EXERCISE_VIEW_SETTINGS.jointAxisGapRatio,
        transparent: true,
        opacity: EXERCISE_VIEW_SETTINGS.jointAxisOpacity,
      }));
      line.computeLineDistances();
      this.add(line);
      const label = makeLabelSprite(`J${index + 1} axis`, EXERCISE_VIEW_SETTINGS.frameLabelSize);
      if (label) {
        label.position.copy(vector(axis.origin));
        this.add(label);
      }
    });
  }
}

export class StudentChainView extends THREE.Group {
  private dh: readonly DHRow[] | null = null;

  constructor(private readonly frameAxisLength: number) {
    super();
    this.name = 'student DH chain';
  }

  get hasDH(): boolean { return this.dh !== null; }

  setChain(dh: readonly DHRow[] | null, q: readonly number[]): void {
    this.dh = dh;
    disposeGroup(this);
    if (!dh || dh.length !== 6 || dh.some((row) =>
      ![row.thetaOffset, row.d, row.a, row.alpha].every(Number.isFinite))) return;
    const fk = forwardKinematics(dh, q);
    const points = fk.frames.map((frame) => vector([
      frame[0][3], frame[1][3], frame[2][3],
    ] as Vec3));
    const skeleton = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(points),
      new THREE.LineBasicMaterial({ color: EXERCISE_VIEW_SETTINGS.chainColor, linewidth: EXERCISE_VIEW_SETTINGS.chainLineWidth }),
    );
    this.add(skeleton);
    points.forEach((point, index) => {
      const marker = new THREE.Mesh(
        new THREE.SphereGeometry(
          EXERCISE_VIEW_SETTINGS.studentLinkRadius,
          EXERCISE_VIEW_SETTINGS.chainRadialSegments,
          EXERCISE_VIEW_SETTINGS.chainHeightSegments,
        ),
        new THREE.MeshBasicMaterial({ color: EXERCISE_VIEW_SETTINGS.studentNodeColor }),
      );
      marker.position.copy(point);
      this.add(marker);
      const frame = {
        o: [point.x, point.y, point.z] as Vec3,
        x: [fk.frames[index][0][0], fk.frames[index][1][0], fk.frames[index][2][0]] as Vec3,
        z: [fk.frames[index][0][2], fk.frames[index][1][2], fk.frames[index][2][2]] as Vec3,
      };
      this.add(frameGroup(
        frame,
        `student FK ${index}`,
        this.frameAxisLength * EXERCISE_VIEW_SETTINGS.studentFrameAxisLengthRatio,
      ));
    });
  }

  update(q: readonly number[]): void {
    this.setChain(this.dh, q);
  }
}

/** Three.js-only teaching overlays; all kinematic data is supplied by the pure exercise module. */
export class ExerciseViews {
  readonly root = new THREE.Group();
  private readonly givenFrames: GivenFramesView;
  private readonly studentFrames: StudentFramesView;
  private readonly referenceFrames: ReferenceOverlay;
  private readonly jointAxes: JointAxesView;
  private readonly studentChain: StudentChainView;
  private preview: THREE.ArrowHelper | null = null;
  private active = false;
  private jointAxesVisible = false;
  private referenceVisible = false;

  constructor(private readonly frameAxisLength: number) {
    this.root.name = 'dh-exercise-views';
    this.givenFrames = new GivenFramesView(frameAxisLength);
    this.studentFrames = new StudentFramesView(frameAxisLength);
    this.referenceFrames = new ReferenceOverlay(frameAxisLength);
    this.jointAxes = new JointAxesView(frameAxisLength);
    this.studentChain = new StudentChainView(frameAxisLength);
    this.root.add(this.givenFrames, this.studentFrames, this.referenceFrames, this.jointAxes, this.studentChain);
    this.refreshVisibility();
  }

  setActive(active: boolean): void {
    this.active = active;
    this.refreshVisibility();
  }

  setGivenFrames(reference: DHReference): void {
    this.givenFrames.setFrames(reference);
  }

  setStudentFrames(frames: readonly StudentFrame[], dimmed: boolean): void {
    this.studentFrames.setFrames(frames, dimmed);
    this.refreshVisibility();
  }

  setReference(reference: DHReference, visible: boolean): void {
    this.referenceVisible = visible;
    if (visible) this.referenceFrames.setFrames(reference);
    else disposeGroup(this.referenceFrames);
    this.refreshVisibility();
  }

  setJointAxes(reference: DHReference, visible: boolean): void {
    this.jointAxesVisible = visible;
    if (visible) this.jointAxes.setAxes(reference);
    else disposeGroup(this.jointAxes);
    this.refreshVisibility();
  }

  setPreview(origin: Vec3, direction: Vec3): void {
    if (this.preview) {
      this.root.remove(this.preview);
      this.preview.line.geometry.dispose();
      this.preview.cone.geometry.dispose();
      const lineMaterials = Array.isArray(this.preview.line.material) ? this.preview.line.material : [this.preview.line.material];
      const coneMaterials = Array.isArray(this.preview.cone.material) ? this.preview.cone.material : [this.preview.cone.material];
      lineMaterials.forEach((material) => material.dispose());
      coneMaterials.forEach((material) => material.dispose());
      this.preview = null;
    }
    const axis = vector(direction);
    if (!Number.isFinite(axis.length()) || axis.length() < EXERCISE_VIEW_SETTINGS.vectorMinimumNorm) return;
    axis.normalize();
    this.preview = new THREE.ArrowHelper(
      axis,
      vector(origin),
      EXERCISE_VIEW_SETTINGS.selectedArrowLength,
      EXERCISE_VIEW_SETTINGS.selectedArrowColor,
      EXERCISE_VIEW_SETTINGS.selectedArrowHeadLength,
      EXERCISE_VIEW_SETTINGS.selectedArrowHeadWidth,
    );
    this.root.add(this.preview);
    this.refreshVisibility();
  }

  setStudentChain(dh: readonly DHRow[] | null, q: readonly number[]): void {
    this.studentChain.setChain(dh, q);
    this.refreshVisibility();
  }

  updateRobotPose(q: readonly number[]): boolean {
    const atZero = q.every((angle) => Math.abs(angle) < DH_EXERCISE_SETTINGS.zeroPoseJointTolerance);
    this.studentFrames.setDimmed(!atZero);
    if (this.studentChain.hasDH) {
      this.studentChain.update(q);
      this.refreshVisibility();
    }
    return atZero;
  }

  private refreshVisibility(): void {
    this.givenFrames.visible = this.active;
    this.studentFrames.visible = this.active;
    this.jointAxes.visible = this.active && this.jointAxesVisible;
    this.referenceFrames.visible = this.active && this.referenceVisible;
    this.studentChain.visible = this.active && this.studentChain.hasDH;
    if (this.preview) this.preview.visible = this.active;
  }
}
