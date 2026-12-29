import * as THREE from 'three';
import { RobotConfig } from '../core/RobotConfig';
import { CartesianPlanner } from '../trajectory/CartesianPlanner';
import { forwardKinematics } from '../kinematics/ForwardKinematics';
import { CARTESIAN_VIEW_SETTINGS as SETTINGS } from './CartesianViewSettings';

export class CartesianPathView {
  readonly root = new THREE.Group();
  private readonly idealPath = new THREE.Line(
    new THREE.BufferGeometry(),
    new THREE.LineBasicMaterial({ color: SETTINGS.idealPathColor, transparent: true, opacity: SETTINGS.pathOpacity }),
  );
  private readonly actualPath = new THREE.Line(
    new THREE.BufferGeometry(),
    new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: SETTINGS.pathOpacity }),
  );
  private readonly comparisonPath = new THREE.Line(
    new THREE.BufferGeometry(),
    new THREE.LineDashedMaterial({
      color: SETTINGS.comparisonPathColor,
      dashSize: SETTINGS.comparisonDashSize,
      gapSize: SETTINGS.comparisonGapSize,
      transparent: true,
      opacity: SETTINGS.pathOpacity,
    }),
  );
  private readonly samplePoints = new THREE.Points(
    new THREE.BufferGeometry(),
    new THREE.PointsMaterial({ color: SETTINGS.samplePointColor, size: SETTINGS.samplePointRadius, sizeAttenuation: true }),
  );
  private readonly failureMarker = new THREE.Mesh(
    new THREE.SphereGeometry(SETTINGS.failureMarkerRadius, SETTINGS.samplePointSegments, SETTINGS.samplePointSegments),
    new THREE.MeshBasicMaterial({ color: SETTINGS.failureColor, depthTest: false }),
  );
  private readonly orientationTriads = new THREE.Group();
  private visible = false;

  constructor() {
    this.idealPath.renderOrder = 17;
    this.actualPath.renderOrder = 18;
    this.comparisonPath.renderOrder = 16;
    this.samplePoints.renderOrder = 19;
    this.failureMarker.renderOrder = 20;
    this.root.add(this.idealPath, this.actualPath, this.comparisonPath, this.samplePoints, this.failureMarker, this.orientationTriads);
    this.setVisible(false);
  }

  setVisible(visible: boolean): void {
    this.visible = visible;
    this.root.visible = visible;
  }

  setPlan(planner: CartesianPlanner | null, config: RobotConfig, showComparison = false, showSamples = false): void {
    this.clearDynamicObjects();
    this.idealPath.visible = false;
    this.actualPath.visible = false;
    this.comparisonPath.visible = false;
    this.samplePoints.visible = false;
    this.failureMarker.visible = false;
    if (!planner) return;

    const idealCount = Math.max(
      SETTINGS.minimumIdealPathSamples,
      planner.samples.length * SETTINGS.idealPathSamplesPerPlanSample,
    );
    const idealPoints = Array.from({ length: idealCount + 1 }, (_, index) =>
      planner.path.positionAt(planner.totalLength * index / idealCount));
    this.replaceGeometry(this.idealPath, idealPoints.map((point) => new THREE.Vector3(...point)));
    this.idealPath.visible = this.visible;

    const actualPoints = planner.samples.map((sample) =>
      new THREE.Vector3(...forwardKinematics(config.dh, sample.q).position));
    const positions = new Float32Array(actualPoints.length * 3);
    const colors = new Float32Array(actualPoints.length * 3);
    const healthy = new THREE.Color(SETTINGS.healthyColor);
    const singular = new THREE.Color(SETTINGS.singularColor);
    const threshold = config.singularity.thresholds.warningMuFull;
    planner.samples.forEach((sample, index) => {
      const point = actualPoints[index];
      positions.set([point.x, point.y, point.z], index * 3);
      const severity = Math.max(0, Math.min(1, 1 - sample.mu / threshold));
      const color = healthy.clone().lerp(singular, severity);
      colors.set([color.r, color.g, color.b], index * 3);
    });
    const actualGeometry = new THREE.BufferGeometry();
    actualGeometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    actualGeometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    this.actualPath.geometry.dispose();
    this.actualPath.geometry = actualGeometry;
    this.actualPath.visible = this.visible && actualPoints.length > 1;

    if (showComparison && planner.comparisonPath.length > 1) {
      this.replaceGeometry(
        this.comparisonPath,
        planner.comparisonPath.map((point) => new THREE.Vector3(...point)),
      );
      this.comparisonPath.computeLineDistances();
      this.comparisonPath.visible = this.visible;
    }

    if (showSamples && actualPoints.length) {
      const geometry = new THREE.BufferGeometry().setFromPoints(actualPoints);
      this.samplePoints.geometry.dispose();
      this.samplePoints.geometry = geometry;
      this.samplePoints.visible = this.visible;
    }

    const failedPoint = planner.failurePoint;
    if (failedPoint) {
      this.failureMarker.position.set(...failedPoint);
      this.failureMarker.visible = this.visible;
    }

    if (planner.path.totalLength > 0) {
      const triadDistances = [0, planner.path.totalLength / 2, planner.path.totalLength];
      triadDistances.forEach((distance) => {
        const pose = planner.path.poseAt(distance);
        const triad = new THREE.AxesHelper(SETTINGS.orientationTriadLength);
        const rotation = pose.rotation;
        const matrix = new THREE.Matrix4().set(
          rotation[0][0], rotation[0][1], rotation[0][2], 0,
          rotation[1][0], rotation[1][1], rotation[1][2], 0,
          rotation[2][0], rotation[2][1], rotation[2][2], 0,
          0, 0, 0, 1,
        );
        triad.position.set(...pose.position);
        triad.quaternion.setFromRotationMatrix(matrix);
        triad.renderOrder = 21;
        this.orientationTriads.add(triad);
      });
      this.orientationTriads.visible = this.visible;
    }
  }

  dispose(): void {
    this.root.removeFromParent();
    this.idealPath.geometry.dispose();
    this.actualPath.geometry.dispose();
    this.comparisonPath.geometry.dispose();
    this.samplePoints.geometry.dispose();
    this.failureMarker.geometry.dispose();
    this.idealPath.material.dispose();
    this.actualPath.material.dispose();
    this.comparisonPath.material.dispose();
    this.samplePoints.material.dispose();
    this.failureMarker.material.dispose();
    this.clearDynamicObjects();
  }

  private replaceGeometry(line: THREE.Line, points: THREE.Vector3[]): void {
    line.geometry.dispose();
    line.geometry = new THREE.BufferGeometry().setFromPoints(points);
  }

  private clearDynamicObjects(): void {
    this.orientationTriads.children.forEach((child) => {
      if (child instanceof THREE.AxesHelper) child.dispose();
    });
    this.orientationTriads.clear();
  }
}
