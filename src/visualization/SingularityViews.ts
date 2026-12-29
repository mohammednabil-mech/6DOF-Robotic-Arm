import * as THREE from 'three';
import { SingularityAnalysis, velocityEllipsoid } from '../kinematics/Singularity';
import { SingularitySettings } from '../kinematics/SingularitySettings';
import { Vec3 } from '../kinematics/Transformation';

/** Shape-preserving, display-scaled linear and angular TCP velocity ellipsoids. */
export class ManipulabilityEllipsoid {
  readonly root = new THREE.Group();
  private readonly geometry: THREE.SphereGeometry;
  private readonly linear: THREE.Mesh<THREE.SphereGeometry, THREE.MeshStandardMaterial>;
  private readonly angular: THREE.Mesh<THREE.SphereGeometry, THREE.MeshStandardMaterial>;
  private linearVisible = false;
  private angularVisible = false;

  constructor(private readonly settings: SingularitySettings) {
    this.geometry = new THREE.SphereGeometry(1, settings.ellipsoidSegments, settings.ellipsoidSegments);
    this.linear = new THREE.Mesh(this.geometry, new THREE.MeshStandardMaterial({
      color: settings.ellipsoidHealthyColor,
      transparent: true,
      opacity: settings.ellipsoidOpacity,
      depthWrite: false,
      roughness: 0.35,
    }));
    this.angular = new THREE.Mesh(this.geometry, new THREE.MeshStandardMaterial({
      color: settings.angularEllipsoidColor,
      transparent: true,
      opacity: settings.ellipsoidOpacity,
      depthWrite: false,
      roughness: 0.35,
    }));
    this.linear.renderOrder = 2;
    this.angular.renderOrder = 3;
    this.root.add(this.linear, this.angular);
  }

  setVisible(linear: boolean, angular: boolean): void {
    this.linearVisible = linear;
    this.angularVisible = angular;
    this.linear.visible = linear;
    this.angular.visible = angular;
  }

  setAnalysis(analysis: SingularityAnalysis, center: Vec3): void {
    const linear = velocityEllipsoid(analysis.J, 'linear', center);
    const angularJacobian = analysis.isSphericalWrist
      ? analysis.J.map((row) => row.slice(3, 6))
      : analysis.J;
    const angular = velocityEllipsoid(angularJacobian, 'angular', center);
    this.positionMesh(this.linear, center, linear.axes, linear.radii);
    this.positionMesh(this.angular, center, angular.axes, angular.radii);
    const severity = Math.max(0, Math.min(1, 1 - analysis.muFull / this.settings.thresholds.warningMuFull));
    this.linear.material.color.set(this.settings.ellipsoidHealthyColor).lerp(new THREE.Color(this.settings.ellipsoidSingularColor), severity);
    this.linear.visible = this.linearVisible;
    this.angular.visible = this.angularVisible;
  }

  dispose(): void {
    this.root.remove(this.linear, this.angular);
    this.geometry.dispose();
    this.linear.material.dispose();
    this.angular.material.dispose();
  }

  private positionMesh(mesh: THREE.Mesh, center: Vec3, axes: Vec3[], radii: number[]): void {
    const basisAxes = axes.map((axis) => new THREE.Vector3(axis[0], axis[1], axis[2]));
    const basis = new THREE.Matrix4().makeBasis(basisAxes[0], basisAxes[1], basisAxes[2]);
    if (basis.determinant() < 0) basisAxes[2].negate();
    basis.makeBasis(basisAxes[0], basisAxes[1], basisAxes[2]);
    mesh.position.set(center[0], center[1], center[2]);
    mesh.quaternion.setFromRotationMatrix(basis);
    const largest = Math.max(...radii);
    const scale = largest > 0 ? this.settings.ellipsoidDisplayRadius / largest : 0;
    const displayed = radii.map((radius) => Math.max(this.settings.ellipsoidMinimumRadius, radius * scale));
    mesh.scale.set(displayed[0], displayed[1], displayed[2]);
  }
}
