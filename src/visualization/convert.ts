import * as THREE from 'three';
import { Mat4 } from '../kinematics/Transformation';

/** Row-major Mat4 -> THREE.Matrix4 (both expressed in the robot's z-up frame). */
export function toThreeMatrix(M: Mat4): THREE.Matrix4 {
  return new THREE.Matrix4().set(
    M[0][0], M[0][1], M[0][2], M[0][3],
    M[1][0], M[1][1], M[1][2], M[1][3],
    M[2][0], M[2][1], M[2][2], M[2][3],
    M[3][0], M[3][1], M[3][2], M[3][3],
  );
}
