/**
 * Convex collision primitives described by support mappings.
 *
 * Every shape is split into a convex "core" and a non-negative spherical "margin":
 *   sphere  = point core   ⊕ ball(radius)
 *   capsule = segment core ⊕ ball(radius)
 *   box / cylinder / frustum = themselves, margin 0.
 * The GJK distance algorithm (see Gjk.ts) runs on the cores; margins are subtracted afterwards.
 * Reference: G. van den Bergen, "Collision Detection in Interactive 3D Environments",
 * Morgan Kaufmann 2004, ch. 4 (support mappings, core/margin decomposition).
 *
 * All coordinates are robot-frame metres.
 */
export type Vec3 = [number, number, number];

export interface SphereShape { kind: 'sphere'; center: Vec3; radius: number }
export interface CapsuleShape { kind: 'capsule'; a: Vec3; b: Vec3; radius: number }
/** Oriented box: `axes` are orthonormal columns of the box rotation, `half` the half extents along them. */
export interface BoxShape { kind: 'box'; center: Vec3; axes: [Vec3, Vec3, Vec3]; half: Vec3 }
/** Finite right circular cylinder with unit `axis` through `center`. */
export interface CylinderShape { kind: 'cylinder'; center: Vec3; axis: Vec3; radius: number; halfHeight: number }
/** Truncated cone: convex hull of a disc of radiusA at `a` and a disc of radiusB at `b`, both normal to b − a. */
export interface FrustumShape { kind: 'frustum'; a: Vec3; b: Vec3; radiusA: number; radiusB: number }

export type ConvexShape = SphereShape | CapsuleShape | BoxShape | CylinderShape | FrustumShape;

export interface Aabb { min: Vec3; max: Vec3 }

const EPS = 1e-12;

export const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0],
];
export const length = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);
export const normalize = (a: Vec3): Vec3 => {
  const n = length(a);
  return n > EPS ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 0];
};

/** Spherical margin of the shape (radius added around its core). */
export function marginOf(shape: ConvexShape): number {
  return shape.kind === 'sphere' || shape.kind === 'capsule' ? shape.radius : 0;
}

/** A point inside the core, used to seed GJK. */
export function coreCenter(shape: ConvexShape): Vec3 {
  switch (shape.kind) {
    case 'sphere': return shape.center;
    case 'capsule': return scale(add(shape.a, shape.b), 0.5);
    case 'box': return shape.center;
    case 'cylinder': return shape.center;
    case 'frustum': return scale(add(shape.a, shape.b), 0.5);
  }
}

/** Component of d perpendicular to the unit axis u, normalised (zero when d ∥ u). */
function radialDirection(d: Vec3, u: Vec3): Vec3 {
  const along = dot(d, u);
  return normalize([d[0] - along * u[0], d[1] - along * u[1], d[2] - along * u[2]]);
}

/** Support point of the core in direction d: argmax over core points of p·d. */
export function coreSupport(shape: ConvexShape, d: Vec3): Vec3 {
  switch (shape.kind) {
    case 'sphere': return shape.center;
    case 'capsule': return dot(shape.a, d) >= dot(shape.b, d) ? shape.a : shape.b;
    case 'box': {
      const [u0, u1, u2] = shape.axes;
      const s0 = dot(d, u0) >= 0 ? shape.half[0] : -shape.half[0];
      const s1 = dot(d, u1) >= 0 ? shape.half[1] : -shape.half[1];
      const s2 = dot(d, u2) >= 0 ? shape.half[2] : -shape.half[2];
      return [
        shape.center[0] + u0[0] * s0 + u1[0] * s1 + u2[0] * s2,
        shape.center[1] + u0[1] * s0 + u1[1] * s1 + u2[1] * s2,
        shape.center[2] + u0[2] * s0 + u1[2] * s1 + u2[2] * s2,
      ];
    }
    case 'cylinder': {
      const u = shape.axis;
      const h = dot(d, u) >= 0 ? shape.halfHeight : -shape.halfHeight;
      const r = radialDirection(d, u);
      return [
        shape.center[0] + u[0] * h + r[0] * shape.radius,
        shape.center[1] + u[1] * h + r[1] * shape.radius,
        shape.center[2] + u[2] * h + r[2] * shape.radius,
      ];
    }
    case 'frustum': {
      const u = normalize(sub(shape.b, shape.a));
      const r = radialDirection(d, u);
      const pa = add(shape.a, scale(r, shape.radiusA));
      const pb = add(shape.b, scale(r, shape.radiusB));
      return dot(pa, d) >= dot(pb, d) ? pa : pb;
    }
  }
}

/** Support point of the full shape (core plus margin). */
export function support(shape: ConvexShape, d: Vec3): Vec3 {
  const p = coreSupport(shape, d);
  const m = marginOf(shape);
  return m > 0 ? add(p, scale(normalize(d), m)) : p;
}

/** Extent of a disc of radius r with unit normal u along world axis k: r·sqrt(1 − u_k²). */
const discExtent = (u: Vec3, k: number, r: number): number => r * Math.sqrt(Math.max(0, 1 - u[k] * u[k]));

/** Tight world-axis-aligned bounding box of the full shape. */
export function aabbOf(shape: ConvexShape): Aabb {
  const min: Vec3 = [0, 0, 0], max: Vec3 = [0, 0, 0];
  switch (shape.kind) {
    case 'sphere':
      for (let k = 0; k < 3; k++) { min[k] = shape.center[k] - shape.radius; max[k] = shape.center[k] + shape.radius; }
      break;
    case 'capsule':
      for (let k = 0; k < 3; k++) {
        min[k] = Math.min(shape.a[k], shape.b[k]) - shape.radius;
        max[k] = Math.max(shape.a[k], shape.b[k]) + shape.radius;
      }
      break;
    case 'box':
      for (let k = 0; k < 3; k++) {
        const e = Math.abs(shape.axes[0][k]) * shape.half[0] + Math.abs(shape.axes[1][k]) * shape.half[1]
          + Math.abs(shape.axes[2][k]) * shape.half[2];
        min[k] = shape.center[k] - e; max[k] = shape.center[k] + e;
      }
      break;
    case 'cylinder':
      for (let k = 0; k < 3; k++) {
        const e = Math.abs(shape.axis[k]) * shape.halfHeight + discExtent(shape.axis, k, shape.radius);
        min[k] = shape.center[k] - e; max[k] = shape.center[k] + e;
      }
      break;
    case 'frustum': {
      const u = normalize(sub(shape.b, shape.a));
      for (let k = 0; k < 3; k++) {
        const ea = discExtent(u, k, shape.radiusA), eb = discExtent(u, k, shape.radiusB);
        min[k] = Math.min(shape.a[k] - ea, shape.b[k] - eb);
        max[k] = Math.max(shape.a[k] + ea, shape.b[k] + eb);
      }
      break;
    }
  }
  return { min, max };
}

/** Euclidean gap between two AABBs (0 when they overlap): a lower bound on the shape distance. */
export function aabbGap(a: Aabb, b: Aabb): number {
  const dx = Math.max(0, a.min[0] - b.max[0], b.min[0] - a.max[0]);
  const dy = Math.max(0, a.min[1] - b.max[1], b.min[1] - a.max[1]);
  const dz = Math.max(0, a.min[2] - b.max[2], b.min[2] - a.max[2]);
  return Math.hypot(dx, dy, dz);
}

/** Centre and radius of a sphere enclosing the full shape. */
export function boundingSphere(shape: ConvexShape): { center: Vec3; radius: number } {
  switch (shape.kind) {
    case 'sphere': return { center: shape.center, radius: shape.radius };
    case 'capsule': {
      const c = scale(add(shape.a, shape.b), 0.5);
      return { center: c, radius: length(sub(shape.b, shape.a)) / 2 + shape.radius };
    }
    case 'box': return { center: shape.center, radius: length(shape.half) };
    case 'cylinder': return { center: shape.center, radius: Math.hypot(shape.halfHeight, shape.radius) };
    case 'frustum': {
      const c = scale(add(shape.a, shape.b), 0.5);
      const h = length(sub(shape.b, shape.a)) / 2;
      return { center: c, radius: Math.hypot(h, Math.max(shape.radiusA, shape.radiusB)) };
    }
  }
}

/**
 * Signed clearance of the shape above the horizontal plane z = planeZ (negative = penetration),
 * exact for every primitive: min_z(shape) − planeZ, using the support point in direction −z.
 */
export function clearanceAbovePlane(shape: ConvexShape, planeZ: number): { distance: number; point: Vec3 } {
  const point = support(shape, [0, 0, -1]);
  return { distance: point[2] - planeZ, point };
}
