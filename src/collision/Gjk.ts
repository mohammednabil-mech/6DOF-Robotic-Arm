import {
  BoxShape, ConvexShape, Vec3, add, coreCenter, coreSupport, cross, dot, length, marginOf, normalize, scale, sub, support,
} from './ConvexShapes';

/**
 * Euclidean distance between two convex shapes with the Gilbert–Johnson–Keerthi algorithm.
 *
 * References:
 *  - E. G. Gilbert, D. W. Johnson, S. S. Keerthi, "A fast procedure for computing the distance
 *    between complex objects in three-dimensional space", IEEE J. Robotics and Automation 4(2),
 *    pp. 193–203, 1988.
 *  - C. Ericson, "Real-Time Collision Detection", Morgan Kaufmann 2005, §9.5 (GJK) and §5.1
 *    (closest point on triangle / tetrahedron, used here as the sub-simplex solver).
 *
 * GJK runs on the shape cores; margins are subtracted afterwards. The returned `distance` is a
 * *lower bound* of the exact core distance minus margins (GJK's v·w/|v| bound), so collision
 * decisions built on it are conservative. Witness points are the closest points on each shape.
 * When the cores overlap, GJK cannot report depth: `deep` is true and `distance` is the conservative
 * separating-axis lower bound of axisSeparationBound (penetration depth ≤ −distance). Box–box
 * contact and depth come from SAT instead, which is exact.
 */
export interface DistanceResult {
  /** Signed separation in metres; negative = penetration (see `deep`). */
  distance: number;
  /** Closest point on A (world). */
  pointA: Vec3;
  /** Closest point on B (world). */
  pointB: Vec3;
  /** True when the cores intersect, so the penetration depth is unknown (≥ |distance|). */
  deep: boolean;
}

interface Vertex { w: Vec3; a: Vec3; b: Vec3 }

const MAX_ITERATIONS = 64;
/** Relative termination tolerance on the squared distance (van den Bergen 2004, §4.3.5). */
const REL_TOL = 1e-10;
/** Absolute termination tolerance (m²) for near-zero distances. */
const ABS_TOL = 1e-14;

interface SimplexResult { v: Vec3; keep: Vertex[]; weights: number[] }

function closestOnSegment(s: Vertex[]): SimplexResult {
  const [A, B] = s;
  const ab = sub(B.w, A.w);
  const denom = dot(ab, ab);
  const t = denom > 0 ? Math.min(1, Math.max(0, -dot(A.w, ab) / denom)) : 0;
  if (t <= 0) return { v: A.w, keep: [A], weights: [1] };
  if (t >= 1) return { v: B.w, keep: [B], weights: [1] };
  return { v: add(A.w, scale(ab, t)), keep: [A, B], weights: [1 - t, t] };
}

/** Ericson §5.1.5, closest point on triangle ABC to the origin, with Voronoi-region reduction. */
function closestOnTriangle(s: Vertex[]): SimplexResult {
  const [A, B, C] = s;
  const a = A.w, b = B.w, c = C.w;
  const ab = sub(b, a), ac = sub(c, a), ap = scale(a, -1);
  const d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return { v: a, keep: [A], weights: [1] };
  const bp = scale(b, -1);
  const d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return { v: b, keep: [B], weights: [1] };
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const t = d1 / (d1 - d3);
    return { v: add(a, scale(ab, t)), keep: [A, B], weights: [1 - t, t] };
  }
  const cp = scale(c, -1);
  const d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return { v: c, keep: [C], weights: [1] };
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const t = d2 / (d2 - d6);
    return { v: add(a, scale(ac, t)), keep: [A, C], weights: [1 - t, t] };
  }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return { v: add(b, scale(sub(c, b), t)), keep: [B, C], weights: [1 - t, t] };
  }
  const denom = 1 / (va + vb + vc);
  const v = vb * denom, w = vc * denom;
  return { v: add(a, add(scale(ab, v), scale(ac, w))), keep: [A, B, C], weights: [1 - v - w, v, w] };
}

/** Ericson §5.1.6: origin inside the tetrahedron, or the closest point on its outward faces. */
function closestOnTetrahedron(s: Vertex[]): SimplexResult | null {
  const faces: Array<[number, number, number, number]> = [[0, 1, 2, 3], [0, 2, 3, 1], [0, 3, 1, 2], [1, 3, 2, 0]];
  let best: SimplexResult | null = null;
  let bestDistance = Number.POSITIVE_INFINITY;
  let outsideAny = false;
  for (const [i, j, k, l] of faces) {
    const a = s[i].w, b = s[j].w, c = s[k].w, d = s[l].w;
    const n = cross(sub(b, a), sub(c, a));
    const signOrigin = dot(scale(a, -1), n);
    const signOpposite = dot(sub(d, a), n);
    // Degenerate (flat) tetrahedra are treated as "outside" on every face so the origin is never
    // falsely declared inside.
    const outside = Math.abs(signOpposite) < 1e-18 || signOrigin * signOpposite < 0;
    if (!outside) continue;
    outsideAny = true;
    const candidate = closestOnTriangle([s[i], s[j], s[k]]);
    const distance = dot(candidate.v, candidate.v);
    if (distance < bestDistance) { bestDistance = distance; best = candidate; }
  }
  return outsideAny ? best : null;
}

function reduce(simplex: Vertex[]): SimplexResult | null {
  switch (simplex.length) {
    case 1: return { v: simplex[0].w, keep: simplex, weights: [1] };
    case 2: return closestOnSegment(simplex);
    case 3: return closestOnTriangle(simplex);
    default: return closestOnTetrahedron(simplex);
  }
}

function witness(keep: Vertex[], weights: number[], which: 'a' | 'b'): Vec3 {
  const p: Vec3 = [0, 0, 0];
  keep.forEach((vertex, index) => {
    const q = vertex[which];
    p[0] += q[0] * weights[index]; p[1] += q[1] * weights[index]; p[2] += q[2] * weights[index];
  });
  return p;
}

/** Distance between the cores of A and B (no margins). */
export function coreDistance(A: ConvexShape, B: ConvexShape): { distance: number; pointA: Vec3; pointB: Vec3; overlap: boolean } {
  let direction = sub(coreCenter(A), coreCenter(B));
  if (dot(direction, direction) < 1e-24) direction = [1, 0, 0];
  const first = (d: Vec3): Vertex => {
    const a = coreSupport(A, scale(d, -1));
    const b = coreSupport(B, d);
    return { w: sub(a, b), a, b };
  };
  let simplex: Vertex[] = [first(direction)];
  let weights = [1];
  let v = simplex[0].w;
  let lowerBound = 0;
  for (let iteration = 0; iteration < MAX_ITERATIONS; iteration++) {
    const vv = dot(v, v);
    if (vv <= ABS_TOL) {
      return { distance: 0, pointA: witness(simplex, weights, 'a'), pointB: witness(simplex, weights, 'b'), overlap: true };
    }
    const next = first(v);
    const vw = dot(v, next.w);
    lowerBound = Math.max(lowerBound, vw / Math.sqrt(vv));
    if (vv - vw <= Math.max(ABS_TOL, REL_TOL * vv)) break;
    if (simplex.some((vertex) => Math.abs(vertex.w[0] - next.w[0]) + Math.abs(vertex.w[1] - next.w[1]) + Math.abs(vertex.w[2] - next.w[2]) < 1e-15)) break;
    const reduced = reduce([...simplex, next]);
    if (!reduced) {
      return { distance: 0, pointA: witness(simplex, weights, 'a'), pointB: witness(simplex, weights, 'b'), overlap: true };
    }
    // Guard against numerical non-monotonicity: stop at the previous best simplex.
    if (dot(reduced.v, reduced.v) >= vv * (1 - 1e-14)) break;
    simplex = reduced.keep;
    weights = reduced.weights;
    v = reduced.v;
  }
  const upper = length(v);
  return {
    // The v·w/|v| bound never exceeds the exact distance; keep it clamped to [0, |v|].
    distance: Math.min(upper, Math.max(0, lowerBound)),
    pointA: witness(simplex, weights, 'a'),
    pointB: witness(simplex, weights, 'b'),
    overlap: false,
  };
}

/** Signed distance between full shapes (cores ⊕ margins). */
export function shapeDistance(A: ConvexShape, B: ConvexShape): DistanceResult {
  if (A.kind === 'box' && B.kind === 'box') {
    // SAT is exact for box–box contact and penetration; GJK is used only for clear separation.
    const separation = boxBoxSeparation(A, B);
    if (separation <= 1e-9) {
      const core = coreDistance(A, B);
      return { distance: Math.min(separation, 0), pointA: core.pointA, pointB: core.pointB, deep: false };
    }
  }
  const mA = marginOf(A), mB = marginOf(B);
  const core = coreDistance(A, B);
  if (core.overlap) {
    // Depth is not computed; report a conservative lower bound of the signed distance instead.
    return { distance: Math.min(0, axisSeparationBound(A, B)), pointA: core.pointA, pointB: core.pointB, deep: true };
  }
  const direction = sub(core.pointB, core.pointA);
  const n = length(direction);
  const unit: Vec3 = n > 1e-15 ? scale(direction, 1 / n) : [0, 0, 1];
  return {
    distance: core.distance - mA - mB,
    pointA: add(core.pointA, scale(unit, mA)),
    pointB: sub(core.pointB, scale(unit, mB)),
    deep: false,
  };
}

function shapeAxes(shape: ConvexShape, toward: Vec3): Vec3[] {
  switch (shape.kind) {
    case 'box': return [...shape.axes];
    case 'cylinder': return [shape.axis, radial(toward, shape.axis)];
    case 'frustum': {
      const u = normalize(sub(shape.b, shape.a));
      const r = radial(toward, u);
      // Slanted side normal: radial tilted by the cone half-angle.
      const h = length(sub(shape.b, shape.a));
      const slope = h > 0 ? (shape.radiusA - shape.radiusB) / h : 0;
      return [u, r, normalize(add(r, scale(u, slope)))];
    }
    case 'capsule': {
      const u = normalize(sub(shape.b, shape.a));
      return [u, radial(toward, u)];
    }
    case 'sphere': return [];
  }
}

function radial(d: Vec3, u: Vec3): Vec3 {
  const along = dot(d, u);
  return normalize([d[0] - along * u[0], d[1] - along * u[1], d[2] - along * u[2]]);
}

/**
 * Lower bound on the signed distance of two overlapping convex shapes: for every unit axis n,
 * min_{b∈B} n·b − max_{a∈A} n·a ≤ signed distance (the penetration depth is the minimum overlap over
 * all directions). The bound is maximised over the shapes' face normals and axes, the centre line,
 * their cross products and the world axes. A value near 0 identifies touching contact; a negative
 * value bounds the penetration depth from above.
 */
export function axisSeparationBound(A: ConvexShape, B: ConvexShape): number {
  const cA = coreCenter(A), cB = coreCenter(B);
  const centre = sub(cB, cA);
  const axesA = shapeAxes(A, centre), axesB = shapeAxes(B, scale(centre, -1));
  const candidates: Vec3[] = [normalize(centre), [1, 0, 0], [0, 1, 0], [0, 0, 1], ...axesA, ...axesB];
  for (const a of axesA) for (const b of axesB) candidates.push(normalize(cross(a, b)));
  let best = Number.NEGATIVE_INFINITY;
  for (const axis of candidates) {
    if (dot(axis, axis) < 0.5) continue;
    for (const n of [axis, scale(axis, -1)]) {
      const gap = dot(support(B, scale(n, -1)), n) - dot(support(A, n), n);
      if (gap > best) best = gap;
    }
  }
  return best;
}

/**
 * Separating-axis test for two oriented boxes (Gottschalk, Lin, Manocha, "OBBTree", SIGGRAPH 1996;
 * Ericson §4.4.1). Returns the largest projected gap over the 15 candidate axes: positive values are
 * a lower bound on the separation distance, a negative value is the minimum overlap, i.e. the
 * penetration depth along the best separating direction.
 */
export function boxBoxSeparation(A: BoxShape, B: BoxShape): number {
  const axes: Vec3[] = [...A.axes, ...B.axes];
  for (const a of A.axes) for (const b of B.axes) {
    const c = cross(a, b);
    const n = length(c);
    if (n > 1e-9) axes.push(scale(c, 1 / n));
  }
  const delta = sub(B.center, A.center);
  let best = Number.NEGATIVE_INFINITY;
  for (const axis of axes) {
    const ra = A.half[0] * Math.abs(dot(A.axes[0], axis)) + A.half[1] * Math.abs(dot(A.axes[1], axis))
      + A.half[2] * Math.abs(dot(A.axes[2], axis));
    const rb = B.half[0] * Math.abs(dot(B.axes[0], axis)) + B.half[1] * Math.abs(dot(B.axes[1], axis))
      + B.half[2] * Math.abs(dot(B.axes[2], axis));
    best = Math.max(best, Math.abs(dot(delta, axis)) - ra - rb);
  }
  return best;
}
