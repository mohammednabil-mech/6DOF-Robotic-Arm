import { Quaternion, quaternionToRotationMatrix, rotationMatrixToQuaternion, slerp } from '../kinematics/Quaternion';
import { Mat3, Vec3, cross3, dot3, norm3, rpyToRotation, scale3, sub3 } from '../kinematics/Transformation';

export type CartesianOrientationMode = 'hold' | 'interpolate' | 'tangent' | 'free';
export type CartesianSegmentKind = 'line' | 'arc';

export interface CartesianPose {
  position: Vec3;
  rotation: Mat3;
}

export interface CartesianSegment {
  kind: CartesianSegmentKind;
  label: string;
  startDistance: number;
  length: number;
  start: Vec3;
  end: Vec3;
}

export interface CartesianPathOptions {
  orientationMode?: CartesianOrientationMode;
  startRotation?: Mat3;
  endRotation?: Mat3;
  currentPose?: CartesianPose;
  includeLeadIn?: boolean;
  leadInThreshold?: number;
}

export interface ArcOptions extends CartesianPathOptions {
  fullCircle?: boolean;
}

interface LineGeometry {
  kind: 'line';
  label: string;
  startDistance: number;
  length: number;
  start: Vec3;
  end: Vec3;
  tangent: Vec3;
}

interface ArcGeometry {
  kind: 'arc';
  label: string;
  startDistance: number;
  length: number;
  start: Vec3;
  end: Vec3;
  center: Vec3;
  radius: number;
  normal: Vec3;
  radial: Vec3;
  sweep: number;
}

type SegmentGeometry = LineGeometry | ArcGeometry;

const TWO_PI = 2 * Math.PI;
const GEOMETRY_EPSILON = 1e-10;
export const DEFAULT_LEAD_IN_THRESHOLD = 0.001;

function assertPoint(point: readonly number[], label: string): asserts point is Vec3 {
  if (point.length !== 3 || point.some((value) => !Number.isFinite(value))) {
    throw new RangeError(`${label} must contain three finite coordinates.`);
  }
}

function cloneRotation(rotation: Mat3): Mat3 {
  if (rotation.length !== 3 || rotation.some((row) => row.length !== 3 || row.some((value) => !Number.isFinite(value)))) {
    throw new RangeError('Rotation must be a finite 3×3 matrix.');
  }
  return rotation.map((row) => [...row]);
}

function unit(vector: Vec3): Vec3 {
  const magnitude = norm3(vector);
  if (magnitude <= GEOMETRY_EPSILON) throw new RangeError('Cannot normalize a zero-length direction.');
  return scale3(vector, 1 / magnitude);
}

function distance(a: Vec3, b: Vec3): number {
  return norm3(sub3(a, b));
}

function positiveAngle(angle: number): number {
  return ((angle % TWO_PI) + TWO_PI) % TWO_PI;
}

function lineGeometry(start: Vec3, end: Vec3, label: string, startDistance: number): LineGeometry {
  const delta = sub3(end, start);
  const length = norm3(delta);
  if (length <= GEOMETRY_EPSILON) throw new RangeError('Line endpoints must have nonzero separation.');
  return {
    kind: 'line', label, startDistance, length,
    start: [...start], end: [...end], tangent: scale3(delta, 1 / length),
  };
}

function arcGeometry(start: Vec3, via: Vec3, end: Vec3, fullCircle: boolean, startDistance: number): ArcGeometry {
  const u = sub3(via, start);
  const v = sub3(end, start);
  const normalRaw = cross3(u, v);
  const normalMagnitude = norm3(normalRaw);
  if (distance(start, via) <= GEOMETRY_EPSILON ||
      distance(via, end) <= GEOMETRY_EPSILON ||
      distance(start, end) <= GEOMETRY_EPSILON ||
      normalMagnitude <= GEOMETRY_EPSILON) {
    throw new RangeError('Arc points must be distinct and non-collinear.');
  }

  const normal = scale3(normalRaw, 1 / normalMagnitude);
  const centerOffset = scale3(
    cross3(v, normal).map((value, i) => value * dot3(u, u) - cross3(u, normal)[i] * dot3(v, v)) as Vec3,
    1 / (2 * normalMagnitude),
  );
  const center: Vec3 = [
    start[0] + centerOffset[0],
    start[1] + centerOffset[1],
    start[2] + centerOffset[2],
  ];
  const radialVector = sub3(start, center);
  const radius = norm3(radialVector);
  if (!Number.isFinite(radius) || radius <= GEOMETRY_EPSILON) throw new RangeError('Arc radius must be positive and finite.');
  const radial = scale3(radialVector, 1 / radius);
  const inPlaneY = cross3(normal, radial);
  const angleOf = (point: Vec3): number => {
    const offset = sub3(point, center);
    return positiveAngle(Math.atan2(dot3(offset, inPlaneY), dot3(offset, radial)));
  };
  const viaAngle = angleOf(via);
  const endAngle = angleOf(end);
  const sweep = fullCircle
    ? TWO_PI
    : viaAngle <= endAngle + GEOMETRY_EPSILON ? endAngle : endAngle - TWO_PI;
  const length = Math.abs(sweep) * radius;
  if (!Number.isFinite(length) || length <= GEOMETRY_EPSILON) throw new RangeError('Arc length must be positive and finite.');
  return {
    kind: 'arc', label: fullCircle ? 'Circle' : 'Arc', startDistance, length,
    start: [...start], end: fullCircle ? [...start] : [...end],
    center, radius, normal, radial, sweep,
  };
}

function positionOn(segment: SegmentGeometry, distanceOnSegment: number): Vec3 {
  const t = Math.max(0, Math.min(segment.length, distanceOnSegment));
  if (t <= 0) return [...segment.start];
  if (t >= segment.length) return [...segment.end];
  if (segment.kind === 'line') {
    return [
      segment.start[0] + segment.tangent[0] * t,
      segment.start[1] + segment.tangent[1] * t,
      segment.start[2] + segment.tangent[2] * t,
    ];
  }
  const angle = t / segment.radius * Math.sign(segment.sweep);
  const c = Math.cos(angle), s = Math.sin(angle);
  return [
    segment.center[0] + segment.radius * (segment.radial[0] * c + cross3(segment.normal, segment.radial)[0] * s),
    segment.center[1] + segment.radius * (segment.radial[1] * c + cross3(segment.normal, segment.radial)[1] * s),
    segment.center[2] + segment.radius * (segment.radial[2] * c + cross3(segment.normal, segment.radial)[2] * s),
  ];
}

function tangentOn(segment: SegmentGeometry, distanceOnSegment: number): Vec3 {
  if (segment.kind === 'line') return [...segment.tangent];
  const angle = distanceOnSegment / segment.radius * Math.sign(segment.sweep);
  const radialTangent = cross3(segment.normal, segment.radial);
  return unit(scale3([
    -segment.radial[0] * Math.sin(angle) + radialTangent[0] * Math.cos(angle),
    -segment.radial[1] * Math.sin(angle) + radialTangent[1] * Math.cos(angle),
    -segment.radial[2] * Math.sin(angle) + radialTangent[2] * Math.cos(angle),
  ], Math.sign(segment.sweep)));
}

function tangentRotation(tangent: Vec3, normal: Vec3): Mat3 {
  const x = unit(tangent);
  const z = unit(sub3(normal, scale3(x, dot3(normal, x))));
  const y = unit(cross3(z, x));
  const actualZ = unit(cross3(x, y));
  return [
    [x[0], y[0], actualZ[0]],
    [x[1], y[1], actualZ[1]],
    [x[2], y[2], actualZ[2]],
  ];
}

export class CartesianPath {
  readonly segments: CartesianSegment[];
  readonly totalLength: number;
  readonly orientationMode: CartesianOrientationMode;
  readonly leadInLength: number;
  private readonly geometry: SegmentGeometry[];
  private readonly startQuaternion: Quaternion;
  private readonly endQuaternion: Quaternion;
  private readonly leadInStartQuaternion: Quaternion | null;
  private readonly firstArc: ArcGeometry | null;
  private readonly mainLength: number;

  constructor(
    segments: SegmentGeometry[],
    orientationMode: CartesianOrientationMode,
    startRotation: Mat3,
    endRotation: Mat3,
    leadInLength: number,
    leadInStartRotation: Mat3 | null,
  ) {
    if (!segments.length || segments.some((segment) => !Number.isFinite(segment.length) || segment.length <= 0)) {
      throw new RangeError('Cartesian path must contain positive-length segments.');
    }
    if (orientationMode === 'tangent' && !segments.some((segment) => segment.kind === 'arc')) {
      throw new RangeError('Tangent orientation is available only for arc paths.');
    }
    this.geometry = segments;
    this.orientationMode = orientationMode;
    this.leadInLength = leadInLength;
    this.totalLength = segments.reduce((sum, segment) => sum + segment.length, 0);
    this.mainLength = this.totalLength - leadInLength;
    this.startQuaternion = rotationMatrixToQuaternion(startRotation);
    this.endQuaternion = rotationMatrixToQuaternion(endRotation);
    this.leadInStartQuaternion = leadInStartRotation ? rotationMatrixToQuaternion(leadInStartRotation) : null;
    this.firstArc = segments.find((segment): segment is ArcGeometry => segment.kind === 'arc') ?? null;
    let startDistance = 0;
    this.segments = segments.map((segment) => {
      const descriptor = {
        kind: segment.kind,
        label: segment.label,
        startDistance,
        length: segment.length,
        start: [...segment.start] as Vec3,
        end: [...segment.end] as Vec3,
      };
      startDistance += segment.length;
      return descriptor;
    });
  }

  positionAt(distanceAlongPath: number): Vec3 {
    const { segment, localDistance } = this.segmentAt(distanceAlongPath);
    return positionOn(segment, localDistance);
  }

  poseAt(distanceAlongPath: number): CartesianPose {
    const s = Math.max(0, Math.min(this.totalLength, distanceAlongPath));
    const { segment, localDistance } = this.segmentAt(s);
    const position = positionOn(segment, localDistance);
    let rotation: Mat3;
    if (s < this.leadInLength && this.leadInStartQuaternion && this.orientationMode === 'tangent' && this.firstArc) {
      const target = rotationMatrixToQuaternion(tangentRotation(tangentOn(this.firstArc, 0), this.firstArc.normal));
      rotation = quaternionToRotationMatrix(slerp(this.leadInStartQuaternion, target, s / this.leadInLength));
    } else if (s < this.leadInLength && this.leadInStartQuaternion) {
      const amount = this.leadInLength > 0 ? s / this.leadInLength : 1;
      rotation = quaternionToRotationMatrix(slerp(this.leadInStartQuaternion, this.startQuaternion, amount));
    } else if (this.orientationMode === 'interpolate') {
      const mainS = Math.max(0, s - this.leadInLength);
      rotation = quaternionToRotationMatrix(slerp(this.startQuaternion, this.endQuaternion, this.mainLength > 0 ? mainS / this.mainLength : 1));
    } else if (this.orientationMode === 'tangent' && this.firstArc) {
      const arc = segment.kind === 'arc' ? segment : this.firstArc;
      const arcDistance = segment.kind === 'arc' ? localDistance : 0;
      rotation = tangentRotation(tangentOn(arc, arcDistance), arc.normal);
      if (s < this.leadInLength && this.leadInStartQuaternion) {
        const target = rotationMatrixToQuaternion(rotation);
        rotation = quaternionToRotationMatrix(slerp(this.leadInStartQuaternion, target, s / this.leadInLength));
      }
    } else {
      rotation = quaternionToRotationMatrix(this.startQuaternion);
    }
    return { position, rotation };
  }

  private segmentAt(distanceAlongPath: number): { segment: SegmentGeometry; localDistance: number } {
    const s = Math.max(0, Math.min(this.totalLength, distanceAlongPath));
    let segment = this.geometry[this.geometry.length - 1];
    for (const candidate of this.geometry) {
      if (s <= candidate.startDistance + candidate.length) {
        segment = candidate;
        break;
      }
    }
    return { segment, localDistance: s - segment.startDistance };
  }
}

function addLeadIn(
  main: SegmentGeometry[],
  options: CartesianPathOptions,
  startRotation: Mat3,
): { segments: SegmentGeometry[]; length: number; startRotation: Mat3; leadInRotation: Mat3 | null } {
  const threshold = options.leadInThreshold ?? DEFAULT_LEAD_IN_THRESHOLD;
  if (!Number.isFinite(threshold) || threshold < 0) throw new RangeError('Lead-in threshold must be finite and nonnegative.');
  const pathStart = main[0].start;
  const current = options.currentPose;
  const leadLength = current && options.includeLeadIn !== false ? distance(current.position, pathStart) : 0;
  if (!current || leadLength <= threshold) {
    return { segments: main, length: 0, startRotation, leadInRotation: null };
  }
  assertPoint(current.position, 'Current TCP position');
  const leadIn = lineGeometry(current.position, pathStart, 'Lead-in', 0);
  const shifted = main.map((segment) => ({ ...segment, startDistance: segment.startDistance + leadLength })) as SegmentGeometry[];
  return {
    segments: [leadIn, ...shifted],
    length: leadLength,
    startRotation,
    leadInRotation: cloneRotation(current.rotation),
  };
}

export function createLinePath(
  start: Vec3,
  end: Vec3,
  options: CartesianPathOptions = {},
): CartesianPath {
  assertPoint(start, 'Line start');
  assertPoint(end, 'Line end');
  const orientationMode = options.orientationMode ?? 'hold';
  if (orientationMode === 'tangent') throw new RangeError('Tangent orientation is available only for arc paths.');
  const startRotation = cloneRotation(options.startRotation ?? rpyToRotation({ roll: 0, pitch: 0, yaw: 0 }));
  const endRotation = cloneRotation(options.endRotation ?? startRotation);
  const main = [lineGeometry(start, end, 'Line', 0)];
  const result = addLeadIn(main, options, startRotation);
  return new CartesianPath(result.segments, orientationMode, startRotation, endRotation, result.length, result.leadInRotation);
}

export function createArcPath(
  start: Vec3,
  via: Vec3,
  end: Vec3,
  options: ArcOptions = {},
): CartesianPath {
  assertPoint(start, 'Arc start');
  assertPoint(via, 'Arc via');
  assertPoint(end, 'Arc end');
  const orientationMode = options.orientationMode ?? 'hold';
  const startRotation = cloneRotation(options.startRotation ?? rpyToRotation({ roll: 0, pitch: 0, yaw: 0 }));
  const endRotation = cloneRotation(options.endRotation ?? startRotation);
  const main = [arcGeometry(start, via, end, options.fullCircle ?? false, 0)];
  const result = addLeadIn(main, options, startRotation);
  return new CartesianPath(result.segments, orientationMode, startRotation, endRotation, result.length, result.leadInRotation);
}

export function horizontalCirclePoints(
  center: Vec3,
  radius: number,
  startAngle = 0,
): { start: Vec3; via: Vec3; end: Vec3 } {
  assertPoint(center, 'Circle centre');
  if (!Number.isFinite(radius) || radius <= GEOMETRY_EPSILON || !Number.isFinite(startAngle)) {
    throw new RangeError('Circle radius must be positive and start angle finite.');
  }
  const point = (angle: number): Vec3 => [
    center[0] + radius * Math.cos(angle),
    center[1] + radius * Math.sin(angle),
    center[2],
  ];
  return {
    start: point(startAngle),
    via: point(startAngle + TWO_PI / 3),
    end: point(startAngle + 2 * TWO_PI / 3),
  };
}

export function createHorizontalCirclePath(
  center: Vec3,
  radius: number,
  options: CartesianPathOptions = {},
  startAngle = 0,
): CartesianPath {
  const points = horizontalCirclePoints(center, radius, startAngle);
  return createArcPath(points.start, points.via, points.end, { ...options, fullCircle: true });
}
