import { getObstacles, CollisionObstacle } from './Collision';
import { environmentBodies } from '../collision/CollisionChecker';
import { shapeDistance } from '../collision/Gjk';
import { RobotConfig, tableCenter } from './RobotConfig';
import { TARGET_SETTINGS } from './TargetSettings';
import { UnitSettings } from './Units';
import { maxReach } from '../kinematics/InverseKinematics';
import { WorkspaceSamples } from '../kinematics/WorkspaceSampler';
import { Vec3 } from '../kinematics/Transformation';

export interface TargetValidationContext {
  config: RobotConfig;
  workspace?: WorkspaceSamples | null;
  units?: UnitSettings;
}

export interface TargetValidationResult {
  accepted: boolean;
  reasons: string[];
  notes: string[];
  placement: 'on-table' | 'in-air';
}

export interface TargetPreset {
  id: string;
  label: string;
  position: Vec3;
}

export interface TargetError {
  delta: Vec3;
  magnitude: number;
}

const lengthLabel = (metres: number, units?: UnitSettings): string => {
  const value = units ? units.toDisplay(metres) : metres * 1000;
  const decimals = units ? units.decimals : 0;
  const label = units ? units.label : 'mm';
  return `${value.toFixed(decimals)} ${label}`;
};

function hasWorkspaceSampleWithin(workspace: WorkspaceSamples, p: Vec3, distance: number): boolean {
  for (let i = 0; i < workspace.count; i++) {
    const dx = workspace.points[3 * i] - p[0];
    const dy = workspace.points[3 * i + 1] - p[1];
    const dz = workspace.points[3 * i + 2] - p[2];
    if (dx * dx + dy * dy + dz * dz <= distance * distance) return true;
  }
  return false;
}

function checkObstacles(p: Vec3, radius: number, obstacles: readonly CollisionObstacle[], units?: UnitSettings): string[] {
  const reasons: string[] = [];
  const ball = { kind: 'sphere' as const, center: p, radius };
  for (const obstacle of environmentBodies(obstacles)) {
    if (!obstacle.shape) {
      if (p[2] - radius < obstacle.planeZ! - 1e-9) {
        reasons.push(`Floor collision: the ball bottom must stay at or above ${lengthLabel(obstacle.planeZ!, units)}.`);
      }
    } else if (shapeDistance(ball, obstacle.shape).distance < -1e-9) {
      reasons.push(`${obstacle.name} collision: the ball must clear the obstacle (radius ${lengthLabel(radius, units)}).`);
    }
  }
  return reasons;
}

export function validateTargetPosition(
  p: Vec3,
  radius: number,
  ctx: TargetValidationContext,
): TargetValidationResult {
  const reasons: string[] = [];
  const notes: string[] = [];
  const { config, units } = ctx;
  const { table, mount } = config.environment;
  const [cx, cy] = tableCenter(table, mount);
  const onTopPlane = Number.isFinite(p[2]) && Math.abs(p[2] - radius) < 1e-8;
  const onTable = onTopPlane &&
    Math.abs(p[0] - cx) <= table.depth / 2 &&
    Math.abs(p[1] - cy) <= table.width / 2;
  const placement = onTable ? 'on-table' : 'in-air';
  const { minRadius, maxRadius } = config.target;

  if (!p.every(Number.isFinite)) {
    reasons.push('Target position must contain only finite coordinates.');
  }
  if (!Number.isFinite(radius)) {
    reasons.push('Target radius must be finite.');
  } else if (radius < minRadius || radius > maxRadius) {
    reasons.push(`Target radius must be between ${lengthLabel(minRadius, units)} and ${lengthLabel(maxRadius, units)}.`);
  }
  if (!p.every(Number.isFinite) || !Number.isFinite(radius) || radius <= 0) {
    return { accepted: false, reasons, notes, placement };
  }

  const reach = maxReach(config.dh);
  const surfaceDistance = Math.hypot(p[0], p[1], p[2]) - radius;
  if (surfaceDistance > reach) {
    reasons.push(`Reach limit violated: the ball surface is ${lengthLabel(surfaceDistance, units)} from the base; maximum is ${lengthLabel(reach, units)}.`);
  }

  // The Target Ball is a goal marker, not a robot part. The collection bin (added after the target
  // presets) overlaps the existing "Left pick zone" preset, so the marker is validated against the
  // table, legs, rails, floor and fixture objects only. Robot motion is always checked against the bin.
  const markerObstacles = getObstacles(config).filter((obstacle) => !obstacle.name.startsWith('collection bin '));
  reasons.push(...checkObstacles(p, radius, markerObstacles, units));
  const baseHeight = config.visual.baseHeight;
  const baseRadius = config.visual.baseRadius + radius;
  const verticalOverlap = p[2] - radius < baseHeight && p[2] + radius > 0;
  if (verticalOverlap && Math.hypot(p[0], p[1]) < baseRadius - 1e-9) {
    reasons.push(`Robot base keep-out violated: centre radius must be at least ${lengthLabel(baseRadius, units)} from the base axis.`);
  }

  if (ctx.workspace) {
    const { bounds, voxelSize } = ctx.workspace;
    if (p.some((value, i) => value < bounds.min[i] || value > bounds.max[i])) {
      notes.push('Target is outside the sampled-workspace box.');
    } else if (!hasWorkspaceSampleWithin(ctx.workspace, p, voxelSize)) {
      notes.push(`No sampled workspace point is within one voxel (${lengthLabel(voxelSize, units)}).`);
    }
  }
  notes.push('Inside geometric limits does not mean reachable — run IK.');
  return { accepted: reasons.length === 0, reasons, notes, placement };
}

export function presetPositions(config: RobotConfig, radius = config.target.defaultRadius): TargetPreset[] {
  const { table, mount } = config.environment;
  const [cx, cy] = tableCenter(table, mount);
  const inset = TARGET_SETTINGS.tablePresetInset + radius;
  const halfX = table.depth / 2 - inset;
  const halfY = table.width / 2 - inset;
  const minX = cx - halfX, maxX = cx + halfX;
  const minY = cy - halfY, maxY = cy + halfY;
  const within = (value: number, min: number, max: number): number => Math.max(min, Math.min(max, value));
  const frontX = within(TARGET_SETTINGS.frontCentreX, minX, maxX);
  const frontY = within(0, minY, maxY);
  const sideY = (side: number): number => within(side * TARGET_SETTINGS.sideZoneY, minY, maxY);
  const nearX = within(TARGET_SETTINGS.nearZoneX, minX, maxX);
  const nearY = (side: number): number => within(side * TARGET_SETTINGS.nearZoneY, minY, maxY);
  const restingZ = radius;
  const aboveBaseZ = config.visual.baseHeight + radius + TARGET_SETTINGS.aboveBaseClearance;

  return [
    { id: 'front', label: 'Front centre', position: [frontX, frontY, restingZ] },
    { id: 'left-pick-zone', label: 'Left pick zone', position: [frontX, sideY(1), restingZ] },
    { id: 'right-place-zone', label: 'Right place zone', position: [frontX, sideY(-1), restingZ] },
    { id: 'near-left', label: 'Near left', position: [nearX, nearY(1), restingZ] },
    { id: 'near-right', label: 'Near right', position: [nearX, nearY(-1), restingZ] },
    { id: 'corner-front-left', label: 'Front-left corner', position: [maxX, maxY, restingZ] },
    { id: 'corner-front-right', label: 'Front-right corner', position: [maxX, minY, restingZ] },
    { id: 'corner-back-left', label: 'Back-left corner', position: [minX, maxY, restingZ] },
    { id: 'corner-back-right', label: 'Back-right corner', position: [minX, minY, restingZ] },
    { id: 'table-centre', label: 'Above table centre', position: [cx, cy, config.visual.baseHeight + radius + TARGET_SETTINGS.tableSurfaceClearance] },
    { id: 'front-edge', label: 'Front-edge midpoint', position: [cx + table.depth / 2 - inset, cy, restingZ] },
    { id: 'above-base', label: 'Above base', position: [0, 0, aboveBaseZ] },
  ];
}

export function computeTargetError(tcp: Vec3, target: Vec3): TargetError {
  const delta: Vec3 = [target[0] - tcp[0], target[1] - tcp[1], target[2] - tcp[2]];
  return { delta, magnitude: Math.hypot(delta[0], delta[1], delta[2]) };
}
