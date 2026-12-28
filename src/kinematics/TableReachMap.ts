import { collisionBodies, collides, getObstacles } from '../core/Collision';
import { defaultIKOptions, solveIK } from './InverseKinematics';

export type TableReachMapConfig = Parameters<typeof getObstacles>[0];
export type TableReachMapApproach = 'any' | 'down';

export interface TableReachMapOptions {
  spacing?: number;
  approach?: TableReachMapApproach;
  z?: number;
}
export type TableReachMapPoint = readonly [x: number, y: number, z: number];

export interface TableReachMapCell {
  x: number;
  y: number;
  solved: boolean;
}

export interface TableReachMapResult {
  cells: TableReachMapCell[];
  coverage: number;
  maximumSolvedRadius: number;
}

export interface ReachMapProgress {
  processed: number;
  total: number;
  done: boolean;
  result: TableReachMapResult | null;
}

export const TABLE_REACH_MAP_DEFAULTS = {
  spacing: 0.05,
  approach: 'any' as const,
  z: 0.02,
  comparisonSpacing: 0.1,
  chunkSize: 25,
};

interface AxisBin { center: number; low: number; high: number }

function axisBins(min: number, max: number, spacing: number): AxisBin[] {
  const first = Math.ceil((min - Number.EPSILON) / spacing) * spacing;
  const last = Math.floor((max + Number.EPSILON) / spacing) * spacing;
  const centers: number[] = [];
  for (let value = first; value <= last + spacing * 1e-10; value += spacing) {
    centers.push(Math.min(max, Math.max(min, value)));
  }
  if (centers.length === 0) centers.push((min + max) / 2);

  return centers.map((center, i) => ({
    center,
    low: i === 0 ? min : (centers[i - 1] + center) / 2,
    high: i === centers.length - 1 ? max : (center + centers[i + 1]) / 2,
  }));
}

function copyConfig(config: TableReachMapConfig): TableReachMapConfig {
  return JSON.parse(JSON.stringify(config)) as TableReachMapConfig;
}

function isCollisionFreeSolution(
  config: TableReachMapConfig,
  obstacles: ReturnType<typeof getObstacles>,
  q: readonly number[],
): boolean {
  return !collides(collisionBodies(config, q), obstacles).colliding;
}

function solvePoint(
  config: TableReachMapConfig,
  obstacles: ReturnType<typeof getObstacles>,
  x: number,
  y: number,
  z: number,
  approach: TableReachMapApproach,
  seed: number,
): boolean {
  const yaws = approach === 'down' ? [0, Math.PI / 2] : [0];
  for (const yaw of yaws) {
    const result = solveIK(
      config.dh,
      config.limits,
      { position: [x, y, z], rpy: { roll: approach === 'down' ? Math.PI : 0, pitch: 0, yaw } },
      config.homeAngles,
      {
        ...defaultIKOptions(),
        mode: approach === 'down' ? 'pose' : 'position',
        randomSeeds: 4,
        randomSeed: seed,
        extraSeeds: [config.homeAngles],
      },
    );
    if (result.status === 'converged' && result.solutions.some((solution) =>
      isCollisionFreeSolution(config, obstacles, solution.q))) return true;
  }
  return false;
}

/** Tests one point with the same IK and collision rules used by the tabletop grid. */
export function isReachMapPointSolved(
  sourceConfig: TableReachMapConfig,
  point: TableReachMapPoint,
  approach: TableReachMapApproach = TABLE_REACH_MAP_DEFAULTS.approach,
): boolean {
  if (!point.every(Number.isFinite)) throw new Error('Reach-map point coordinates must be finite.');
  if (approach !== 'any' && approach !== 'down') throw new Error('Reach-map approach must be any or down.');
  const config = copyConfig(sourceConfig);
  return solvePoint(config, getObstacles(config), point[0], point[1], point[2], approach, 12345);
}

/** Creates an incremental map job so callers can process a bounded number of points per frame. */
export function createTableReachMapTask(
  sourceConfig: TableReachMapConfig,
  options: TableReachMapOptions = {},
): { total: number; step: (count: number) => ReachMapProgress; cancel: () => void } {
  const spacing = options.spacing ?? TABLE_REACH_MAP_DEFAULTS.spacing;
  const approach = options.approach ?? TABLE_REACH_MAP_DEFAULTS.approach;
  const z = options.z ?? TABLE_REACH_MAP_DEFAULTS.z;
  if (!Number.isFinite(spacing) || spacing <= 0) throw new Error('Reach-map spacing must be finite and positive.');
  if (!Number.isFinite(z)) throw new Error('Reach-map height must be finite.');
  if (approach !== 'any' && approach !== 'down') throw new Error('Reach-map approach must be any or down.');

  const config = copyConfig(sourceConfig);
  const { table, mount } = config.environment;
  const [cx, cy] = [table.depth / 2 - mount.backInset, -mount.lateral];
  const xBins = axisBins(cx - table.depth / 2, cx + table.depth / 2, spacing);
  const yBins = axisBins(cy - table.width / 2, cy + table.width / 2, spacing);
  const total = xBins.length * yBins.length;
  const obstacles = getObstacles(config);
  const cells: TableReachMapCell[] = [];
  const totalArea = table.depth * table.width;
  let solvedArea = 0;
  let maximumSolvedRadius = 0;
  let processed = 0;
  let cancelled = false;
  let finalResult: TableReachMapResult | null = null;

  const step = (count: number): ReachMapProgress => {
    if (!Number.isInteger(count) || count <= 0) throw new Error('Reach-map chunk size must be a positive integer.');
    const end = cancelled ? processed : Math.min(total, processed + count);
    while (processed < end) {
      const index = processed++;
      const xBin = xBins[index % xBins.length];
      const yBin = yBins[Math.floor(index / xBins.length)];
      const x = xBin.center, y = yBin.center;
      const solved = solvePoint(config, obstacles, x, y, z, approach, 12345 + index);
      cells.push({ x, y, solved });
      if (solved) {
        solvedArea += (xBin.high - xBin.low) * (yBin.high - yBin.low);
        maximumSolvedRadius = Math.max(maximumSolvedRadius, Math.hypot(x, y));
      }
    }

    const done = cancelled || processed === total;
    if (done && !finalResult) {
      finalResult = {
        cells: [...cells],
        coverage: totalArea === 0 ? 0 : (100 * solvedArea) / totalArea,
        maximumSolvedRadius,
      };
    }
    return { processed, total, done, result: done ? finalResult : null };
  };

  return {
    total,
    step,
    cancel: () => { cancelled = true; },
  };
}

/** Synchronous convenience API; the viewport uses createTableReachMapTask for frame-sized chunks. */
export function computeReachMap(
  config: TableReachMapConfig,
  options: TableReachMapOptions = {},
): TableReachMapResult {
  const task = createTableReachMapTask(config, options);
  return task.step(task.total).result!;
}
