import { describe, expect, it } from 'vitest';
import { createDefaultConfig } from '../src/core/RobotConfig';
import { DHRow } from '../src/kinematics/DHParameters';
import { analyzePath, analyzeSingularity, demoPoses, isSphericalWrist, speedAmplification, velocityEllipsoid } from '../src/kinematics/Singularity';
import { forwardKinematics, geometricJacobian } from '../src/kinematics/ForwardKinematics';
import { determinant, jacobiEigenSymmetric, mulberry32 } from '../src/math/LinearAlgebra';

const config = createDefaultConfig();
const gram = (matrix: number[][]): number[][] =>
  matrix.map((row, i) => matrix.map((_, j) => row.reduce((sum, value, k) => sum + value * matrix[j][k], 0)));
const columnGram = (matrix: number[][]): number[][] =>
  matrix[0].map((_, i) => matrix[0].map((__, j) => matrix.reduce((sum, row) => sum + row[i] * row[j], 0)));
const vectorNorm = (vector: number[]) => Math.hypot(...vector);
const multiply = (matrix: number[][], vector: number[]) => matrix.map((row) => row.reduce((sum, value, i) => sum + value * vector[i], 0));
const percentile = (values: number[], p: number) => values[Math.min(values.length - 1, Math.floor(p * (values.length - 1)))];

describe('singularity analysis', () => {
  it('uses the row Gram matrices for linear and angular singular values', () => {
    const q = [0.31, -0.57, 0.82, -0.21, 0.63, 0.44];
    const analysis = analyzeSingularity(config.dh, q, config.singularity);
    const expectedLinear = jacobiEigenSymmetric(gram(analysis.Jv)).values.map((value) => Math.sqrt(Math.max(0, value)));
    const expectedAngular = jacobiEigenSymmetric(gram(analysis.Jw)).values.map((value) => Math.sqrt(Math.max(0, value)));
    analysis.linearSingularValues.forEach((value, i) => expect(value).toBeCloseTo(expectedLinear[i], 10));
    analysis.angularSingularValues.forEach((value, i) => expect(value).toBeCloseTo(expectedAngular[i], 10));
    expect(analysis.linearSingularValues).toHaveLength(3);
    expect(analysis.angularSingularValues).toHaveLength(3);
  });

  it('reports the square Jacobian determinant consistently with sqrt(det(J Jᵀ))', () => {
    const q = [-0.42, 0.73, -0.36, 0.81, -0.49, 0.22];
    const J = geometricJacobian(forwardKinematics(config.dh, q));
    const expected = Math.sqrt(Math.max(0, determinant(gram(J))));
    expect(analyzeSingularity(config.dh, q, config.singularity).determinant).toBeCloseTo(expected, 9);
  });

  it('bounds random unit joint velocities by the linear singular values', () => {
    const q = [0.2, -0.4, 0.75, 0.3, -0.62, 0.5];
    const analysis = analyzeSingularity(config.dh, q, config.singularity);
    const random = mulberry32(1234);
    for (let sample = 0; sample < 100; sample++) {
      const direction = Array.from({ length: 6 }, () => random() * 2 - 1);
      const unit = direction.map((value) => value / vectorNorm(direction));
      const speed = vectorNorm(multiply(analysis.Jv, unit));
      expect(speed).toBeLessThanOrEqual(analysis.linearSingularValues[0] + 1e-10);
    }
    const right = jacobiEigenSymmetric(columnGram(analysis.Jv)).vectors;
    for (let sample = 0; sample < 100; sample++) {
      const coefficients = Array.from({ length: 3 }, () => random() * 2 - 1);
      const norm = vectorNorm(coefficients);
      const unitInRowSpace = right.map((row) =>
        coefficients.reduce((sum, value, i) => sum + value * row[i], 0) / norm);
      const speed = vectorNorm(multiply(analysis.Jv, unitInRowSpace));
      expect(speed).toBeGreaterThanOrEqual(analysis.linearSingularValues[2] - 1e-10);
      expect(speed).toBeLessThanOrEqual(analysis.linearSingularValues[0] + 1e-10);
    }
  });

  it('returns an orthonormal linear ellipsoid with singular-value radii', () => {
    const q = [0.2, -0.4, 0.75, 0.3, -0.62, 0.5];
    const analysis = analyzeSingularity(config.dh, q, config.singularity);
    const ellipsoid = velocityEllipsoid(analysis.J, 'linear', [0.4, -0.2, 0.8]);
    const angularEllipsoid = velocityEllipsoid(analysis.J, 'angular');
    expect(ellipsoid.center).toEqual([0.4, -0.2, 0.8]);
    ellipsoid.radii.forEach((radius, i) => expect(radius).toBeCloseTo(analysis.linearSingularValues[i], 10));
    angularEllipsoid.radii.forEach((radius, i) => expect(radius).toBeCloseTo(analysis.angularSingularValues[i], 10));
    for (let i = 0; i < 3; i++) {
      expect(vectorNorm(ellipsoid.axes[i])).toBeCloseTo(1, 10);
      for (let j = 0; j < i; j++) {
        expect(ellipsoid.axes[i].reduce((sum, value, k) => sum + value * ellipsoid.axes[j][k], 0)).toBeCloseTo(0, 10);
      }
    }
  });

  it('calculates worst-direction pure-translation speed amplification', () => {
    const q = [0.2, -0.4, 0.75, 0.3, -0.62, 0.5];
    const analysis = analyzeSingularity(config.dh, q, config.singularity);
    expect(speedAmplification(analysis.Jv, 0.1)).toBeCloseTo(0.1 / analysis.linearSingularValues[2], 10);
    expect(speedAmplification([[1, 0, 0], [0, 1, 0], [0, 0, 0]], 0)).toBe(0);
    expect(speedAmplification([[1, 0, 0], [0, 1, 0], [0, 0, 0]], 0.1)).toBe(Infinity);
  });

  it('detects the spherical wrist and derives demos while reporting any limit violation', () => {
    expect(isSphericalWrist(config.dh, config.singularity.structureTolerance)).toBe(true);
    const demos = demoPoses(config.dh, config.limits, config.singularity);
    expect(demos).toHaveLength(4);
    for (const demo of demos) {
      expect(demo.achievable, demo.id).toBe(true);
      if (!demo.withinLimits) expect(demo.reason).toMatch(/joint limits/);
      const analysis = analyzeSingularity(config.dh, demo.q, config.singularity);
      expect(analysis.level, demo.id).toBe('singular');
      expect(analysis.types, demo.id).toContain(demo.type);
      if (demo.id === 'wrist') {
        const wristOnlyAngular = velocityEllipsoid(analysis.J.map((row) => row.slice(3, 6)), 'angular');
        expect(wristOnlyAngular.radii[2]).toBeLessThan(1e-8);
      }
    }
  });

  it('classifies home as safe and exposes generic fallback after a DH edit', () => {
    const home = analyzeSingularity(config.dh, config.homeAngles, config.singularity);
    expect(home.level).toBe('ok');
    const edited: DHRow[] = config.dh.map((row) => ({ ...row }));
    edited[4].a = 0.08;
    expect(isSphericalWrist(edited, config.singularity.structureTolerance)).toBe(false);
    const fallbackSettings = {
      ...config.singularity,
      thresholds: { ...config.singularity.thresholds, warningMuFull: 1, nearMuFull: 0.5, singularMuFull: 0.1 },
    };
    const fallback = analyzeSingularity(edited, [0, 0, 0, 0, 0, 0], fallbackSettings);
    expect(fallback.isSphericalWrist).toBe(false);
    expect(fallback.types).toContain('generic');
  });

  it('summarizes path minima and a complete muFull histogram', () => {
    const qs = [
      config.homeAngles,
      [0.2, -0.4, 0.75, 0.3, -0.62, 0.5],
      [0, 0, 0, 0, 0, 0],
    ];
    const result = analyzePath(config.dh, qs, config.singularity);
    const values = qs.map((q) => analyzeSingularity(config.dh, q, config.singularity).muFull);
    expect(result.minMu).toBe(Math.min(...values));
    expect(result.indexOfMin).toBe(values.indexOf(Math.min(...values)));
    expect(result.histogram.reduce((sum, value) => sum + value, 0)).toBe(qs.length);
    expect(() => analyzePath(config.dh, [], config.singularity)).toThrow(/at least one/);
  });

  it('calibrates thresholds over 5,000 deterministic in-limit poses', () => {
    const random = mulberry32(0x6d0f);
    const values: number[] = [];
    let warningCount = 0;
    for (let sample = 0; sample < 5000; sample++) {
      const q = config.limits.map((limit) => limit.min + random() * (limit.max - limit.min));
      const analysis = analyzeSingularity(config.dh, q, config.singularity);
      values.push(analysis.muFull);
      if (analysis.level !== 'ok') warningCount++;
    }
    values.sort((a, b) => a - b);
    const warningFraction = warningCount / values.length;
    console.info('[singularity calibration] muFull percentiles', {
      p01: percentile(values, 0.01),
      p05: percentile(values, 0.05),
      p25: percentile(values, 0.25),
      p50: percentile(values, 0.5),
      p95: percentile(values, 0.95),
      warningFraction,
    });
    expect(warningFraction).toBeLessThan(0.05);
    expect(analyzeSingularity(config.dh, config.homeAngles, config.singularity).level).toBe('ok');
  });
});
