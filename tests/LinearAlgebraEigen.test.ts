import { describe, expect, it } from 'vitest';
import { determinant, jacobiEigenSymmetric } from '../src/math/LinearAlgebra';

function assertEigenpairs(matrix: number[][], tolerance = 1e-10): void {
  const { values, vectors } = jacobiEigenSymmetric(matrix);
  expect(values).toEqual([...values].sort((a, b) => b - a));
  for (let column = 0; column < values.length; column++) {
    const vector = vectors.map((row) => row[column]);
    const norm = Math.hypot(...vector);
    expect(norm).toBeCloseTo(1, 10);
    const product = matrix.map((row) => row.reduce((sum, value, i) => sum + value * vector[i], 0));
    product.forEach((value, row) => expect(value).toBeCloseTo(values[column] * vector[row], 9));
  }
}

describe('small dense linear algebra', () => {
  it('finds known 3×3 eigenvalues and orthonormal eigenvectors', () => {
    const matrix = [[2, 1, 0], [1, 2, 0], [0, 0, 5]];
    const result = jacobiEigenSymmetric(matrix);
    expect(result.values).toEqual([5, 3, 1]);
    assertEigenpairs(matrix);
  });

  it('handles a symmetric 6×6 matrix', () => {
    const matrix = [
      [4, 1, 0, 0, 0, 0],
      [1, 4, 1, 0, 0, 0],
      [0, 1, 4, 1, 0, 0],
      [0, 0, 1, 4, 1, 0],
      [0, 0, 0, 1, 4, 1],
      [0, 0, 0, 0, 1, 4],
    ];
    assertEigenpairs(matrix);
  });

  it('computes determinants with row swaps and singular matrices', () => {
    expect(determinant([[0, 2, 1], [1, 0, 3], [4, 5, 6]])).toBeCloseTo(17, 12);
    expect(determinant([[1, 2], [2, 4]])).toBe(0);
    expect(determinant([[3]])).toBe(3);
  });

  it('rejects malformed or nonsymmetric eigenproblem inputs', () => {
    expect(() => jacobiEigenSymmetric([[1, 2], [0, 1]])).toThrow(/symmetric/);
    expect(() => determinant([[1, 2, 3], [4, 5, 6]])).toThrow(/square/);
  });
});
