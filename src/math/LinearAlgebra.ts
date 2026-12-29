/** Small dense linear-algebra helpers (row-major number[][]). */

/** Solve A x = b by Gaussian elimination with partial pivoting. Returns null if singular. */
export function solveLinear(A: number[][], b: number[]): number[] | null {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    let max = Math.abs(M[c][c]);
    for (let r = c + 1; r < n; r++) {
      const v = Math.abs(M[r][c]);
      if (v > max) { max = v; p = r; }
    }
    if (max < 1e-14) return null;
    if (p !== c) { const t = M[p]; M[p] = M[c]; M[c] = t; }
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      if (f === 0) continue;
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array<number>(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    let s = M[i][n];
    for (let k = i + 1; k < n; k++) s -= M[i][k] * x[k];
    x[i] = s / M[i][i];
  }
  return x;
}

export interface SymmetricEigenResult {
  /** Eigenvalues in descending order. */
  values: number[];
  /** Row-major matrix whose columns are the corresponding unit eigenvectors. */
  vectors: number[][];
}

function squareMatrixCopy(A: readonly (readonly number[])[], name: string): number[][] {
  const n = A.length;
  if (n === 0 || A.some((row) => row.length !== n)) throw new RangeError(`${name} must be a nonempty square matrix.`);
  if (A.some((row) => row.some((value) => !Number.isFinite(value)))) {
    throw new TypeError(`${name} must contain only finite numbers.`);
  }
  return A.map((row) => [...row]);
}

/** Jacobi eigensolver for small real symmetric matrices; eigenvectors are returned as columns. */
export function jacobiEigenSymmetric(A: readonly (readonly number[])[]): SymmetricEigenResult {
  const M = squareMatrixCopy(A, 'A');
  const n = M.length;
  let scale = 0;
  for (const row of M) for (const value of row) scale = Math.max(scale, Math.abs(value));
  for (let r = 0; r < n; r++) for (let c = r + 1; c < n; c++) {
    if (Math.abs(M[r][c] - M[c][r]) > 1e-12 * Math.max(1, scale)) throw new TypeError('A must be symmetric.');
  }
  const vectors: number[][] = Array.from({ length: n }, (_, r) =>
    Array.from({ length: n }, (_, c) => (r === c ? 1 : 0)));
  const tolerance = Number.EPSILON * Math.max(1, scale) * n * 8;
  const maxIterations = n * n * 100;

  for (let iteration = 0; iteration < maxIterations; iteration++) {
    let p = 0, q = 0, largest = 0;
    for (let r = 0; r < n; r++) {
      for (let c = r + 1; c < n; c++) {
        if (Math.abs(M[r][c]) > largest) {
          largest = Math.abs(M[r][c]);
          p = r;
          q = c;
        }
      }
    }
    if (largest <= tolerance) {
      const order = Array.from({ length: n }, (_, i) => i).sort((a, b) => M[b][b] - M[a][a]);
      return {
        values: order.map((i) => M[i][i]),
        vectors: Array.from({ length: n }, (_, r) => order.map((i) => vectors[r][i])),
      };
    }

    const apq = M[p][q];
    const tau = (M[q][q] - M[p][p]) / (2 * apq);
    const sign = tau >= 0 ? 1 : -1;
    const t = sign / (Math.abs(tau) + Math.sqrt(1 + tau * tau));
    const c = 1 / Math.sqrt(1 + t * t);
    const s = t * c;
    const app = M[p][p], aqq = M[q][q];
    M[p][p] = app - t * apq;
    M[q][q] = aqq + t * apq;
    M[p][q] = 0;
    M[q][p] = 0;

    for (let k = 0; k < n; k++) {
      if (k !== p && k !== q) {
        const akp = M[k][p], akq = M[k][q];
        M[k][p] = c * akp - s * akq;
        M[p][k] = M[k][p];
        M[k][q] = s * akp + c * akq;
        M[q][k] = M[k][q];
      }
      const vkp = vectors[k][p], vkq = vectors[k][q];
      vectors[k][p] = c * vkp - s * vkq;
      vectors[k][q] = s * vkp + c * vkq;
    }
  }
  throw new Error('Jacobi eigensolver did not converge.');
}

/** Determinant by LU factorisation with partial pivoting. */
export function determinant(A: readonly (readonly number[])[]): number {
  const M = squareMatrixCopy(A, 'A');
  const n = M.length;
  let sign = 1;
  let result = 1;
  for (let c = 0; c < n; c++) {
    let pivot = c;
    for (let r = c + 1; r < n; r++) {
      if (Math.abs(M[r][c]) > Math.abs(M[pivot][c])) pivot = r;
    }
    if (M[pivot][c] === 0) return 0;
    if (pivot !== c) {
      [M[pivot], M[c]] = [M[c], M[pivot]];
      sign = -sign;
    }
    const diagonal = M[c][c];
    result *= diagonal;
    for (let r = c + 1; r < n; r++) {
      const factor = M[r][c] / diagonal;
      for (let k = c + 1; k < n; k++) M[r][k] -= factor * M[c][k];
    }
  }
  return sign * result;
}

/** Deterministic PRNG (mulberry32) so seeded results are reproducible. */
export function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
