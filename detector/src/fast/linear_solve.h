#pragma once

namespace orion::detail::fast {

// Solve the N x N SPD system in A (upper triangle; column N = right-hand side) into q. Leaves the
// triangular factor in A.
template <int N>
bool solve(double (&A)[N][N + 1], double* q) {
  for (int j = 0; j < N; j++) {
    const double pivot = A[j][j];
    if (!(pivot > 1e-9)) return false;
    const double inv = 1 / pivot;
    for (int m = j + 1; m < N; m++) {
      const double f = A[j][m] * inv;
      for (int k = m; k <= N; k++) A[m][k] -= f * A[j][k];
    }
  }
  for (int j = N - 1; j >= 0; j--) {
    double s = A[j][N];
    for (int k = j + 1; k < N; k++) s -= A[j][k] * q[k];
    q[j] = s / A[j][j];
  }
  return true;
}

}  // namespace orion::detail::fast
