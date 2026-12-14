// Numerical helpers that mirror what the numpy reference does (summation order, fused matrix products, Python float
// operators).  No allocation, no exceptions, no global state.  Everything is double precision.
//
// Why the odd choices: the reference is numpy-only Python.  numpy's 2-D `@` accumulates every dot product with a
// sequential fused multiply-add (measured on this machine: bit-identical), `np.sum` / `np.mean` use the pairwise
// scheme below, and 1-D `a @ b` is a plain (unfused) sequential loop.  The build uses -ffp-contract=off and explicit
// std::fma, so the result is the same on every platform and compiler.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace pt {

constexpr double PI = 3.141592653589793;  // math.pi
constexpr double TWO_PI = 2.0 * PI;
constexpr double INF = HUGE_VAL;

// ---------------------------------------------------------------------------------------------- Python float operators
// Python `a % b` for floats (result has the sign of b).
inline double pymod(double a, double b) {
  double m = std::fmod(a, b);
  if (m != 0.0) {
    if ((b < 0.0) != (m < 0.0)) m += b;
  } else {
    m = std::copysign(0.0, b);
  }
  return m;
}

// Python `a // b` for floats.
inline double pyfloordiv(double a, double b) {
  double mod = std::fmod(a, b);
  double div = (a - mod) / b;
  if (mod != 0.0) {
    if ((b < 0.0) != (mod < 0.0)) div -= 1.0;
  }
  double fl;
  if (div != 0.0) {
    fl = std::floor(div);
    if (div - fl > 0.5) fl += 1.0;
  } else {
    fl = std::copysign(0.0, a / b);
  }
  return fl;
}

inline double wrap_pi(double a) { return pymod(a + PI, TWO_PI) - PI; }

// Python round(x, 3): the correctly rounded decimal, then the nearest double.
inline double round3(double x) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.3f", x);
  return std::strtod(buf, nullptr);
}

// Python math.radians
inline double radians(double d) { return d * (PI / 180.0); }

// ---------------------------------------------------------------------------------------------- numpy-style reductions
// np.sum of a contiguous float64 vector (pairwise summation).
inline double np_sum(const double* a, int n) {
  if (n < 8) {
    double r = 0.0;
    for (int i = 0; i < n; i++) r += a[i];
    return r;
  }
  if (n <= 128) {
    double r[8];
    for (int j = 0; j < 8; j++) r[j] = a[j];
    int i = 8;
    for (; i < n - (n % 8); i += 8)
      for (int j = 0; j < 8; j++) r[j] += a[i + j];
    double res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
    for (; i < n; i++) res += a[i];
    return res;
  }
  int n2 = n / 2;
  n2 -= n2 % 8;
  return np_sum(a, n2) + np_sum(a + n2, n - n2);
}

// 1-D `a @ b`: plain sequential multiply-add (no fusing).
inline double dot(const double* a, const double* b, int n) {
  double s = 0.0;
  for (int i = 0; i < n; i++) s += a[i] * b[i];
  return s;
}

// ---------------------------------------------------------------------------------------------- np.interp & friends
// np.searchsorted(a, v) (side='left')
inline int searchsorted(const double* a, int n, double v) {
  int lo = 0, hi = n;
  while (lo < hi) {
    int mid = (lo + hi) >> 1;
    if (a[mid] < v) lo = mid + 1; else hi = mid;
  }
  return lo;
}

// np.interp(x, xp, fp) for one scalar x (xp increasing; numpy's formulas and edge handling).
inline double np_interp(double x, const double* xp, const double* fp, int n) {
  if (std::isnan(x)) return x;
  if (x > xp[n - 1]) return fp[n - 1];
  if (x < xp[0]) return fp[0];
  // j such that xp[j] <= x < xp[j+1] (or j = n-1 when x == xp[n-1])
  int lo = 0, hi = n;  // bisect_right
  while (lo < hi) {
    int mid = (lo + hi) >> 1;
    if (xp[mid] <= x) lo = mid + 1; else hi = mid;
  }
  int j = lo - 1;
  if (j >= n - 1) return fp[n - 1];
  if (x == xp[j]) return fp[j];
  double slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
  double r = slope * (x - xp[j]) + fp[j];
  if (std::isnan(r)) {
    r = slope * (x - xp[j + 1]) + fp[j + 1];
    if (std::isnan(r) && fp[j] == fp[j + 1]) r = fp[j];
  }
  return r;
}

// ---------------------------------------------------------------------------------------------- small fixed matrices
template <int R, int C>
struct Mat {
  double a[R][C];
  double* operator[](int i) { return a[i]; }
  const double* operator[](int i) const { return a[i]; }
};

template <int R, int C>
inline Mat<R, C> zeros() {
  Mat<R, C> m;
  for (int i = 0; i < R; i++)
    for (int j = 0; j < C; j++) m.a[i][j] = 0.0;
  return m;
}

template <int N>
inline Mat<N, N> eye() {
  Mat<N, N> m = zeros<N, N>();
  for (int i = 0; i < N; i++) m.a[i][i] = 1.0;
  return m;
}

// numpy 2-D matmul: every element is a sequential fused multiply-add over k.
template <int R, int K, int C>
inline Mat<R, C> mm(const Mat<R, K>& A, const Mat<K, C>& B) {
  Mat<R, C> o;
  for (int i = 0; i < R; i++)
    for (int j = 0; j < C; j++) {
      double s = 0.0;
      for (int k = 0; k < K; k++) s = std::fma(A.a[i][k], B.a[k][j], s);
      o.a[i][j] = s;
    }
  return o;
}

template <int R, int C>
inline Mat<C, R> tr(const Mat<R, C>& A) {
  Mat<C, R> o;
  for (int i = 0; i < R; i++)
    for (int j = 0; j < C; j++) o.a[j][i] = A.a[i][j];
  return o;
}

template <int R, int C>
inline Mat<R, C> operator+(const Mat<R, C>& A, const Mat<R, C>& B) {
  Mat<R, C> o;
  for (int i = 0; i < R; i++)
    for (int j = 0; j < C; j++) o.a[i][j] = A.a[i][j] + B.a[i][j];
  return o;
}
template <int R, int C>
inline Mat<R, C> operator-(const Mat<R, C>& A, const Mat<R, C>& B) {
  Mat<R, C> o;
  for (int i = 0; i < R; i++)
    for (int j = 0; j < C; j++) o.a[i][j] = A.a[i][j] - B.a[i][j];
  return o;
}
template <int R, int C>
inline Mat<R, C> operator*(const Mat<R, C>& A, double s) {
  Mat<R, C> o;
  for (int i = 0; i < R; i++)
    for (int j = 0; j < C; j++) o.a[i][j] = A.a[i][j] * s;
  return o;
}

// matrix @ vector.  numpy hands this to OpenBLAS gemv, whose rounding depends on the shape; measured here: for two
// columns it is fma(a1, x1, a0 * x0)-reversed exactly, for other shapes a sequential fma is the closest simple model
// (differences are last-bit rounding only).
template <int R, int C>
inline void mv(const Mat<R, C>& A, const double* x, double* y) {
  for (int i = 0; i < R; i++) {
    double s = 0.0;
    if (C == 2) {
      s = std::fma(A.a[i][0], x[0], A.a[i][1] * x[1]);
    } else {
      for (int k = 0; k < C; k++) s = std::fma(A.a[i][k], x[k], s);
    }
    y[i] = s;
  }
}

// vector @ matrix (plain sequential, measured exact for the small shapes used here)
template <int R, int C>
inline void vm(const double* x, const Mat<R, C>& A, double* y) {
  for (int j = 0; j < C; j++) {
    double s = 0.0;
    for (int k = 0; k < R; k++) s += x[k] * A.a[k][j];
    y[j] = s;
  }
}

// ---------------------------------------------------------------------------------------------- dense LU (partial pivoting)
// Solve A X = B for an n x n matrix (row-major, destroyed) and an n x m right-hand side (row-major, overwritten).
// Same pivoting rule as LAPACK getrf/getrs (first maximal |element| in the column); false when a pivot is exactly zero.
inline bool lu_solve(int n, double* A, int m, double* B) {
  for (int k = 0; k < n; k++) {
    int p = k;
    double best = std::fabs(A[k * n + k]);
    for (int i = k + 1; i < n; i++) {
      double v = std::fabs(A[i * n + k]);
      if (v > best) { best = v; p = i; }
    }
    if (A[p * n + k] == 0.0) return false;
    if (p != k) {
      for (int j = 0; j < n; j++) std::swap(A[k * n + j], A[p * n + j]);
      for (int j = 0; j < m; j++) std::swap(B[k * m + j], B[p * m + j]);
    }
    double r = 1.0 / A[k * n + k];
    for (int i = k + 1; i < n; i++) A[i * n + k] *= r;
    for (int i = k + 1; i < n; i++) {
      double l = A[i * n + k];
      for (int j = k + 1; j < n; j++) A[i * n + j] -= l * A[k * n + j];
    }
  }
  for (int c = 0; c < m; c++) {
    for (int k = 0; k < n; k++)
      for (int i = k + 1; i < n; i++) B[i * m + c] -= B[k * m + c] * A[i * n + k];
    for (int k = n - 1; k >= 0; k--) {
      B[k * m + c] = B[k * m + c] / A[k * n + k];
      for (int i = 0; i < k; i++) B[i * m + c] -= B[k * m + c] * A[i * n + k];
    }
  }
  return true;
}

// x = A^-1 b for a vector b (A: n x n row-major, not modified)
inline bool solve_vec(int n, const double* A, const double* b, double* x) {
  double W[32 * 32];
  if (n > 32) return false;
  std::memcpy(W, A, sizeof(double) * n * n);
  std::memcpy(x, b, sizeof(double) * n);
  return lu_solve(n, W, 1, x);
}

// inverse as np.linalg.inv does it: solve A X = I
template <int N>
inline bool inv(const Mat<N, N>& A, Mat<N, N>& out) {
  double W[N * N];
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) W[i * N + j] = A.a[i][j];
  Mat<N, N> X = eye<N>();
  if (!lu_solve(N, W, N, &X.a[0][0])) return false;
  out = X;
  return true;
}

// the Cholesky factorisation of a symmetric n x n matrix (n <= 8) succeeds (np.linalg.cholesky does not raise)
inline bool chol_ok(const double* A, int n) {
  double L[8][8];
  for (int i = 0; i < n; i++)
    for (int j = 0; j < n; j++) L[i][j] = 0.0;
  for (int j = 0; j < n; j++) {
    double d = A[j * n + j];
    for (int k = 0; k < j; k++) d -= L[j][k] * L[j][k];
    if (!(d > 0.0)) return false;
    L[j][j] = std::sqrt(d);
    for (int i = j + 1; i < n; i++) {
      double s = A[i * n + j];
      for (int k = 0; k < j; k++) s -= L[i][k] * L[j][k];
      L[i][j] = s / L[j][j];
    }
  }
  return true;
}

// out-of-sequence retrodiction of a covariance: P_m = F^-1 (P - Q) F^-T (symmetrised) with Q what `predict` adds at the retrodicted state; when
// that is not positive definite the fallback Pf = F^-1 P F^-T, which is too large by Q (the safe side).
template <int N>
inline void retro_cov(const Mat<N, N>& Fi, const Mat<N, N>& Pcur, const Mat<N, N>& Pf, const Mat<N, N>& Q, double out[N][N]) {
  Mat<N, N> Pm = mm(mm(Fi, Pcur - Q), tr(Fi));
  Mat<N, N> S;
  double A[N * N];
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) S.a[i][j] = 0.5 * (Pm.a[i][j] + Pm.a[j][i]);
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) A[i * N + j] = S.a[i][j];
  const bool ok = chol_ok(A, N);
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) out[i][j] = ok ? S.a[i][j] : Pf.a[i][j];
}

// ---------------------------------------------------------------------------------------------- symmetric eigenproblem
// np.linalg.eigh for a small symmetric matrix: cyclic Jacobi, eigenvalues ascending, eigenvectors in the columns of V
// (row-major n x n).  Eigenvectors are only defined up to sign, which no caller depends on.
inline void eigh(int n, const double* A_in, double* ev, double* V) {
  double A[8 * 8];
  for (int i = 0; i < n; i++)  // numpy reads the lower triangle only
    for (int j = 0; j < n; j++) A[i * n + j] = (j <= i) ? A_in[i * n + j] : A_in[j * n + i];
  for (int i = 0; i < n; i++)
    for (int j = 0; j < n; j++) V[i * n + j] = (i == j) ? 1.0 : 0.0;
  for (int sweep = 0; sweep < 60; sweep++) {
    double off = 0.0;
    for (int p = 0; p < n; p++)
      for (int q = p + 1; q < n; q++) off += A[p * n + q] * A[p * n + q];
    if (off == 0.0) break;
    for (int p = 0; p < n - 1; p++)
      for (int q = p + 1; q < n; q++) {
        double apq = A[p * n + q];
        if (apq == 0.0) continue;
        double theta = (A[q * n + q] - A[p * n + p]) / (2.0 * apq);
        double t = (theta >= 0.0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1.0));
        double c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
        for (int k = 0; k < n; k++) {  // columns p, q
          double akp = A[k * n + p], akq = A[k * n + q];
          A[k * n + p] = c * akp - s * akq;
          A[k * n + q] = s * akp + c * akq;
        }
        for (int k = 0; k < n; k++) {  // rows p, q
          double apk = A[p * n + k], aqk = A[q * n + k];
          A[p * n + k] = c * apk - s * aqk;
          A[q * n + k] = s * apk + c * aqk;
        }
        for (int k = 0; k < n; k++) {
          double vkp = V[k * n + p], vkq = V[k * n + q];
          V[k * n + p] = c * vkp - s * vkq;
          V[k * n + q] = s * vkp + c * vkq;
        }
      }
  }
  int ord[8];
  for (int i = 0; i < n; i++) ord[i] = i;
  for (int i = 1; i < n; i++) {  // insertion sort, ascending (stable)
    int o = ord[i], j = i - 1;
    while (j >= 0 && A[ord[j] * n + ord[j]] > A[o * n + o]) { ord[j + 1] = ord[j]; j--; }
    ord[j + 1] = o;
  }
  double Vs[8 * 8];
  for (int c = 0; c < n; c++) {
    ev[c] = A[ord[c] * n + ord[c]];
    for (int r = 0; r < n; r++) Vs[r * n + c] = V[r * n + ord[c]];
  }
  for (int i = 0; i < n * n; i++) V[i] = Vs[i];
}

// np.linalg.cholesky (lower) of a 3x3; false when not positive definite
inline bool cholesky3(const double A[3][3], double L[3][3]) {
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) L[i][j] = 0.0;
  for (int j = 0; j < 3; j++) {
    double s = A[j][j];
    for (int k = 0; k < j; k++) s -= L[j][k] * L[j][k];
    if (!(s > 0.0)) return false;
    L[j][j] = std::sqrt(s);
    for (int i = j + 1; i < 3; i++) {
      double t = A[i][j];
      for (int k = 0; k < j; k++) t -= L[i][k] * L[j][k];
      L[i][j] = t / L[j][j];
    }
  }
  return true;
}

// ---------------------------------------------------------------------------------------------- 2-D / 3-D vector helpers
inline double hypot2(double a, double b) { return std::hypot(a, b); }

inline void cross3(const double* a, const double* b, double* c) {
  c[0] = a[1] * b[2] - a[2] * b[1];
  c[1] = a[2] * b[0] - a[0] * b[2];
  c[2] = a[0] * b[1] - a[1] * b[0];
}

inline double norm3(const double* a) { return std::sqrt(dot(a, a, 3)); }

}  // namespace pt
