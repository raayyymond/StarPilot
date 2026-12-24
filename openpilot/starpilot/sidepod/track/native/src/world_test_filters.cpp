// Package 2: leaf entry points for its own tests, test build only.  Exports are pt_test_world_* (the release check refuses pt_test_).  Owner: W2.
//
// Matrices are flat, row major.  `state` calls take (xS 3, PS 9, xM 5, PM 25) and change them in place.
#ifdef PODTRACK_TEST_API
#include <cstring>

#include "world_filters.hpp"

#define PT_EXPORT extern "C" __attribute__((visibility("default")))

namespace {
using namespace ptw;

void state_in(Track& k, const double* xS, const double* PS, const double* xM, const double* PM) {
  std::memcpy(k.xS, xS, sizeof k.xS);
  std::memcpy(k.PS, PS, sizeof k.PS);
  std::memcpy(k.xM, xM, sizeof k.xM);
  std::memcpy(k.PM, PM, sizeof k.PM);
}
void state_out(const Track& k, double* xS, double* PS, double* xM, double* PM) {
  std::memcpy(xS, k.xS, sizeof k.xS);
  std::memcpy(PS, k.PS, sizeof k.PS);
  std::memcpy(xM, k.xM, sizeof k.xM);
  std::memcpy(PM, k.PM, sizeof k.PM);
}

// out: y2 H(2 x N) Rn2 S4 Si4 d2 det
template <int N> void innov_out(const Innov<N>& n, double* out) {
  int o = 0;
  for (double v : n.y) out[o++] = v;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < N; j++) out[o++] = n.H[i][j];
  for (double v : n.Rn) out[o++] = v;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) out[o++] = n.S[i][j];
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) out[o++] = n.Si[i][j];
  out[o++] = n.d2;
  out[o++] = n.det;
}

// m: az lr sa sr Ox Oy lag
template <int N> void run_innov(const double* x, const double* P, const double* m, double* out) {
  double Pm[N][N];
  std::memcpy(Pm, P, sizeof Pm);
  innov_out<N>(innovation<N>(x, Pm, m[0], m[1], m[2], m[3], m + 4, m[6]), out);
}
template <int N> int run_update(double* x, double* P, const double* m, double gate) {
  double Pm[N][N];
  std::memcpy(Pm, P, sizeof Pm);
  const Innov<N> n = innovation<N>(x, Pm, m[0], m[1], m[2], m[3], m + 4, m[6]);
  const bool ok = update<N>(x, Pm, n, gate);
  std::memcpy(P, Pm, sizeof Pm);
  return ok;
}
template <int N> double run_scalar(double* x, double* P, int i, double y, double var, double outlier) {
  double Pm[N][N];
  std::memcpy(Pm, P, sizeof Pm);
  const double r = update_scalar<N>(x, Pm, i, y, var, outlier);
  std::memcpy(P, Pm, sizeof Pm);
  return r;
}
}  // namespace

// in: Ox Oy az R sa sr sb psi
PT_EXPORT void pt_test_world_filters_start_states(const double* in, double* xS, double* PS, double* xM, double* PM) {
  const ptw::WorldCfg c;
  ptw::Track k;
  ptw::start_states(in, in[2], in[3], in[4], in[5], in[6], in[7], c, k);
  state_out(k, xS, PS, xM, PM);
}

PT_EXPORT void pt_test_world_filters_predict(double* xS, double* PS, double* xM, double* PM, double* p_stand, double dt) {
  const ptw::WorldCfg c;
  ptw::Track k;
  state_in(k, xS, PS, xM, PM);
  k.p_stand = *p_stand;
  ptw::predict(k, dt, c);
  state_out(k, xS, PS, xM, PM);
  *p_stand = k.p_stand;
}

PT_EXPORT void pt_test_world_filters_forget(double* xS, double* PS, double* xM, double* PM, double keep, double sb) {
  ptw::Track k;
  state_in(k, xS, PS, xM, PM);
  ptw::forget_bias(k, keep, sb);
  state_out(k, xS, PS, xM, PM);
}

PT_EXPORT void pt_test_world_filters_innovation(int n, const double* x, const double* P, const double* m, double* out) {
  if (n == 3) run_innov<3>(x, P, m, out);
  else run_innov<5>(x, P, m, out);
}

// -> 1, or 0 where the reference would raise
PT_EXPORT int pt_test_world_filters_update(int n, double* x, double* P, const double* m, double gate) {
  return n == 3 ? run_update<3>(x, P, m, gate) : run_update<5>(x, P, m, gate);
}

PT_EXPORT double pt_test_world_filters_update_scalar(int n, double* x, double* P, int i, double y, double var, double outlier) {
  return n == 3 ? run_scalar<3>(x, P, i, y, var, outlier) : run_scalar<5>(x, P, i, y, var, outlier);
}

// hist 72; size: L vL W vW h; n_shape
PT_EXPORT void pt_test_world_filters_shape_init(int cls, double psi, double* hist, double* size, int* n_shape) {
  ptw::Track k;
  k.cls = cls;
  k.hist[5] = 1.0;                  // must be cleared
  k.n_shape = 7;
  ptw::shape_init(k, psi);
  std::memcpy(hist, k.hist, sizeof k.hist);
  size[0] = k.L; size[1] = k.vL; size[2] = k.W; size[3] = k.vW; size[4] = k.h;
  *n_shape = k.n_shape;
}

// iv: cls stand centre_ok pok[4]           dv: xS0 xS1 xM0 xM1 xM2 xM3 PM22 PM33 R az paz[4] pR[4]
PT_EXPORT int pt_test_world_filters_shape_update(const int* iv, const double* dv, const double* O, double psi, int has_row, double row, double* hist,
                                                  double* size, int* n_shape) {
  const ptw::WorldCfg c;
  ptw::Track k;
  ptw::Box b;
  k.cls = iv[0];
  k.stand = iv[1] != 0;
  b.centre_ok = iv[2] != 0;
  for (int i = 0; i < 4; i++) b.pok[i] = iv[3 + i] != 0;
  k.xS[0] = dv[0]; k.xS[1] = dv[1];
  for (int i = 0; i < 4; i++) k.xM[i] = dv[2 + i];
  k.PM[2][2] = dv[6]; k.PM[3][3] = dv[7];
  b.R = dv[8]; b.az = dv[9];
  for (int i = 0; i < 4; i++) { b.paz[i] = dv[10 + i]; b.pR[i] = dv[14 + i]; }
  std::memcpy(k.hist, hist, sizeof k.hist);
  k.L = size[0]; k.vL = size[1]; k.W = size[2]; k.vW = size[3]; k.h = size[4];
  k.n_shape = *n_shape;
  const bool ok = ptw::shape_update(k, b, O, psi, c, has_row ? &row : nullptr);
  std::memcpy(hist, k.hist, sizeof k.hist);
  size[0] = k.L; size[1] = k.vL; size[2] = k.W; size[3] = k.vW; size[4] = k.h;
  *n_shape = k.n_shape;
  return ok;
}

// a, b: x y h L W
PT_EXPORT double pt_test_world_filters_overlap(const double* a, const double* b) { return ptw::overlap(a, a[2], a[3], a[4], b, b[2], b[3], b[4]); }

// ego: rear front half_width
PT_EXPORT double pt_test_world_filters_keep_off_ego(const double* in, const double* ego) {
  pt_zone_config z{};
  z.ego_rear = ego[0];
  z.ego_front = ego[1];
  z.ego_half_width = ego[2];
  return ptw::keep_off_ego(in[0], in[1], in[2], in[3], in[4], z);
}
#endif
