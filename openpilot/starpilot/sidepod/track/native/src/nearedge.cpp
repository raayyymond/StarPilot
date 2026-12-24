// The near-edge signal beside us: port of track/nearedge.py (the reference; its docstring states the rule) and the C ABI of podtrack_near.h.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "internal.hpp"

struct pt_tracker {   // the same definition as capi.cpp
  pt::Core core;
};

namespace pt {

namespace {
constexpr int MIN_STATIONS = 3, MIN_PICTURES = 8, MIN_POINTS = 2, MAX_PICTURES = 192, MAX_POINTS = 384;
constexpr double SPREAD_M = 0.8, GAP_MIN_M = 0.2, GAP_MAX_M = 6.0, HOLD_S = 0.5, HOLD_SLACK_S = 0.01, STEP_GAP_S = 0.35;
constexpr double TOL_M = 0.25, END_M = 0.3, WINDOW_S = 3.0, NO_DATA_S = 0.5, ID_JUMP_M = 0.8, ID_GAP_S = 1.0, SIG_FLOOR_M = 0.12, LEAN_DEG = 0.3;
constexpr int ID_MAX = 0x7FFFFFFF;

bool finite_ok(const pt_near_edge& o, double rear, double front) {
  return std::isfinite(o.dist) && std::isfinite(o.sigma) && std::isfinite(o.x_from) && std::isfinite(o.x_to) && std::isfinite(o.age) &&
         GAP_MIN_M < o.dist && o.dist < GAP_MAX_M && 0.0 < o.sigma && o.sigma < 100.0 && rear - 1e-6 <= o.x_from && o.x_from <= o.x_to &&
         o.x_to <= front + 1e-6 && 0.0 <= o.age && o.age <= WINDOW_S + STEP_GAP_S;
}

// np.interp on increasing xp
double interp_clamped(double x, const double* xp, const double* fp, int n) {
  if (x <= xp[0]) return fp[0];
  if (x >= xp[n - 1]) return fp[n - 1];
  int i = static_cast<int>(std::upper_bound(xp, xp + n, x) - xp) - 1;
  return (fp[i + 1] - fp[i]) / (xp[i + 1] - xp[i]) * (x - xp[i]) + fp[i];
}
}  // namespace

void NearEdges::reset() { *this = NearEdges(); }

void NearEdges::forget() {
  pics.clear();
  has_ok[0] = has_ok[1] = false;
}

void NearEdges::add_picture(double t, int side, const std::vector<double>& xy) {
  auto pts = std::make_shared<std::vector<double>>();
  for (size_t i = 0; i + 1 < xy.size() && static_cast<int>(pts->size()) < 2 * MAX_POINTS; i += 2)
    if (std::isfinite(xy[i]) && std::isfinite(xy[i + 1])) {
      pts->push_back(xy[i]);
      pts->push_back(xy[i + 1]);
    }
  pics.push_back(NearPic{t, side, pts});
  if (static_cast<int>(pics.size()) > MAX_PICTURES) pics.erase(pics.begin(), pics.end() - MAX_PICTURES);
}

void NearEdges::evaluate(double t, const double (*Tend)[3], const MapR* em, const pt_zone_config& zc, const double lens_h[2], const bool has_h[2]) {
  pics.erase(std::remove_if(pics.begin(), pics.end(), [&](const NearPic& p) { return !(p.t > t - WINDOW_S); }), pics.end());
  if (has_t_last && !(0.0 <= t - t_last && t - t_last <= STEP_GAP_S)) has_ok[0] = has_ok[1] = false;
  t_last = t;
  has_t_last = true;
  for (int zi = 0; zi < 2; zi++) out[zi] = side_value(zi, t, Tend, em, zc, lens_h, has_h);
}

pt_near_edge NearEdges::side_value(int zi, double t, const double (*Tend)[3], const MapR* em, const pt_zone_config& zc, const double lens_h[2],
                                   const bool has_h[2]) {
  const int sd = zi == 0 ? 1 : -1;
  pt_near_edge o;
  std::memset(&o, 0, sizeof o);
  auto unknown = [&](int reason, int pictures = 0, bool keep_hold = false) {
    if (!keep_hold) has_ok[zi] = false;
    o.reason = reason;
    o.pictures = pictures;
    return o;
  };
  bool any = false;
  double newest = 0.0;
  for (const NearPic& p : pics)
    if (p.side == sd && (!any || p.t > newest)) { newest = p.t; any = true; }
  if (em == nullptr || Tend == nullptr || !has_h[zi] || !any || !(t - newest <= NO_DATA_S)) return unknown(PT_NEAR_NO_DATA);
  // the known stations along our body that belong to a run of at least two known stations
  const int n = em->ns;
  const double* y = em->y[zi];
  const double* var = em->var[zi];
  auto known = [&](int i) { return var[i] < 0.3 * 0.3 && std::isfinite(y[i]); };
  double X[PT_MAX_STATIONS], Y[PT_MAX_STATIONS], V[PT_MAX_STATIONS];
  int m = 0;
  for (int i = 0; i < n; i++) {
    if (!known(i) || !((i > 0 && known(i - 1)) || (i + 1 < n && known(i + 1)))) continue;
    if (!(em->XS[i] >= zc.ego_rear && em->XS[i] <= zc.ego_front)) continue;
    X[m] = em->XS[i];
    Y[m] = y[i];
    V[m] = var[i];
    m++;
  }
  if (m < MIN_STATIONS) return unknown(PT_NEAR_NO_STATIONS);
  double lo = 0.0, hi = 0.0;
  int j = 0;
  for (int i = 0; i < m; i++) {
    const double g = sd * Y[i] - zc.ego_half_width;
    if (i == 0 || g < lo) { lo = g; j = i; }
    if (i == 0 || g > hi) hi = g;
  }
  if (!(hi - lo < SPREAD_M)) return unknown(PT_NEAR_SPREAD);
  const double d = lo;
  if (d <= GAP_MIN_M) return unknown(PT_NEAR_TOO_NEAR);
  if (d >= GAP_MAX_M) return unknown(PT_NEAR_TOO_FAR);
  if (!(GAP_MIN_M < d && d < GAP_MAX_M)) return unknown(PT_NEAR_RANGE);
  if (!has_ok[zi]) { ok_since[zi] = t; has_ok[zi] = true; }
  if (t - ok_since[zi] < HOLD_S - HOLD_SLACK_S) return unknown(PT_NEAR_HOLD, 0, true);
  // ---- support: pictures whose own road-edge points lie on this stretch
  const double c = Tend[0][0], s = Tend[1][0], ox = Tend[0][2], oy = Tend[1][2];
  int count = 0;
  double seen = 0.0;
  for (const NearPic& p : pics) {
    if (!(p.t <= t + 0.06)) continue;
    int hits = 0;
    const std::vector<double>& P = *p.xy;
    for (size_t i = 0; i + 1 < P.size() && hits < MIN_POINTS; i += 2) {
      const double dx = P[i] - ox, dy = P[i + 1] - oy;
      const double px = c * dx + s * dy, py = -s * dx + c * dy;
      if (px > X[0] - END_M && px < X[m - 1] + END_M && std::fabs(py - interp_clamped(px, X, Y, m)) < TOL_M) hits++;
    }
    if (hits < MIN_POINTS) continue;
    if (count == 0 || p.t > seen) seen = p.t;
    count++;
  }
  if (count < MIN_PICTURES) return unknown(PT_NEAR_SUPPORT, count, true);
  const double h = lens_h[zi];
  const double e = std::max(d + zc.ego_half_width - 1.3, 0.0);
  const double drop = 0.0114 * (e * e);                                  // fall of a two-way street beside us (unknown per street)
  const double s0 = std::max(std::sqrt(std::max(V[j], 0.0)), SIG_FLOOR_M);
  const double lean = (d * d + h * h) / h * (LEAN_DEG * M_PI / 180.0);
  const double cr = 0.5 * d * drop / (h + drop);
  const double sig = s0 * s0 + lean * lean + cr * cr;
  int eid;
  if (!has_last[zi] || !(t - last_t[zi] <= ID_GAP_S) || std::fabs(d - last_d[zi]) > ID_JUMP_M) {
    eid = next_id;
    next_id = next_id < ID_MAX ? next_id + 1 : 1;
  } else {
    eid = last_id[zi];
  }
  o.valid = 1;
  o.reason = PT_NEAR_NONE;
  o.source = PT_NEAR_SRC_TRACKED_EDGE;
  o.id = eid;
  o.pictures = count;
  o.dist = d;
  o.sigma = std::sqrt(sig);
  o.x_from = X[0];
  o.x_to = X[m - 1];
  o.age = std::max(0.0, t - seen);
  if (!finite_ok(o, zc.ego_rear, zc.ego_front)) {
    std::memset(&o, 0, sizeof o);
    o.reason = PT_NEAR_BAD_VALUE;
    o.pictures = count;
    return o;
  }
  has_last[zi] = true;
  last_t[zi] = t;
  last_d[zi] = d;
  last_id[zi] = eid;
  return o;
}

void Core::near_picture(double t, int cam, const double Tend[3][3], size_t first_piece) {
  std::vector<double> xy;
  for (size_t k = first_piece; k < DF.pieces.size(); k++) {
    const Piece& pc = DF.pieces[k];
    if (pc.kind != 1) continue;
    const double* P = &DF.data[static_cast<size_t>(pc.off) * 3];
    for (int i = 0; i < pc.n; i++) {
      const double x = P[i * 3], y = P[i * 3 + 1];
      xy.push_back(Tend[0][0] * x + Tend[0][1] * y + Tend[0][2]);
      xy.push_back(Tend[1][0] * x + Tend[1][1] * y + Tend[1][2]);
    }
  }
  near.add_picture(t, side_of(cam), xy);
}

void Core::near_evaluate(double t, const double (*Tend)[3]) {
  double sum[2] = {0.0, 0.0};
  int cnt[2] = {0, 0};
  for (int c = 0; c < MAXC; c++) {
    if (!active[c]) continue;
    const int zi = side_of(c) > 0 ? 0 : 1;
    sum[zi] += cams[c].T_cam_to_vehicle[11];
    cnt[zi]++;
  }
  double h[2];
  bool has[2];
  for (int zi = 0; zi < 2; zi++) {
    has[zi] = cnt[zi] > 0;
    h[zi] = has[zi] ? sum[zi] / cnt[zi] : 0.0;
  }
  near.evaluate(t, Tend, has_em ? &em : nullptr, cfg.zone, h, has);
}

}  // namespace pt

extern "C" {

PT_API int pt_near_abi(void) { return PT_NEAR_ABI; }
PT_API int pt_near_sizeof(void) { return static_cast<int>(sizeof(pt_near_out)); }

PT_API int pt_get_near(pt_tracker* t, pt_near_out* out) {
  if (!t || !out) return PT_ERR_ARG;
  out->side[0] = t->core.near.out[0];
  out->side[1] = t->core.near.out[1];
  return PT_OK;
}

}  // extern "C"
