// Port of track/lanes.py: lane / road-edge state (MapR), image-line projection, candidates, association, the comma
// lane report, coupling 1 (lane direction -> rectangle heading) and coupling 4 (lane zone).
#include "internal.hpp"

namespace pt {

const double KNOWN = 0.3 * 0.3;
static const double W_NOM = 3.3;
static const double ZONE_STATIONS[4] = {-8.0, -4.0, 0.0, 4.0};
const double COARSE_XS_0 = -20.0;

// ================================================================================================ interp helpers
// resample(): lateral positions at the targets xt from the moved station points (xn sorted).  Local cubic (Lagrange)
// through the 4 surrounding points where all are known (var < vmax), else 3, else linear.  A cubic is taken only if its points
// are at least CUBIC_MIN_GAP_M apart in x and it stays within CUBIC_MAX_BEND_M of the straight value (lanes.py).
static const double CUBIC_MIN_GAP_M = 0.5;
static const double CUBIC_MAX_BEND_M = 0.5;
static const double LINE_MAX_M = 60.0;
void resample(const double* xn, const double* yn, const double* vn, int n, const double* xt, int nt_, double* out) {
  const double vmax = 1.0;
  for (int t = 0; t < nt_; t++) out[t] = np_interp(xt[t], xn, yn, n);
  for (int t = 0; t < nt_; t++) {
    double x = xt[t];
    int i = searchsorted(xn, n, x) - 1;
    if (i < 0 || i >= n - 1) continue;
    const int sets[3][4] = {{i - 1, i, i + 1, i + 2}, {i, i + 1, i + 2, -1}, {i - 1, i, i + 1, -1}};
    const int lens[3] = {4, 3, 3};
    for (int s = 0; s < 3; s++) {
      const int* idx = sets[s];
      int len = lens[s];
      if (idx[0] < 0 || idx[len - 1] >= n) continue;
      bool all_good = true;
      for (int q = 0; q < len; q++) all_good = all_good && (vn[idx[q]] < vmax);
      if (!all_good) continue;
      bool spaced = true;
      for (int q = 0; q + 1 < len; q++) spaced = spaced && (xn[idx[q + 1]] - xn[idx[q]] >= CUBIC_MIN_GAP_M);
      if (!spaced) continue;
      double val = 0.0;
      for (int a = 0; a < len; a++) {
        double w = 1.0;
        for (int b = 0; b < len; b++)
          if (b != a) w *= (x - xn[idx[b]]) / (xn[idx[a]] - xn[idx[b]]);
        val += w * yn[idx[a]];
      }
      if (!(std::fabs(val - out[t]) <= CUBIC_MAX_BEND_M)) continue;
      out[t] = val;
      break;
    }
  }
}

// ================================================================================================ MapR
bool MapR::init(int nkeys_, const double* nominal_, int confirm_, double q_miss_, bool lane_change_, double spacing, bool carry_info_,
                double max_gap_, double max_extrap_) {
  nkeys = nkeys_;
  sub = static_cast<int>(std::nearbyint(4.0 / spacing));
  if (!(std::fabs(sub * spacing - 4.0) < 1e-9) || sub < 1) return false;
  // np.arange(-20.0, 40.0 + 1e-6, spacing)
  double start = -20.0, stop = 40.0 + 1e-6;
  double len = std::ceil((stop - start) / spacing);
  if (!(len >= 2) || len > PT_MAX_STATIONS) return false;
  ns = static_cast<int>(len);
  double delta = (start + spacing) - start;
  XS[0] = start;
  XS[1] = start + spacing;
  for (int i = 2; i < ns; i++) XS[i] = start + i * delta;
  carry_info = carry_info_;
  max_gap = max_gap_;
  max_extrap = max_extrap_;
  confirm = confirm_;
  q_miss = q_miss_;
  lane_change = lane_change_;
  x_meas[0] = -20.0;
  x_meas[1] = 20.0;
  for (int k = 0; k < nkeys; k++) nominal[k] = nominal_[k];
  reset();
  return true;
}

void MapR::reset() {
  for (int k = 0; k < nkeys; k++)
    for (int i = 0; i < ns; i++) {
      y[k][i] = nominal[k];
      var[k][i] = VAR0;
      nrej[k][i] = 0;
      nhit[k][i] = 0.0;
      upd[k][i] = false;
    }
  for (int i = 0; i < 6; i++) stats[i] = 0.0;
  bad_lines = 0;
}

void MapR::get(int key, double x, double& yv, double& vv) const {
  if (!(XS[0] <= x && x <= XS[ns - 1])) { yv = std::nan(""); vv = VAR0; return; }
  yv = np_interp(x, XS, y[key], ns);
  vv = np_interp(x, XS, var[key], ns);
}

// a boundary with a lateral position that is not a number or beyond LINE_MAX_M is dropped as a whole (MapR._guard)
void MapR::guard() {
  for (int k = 0; k < nkeys; k++) {
    bool ok = true;
    for (int i = 0; i < ns; i++) ok = ok && (std::fabs(y[k][i]) <= LINE_MAX_M);
    if (ok) continue;
    for (int i = 0; i < ns; i++) {
      y[k][i] = nominal[k];
      var[k][i] = VAR0;
      nrej[k][i] = 0;
      nhit[k][i] = 0.0;
    }
    bad_lines += 1;
  }
}

void MapR::shift(const int* chain, int n) {
  for (int a = 0; a + 1 < n; a++) {
    int ka = chain[a], kb = chain[a + 1];
    for (int i = 0; i < ns; i++) {
      y[ka][i] = y[kb][i];
      var[ka][i] = var[kb][i];
      nrej[ka][i] = nrej[kb][i];
      nhit[ka][i] = nhit[kb][i];
    }
  }
  int k = chain[n - 1];
  for (int i = 0; i < ns; i++) {
    y[k][i] = nominal[k];
    var[k][i] = VAR0;
    nrej[k][i] = 0;
    nhit[k][i] = 0.0;
  }
  stats[3] += 1;
}

void MapR::predict(double dx, double dy, double dpsi, double dt) {
  guard();  // before the move too: a NaN would poison the sort
  double c = std::cos(dpsi), s = std::sin(dpsi);
  double q = Q0 * (dt / REF_CYCLE_S) + Q_M * std::hypot(dx, dy);
  const int n = ns;
  for (int k = 0; k < nkeys; k++) {
    double xn0[PT_MAX_STATIONS], yn0[PT_MAX_STATIONS];
    for (int i = 0; i < n; i++) {
      double px = XS[i] - dx, py = y[k][i] - dy;
      xn0[i] = c * px + s * py;
      yn0[i] = -s * px + c * py;
    }
    int o[PT_MAX_STATIONS];
    for (int i = 0; i < n; i++) o[i] = i;
    std::stable_sort(o, o + n, [&](int a, int b) { return xn0[a] < xn0[b]; });
    double xn[PT_MAX_STATIONS], yn[PT_MAX_STATIONS], vn[PT_MAX_STATIONS], hn[PT_MAX_STATIONS], rn[PT_MAX_STATIONS];
    for (int i = 0; i < n; i++) {
      xn[i] = xn0[o[i]];
      yn[i] = yn0[o[i]];
      vn[i] = var[k][o[i]];
      hn[i] = nhit[k][o[i]];
      rn[i] = static_cast<double>(nrej[k][o[i]]);
    }
    bool inside[PT_MAX_STATIONS];
    for (int i = 0; i < n; i++) inside[i] = (XS[i] >= xn[0] - 1e-9) && (XS[i] <= xn[n - 1] + 1e-9);
    double y_new[PT_MAX_STATIONS], v_new[PT_MAX_STATIONS], h_new[PT_MAX_STATIONS];
    resample(xn, yn, vn, n, XS, n, y_new);
    for (int i = 0; i < n; i++) {
      v_new[i] = np_interp(XS[i], xn, vn, n);
      h_new[i] = std::nearbyint(np_interp(XS[i], xn, hn, n));
    }
    if (carry_info) {
      for (int i = 0; i < n; i++) {
        int i1 = std::min(std::max(searchsorted(xn, n, XS[i]), 1), n - 1);
        int i0 = i1 - 1;
        double a = std::min(std::max((XS[i] - xn[i0]) / std::max(xn[i1] - xn[i0], 1e-9), 0.0), 1.0);
        bool k0 = vn[i0] < FORGET, k1 = vn[i1] < FORGET;
        bool mixed = inside[i] && (k0 != k1);
        double w0 = (1.0 - a) / vn[i0], w1 = a / vn[i1];
        double wsum = std::max(w0 + w1, 1e-12);
        if (mixed) {
          y_new[i] = (w0 * yn[i0] + w1 * yn[i1]) / wsum;
          v_new[i] = 1.0 / wsum;
          h_new[i] = k0 ? hn[i0] : hn[i1];
        }
      }
    }
    for (int i = 0; i < n; i++) v_new[i] = v_new[i] + q;
    for (int i = 0; i < n; i++)
      if (!inside[i]) { y_new[i] = nominal[k]; v_new[i] = VAR0; }
    for (int i = 0; i < n; i++) {
      y[k][i] = y_new[i];
      var[k][i] = std::min(v_new[i], VAR0);
      nrej[k][i] = inside[i] ? static_cast<int>(std::nearbyint(np_interp(XS[i], xn, rn, n))) : 0;
      nhit[k][i] = inside[i] ? h_new[i] : 0.0;
      upd[k][i] = false;
    }
  }
  guard();
  if (lane_change) {  // keys: 0 L2, 1 L1, 2 R1, 3 R2
    double yl, vl, yr, vr;
    get(1, 0.0, yl, vl);
    get(2, 0.0, yr, vr);
    if (vl < KNOWN && yl < 0.0) {
      const int chain[4] = {3, 2, 1, 0};  // ['R2', 'R1', 'L1', 'L2']
      shift(chain, 4);
    } else if (vr < KNOWN && yr > 0.0) {
      const int chain[4] = {0, 1, 2, 3};  // ['L2', 'L1', 'R1', 'R2']
      shift(chain, 4);
    }
  }
}

int MapR::scalar(int key, int j, double ym, double R) {
  double v = var[key][j];
  double inn = ym - y[key][j];
  double S = v + R;
  if (inn * inn / S > GATE) {
    nrej[key][j] += 1;
    stats[1] += 1;
    if (nrej[key][j] < RESET_N) return 0;
    var[key][j] = VAR0;
    nhit[key][j] = 0.0;
    stats[2] += 1;
    v = VAR0;
    S = VAR0 + R;
  }
  nrej[key][j] = 0;
  double K = v / S;
  y[key][j] += K * inn;
  var[key][j] = (1 - K) * v;
  if (!upd[key][j]) {
    nhit[key][j] += 1.0;
    upd[key][j] = true;
  }
  if (nhit[key][j] < confirm) var[key][j] = std::max(var[key][j], CLAMP);
  stats[0] += 1;
  return 1;
}

int MapR::update(int key, const double* xs_in, const double* ys_in, const double* sg_in, int n_in) {
  sx.clear();
  sy.clear();
  ss.clear();
  std::vector<int>& ord = sord;
  ord.clear();
  for (int i = 0; i < n_in; i++)
    if (std::isfinite(xs_in[i]) && std::isfinite(ys_in[i]) && std::isfinite(sg_in[i])) ord.push_back(i);
  if (ord.empty()) return 0;
  std::stable_sort(ord.begin(), ord.end(), [&](int a, int b) { return xs_in[a] < xs_in[b]; });
  for (int i : ord) { sx.push_back(xs_in[i]); sy.push_back(ys_in[i]); ss.push_back(sg_in[i]); }
  const int n = static_cast<int>(sx.size());
  const double* xs = sx.data();
  const double* ys = sy.data();
  const double* sg = ss.data();
  int n_up = 0;
  for (int j = 0; j < ns; j++) {
    double x = XS[j];
    int i = searchsorted(xs, n, x);
    double ym, sm;
    if (0 < i && i < n && xs[i] - xs[i - 1] <= max_gap) {
      double a = (x - xs[i - 1]) / std::max(1e-9, xs[i] - xs[i - 1]);
      ym = ys[i - 1] + a * (ys[i] - ys[i - 1]);
      sm = sg[i - 1] + a * (sg[i] - sg[i - 1]);
    } else {
      int kk = 0;
      double best = std::fabs(xs[0] - x);
      for (int q = 1; q < n; q++) {
        double d = std::fabs(xs[q] - x);
        if (d < best) { best = d; kk = q; }
      }
      double d = std::fabs(xs[kk] - x);
      if (d > max_extrap) continue;
      ym = ys[kk];
      sm = std::hypot(sg[kk], 0.05 * d);
    }
    n_up += scalar(key, j, ym, sm * sm);
  }
  return n_up;
}

void MapR::end_frame(const CamView* views, int nv, double r_max, double band_top, double dt) {
  guard();
  if (confirm <= 0 && q_miss <= 0) return;
  for (int k = 0; k < nkeys; k++) {
    bool m[PT_MAX_STATIONS];
    for (int j = 0; j < ns; j++) {
      bool rng = XS[j] >= x_meas[0] && XS[j] <= x_meas[1];
      m[j] = rng && !upd[k][j] && var[k][j] < VAR0;
      if (m[j]) {
        double p[2] = {XS[j], y[k][j]};
        m[j] = vis_test(views, nv, r_max, band_top, p);
      }
    }
    bool unc[PT_MAX_STATIONS];
    for (int j = 0; j < ns; j++) {
      unc[j] = m[j] && nhit[k][j] < confirm;
      if (unc[j]) nhit[k][j] = std::max(0.0, nhit[k][j] - 1.0);
    }
    int ndrop = 0;
    for (int j = 0; j < ns; j++) {
      bool drop = unc[j] && nhit[k][j] <= 0.0;
      if (drop) { ndrop++; var[k][j] = VAR0; y[k][j] = nominal[k]; }
    }
    stats[5] += ndrop;
    int nexp = 0;
    for (int j = 0; j < ns; j++) {
      bool con = m[j] && !unc[j];
      if (con) var[k][j] = std::min(var[k][j] + q_miss * (dt / REF_CYCLE_S), VAR0);
      bool ex = con && var[k][j] > FORGET;
      if (ex) { nexp++; nhit[k][j] = 0.0; }
    }
    stats[4] += nexp;
  }
}

// ================================================================================================ image -> ground
static void resample_run(const std::vector<double>& run, std::vector<Piece3>& out_pieces, std::vector<double>& out_data) {
  const double step = 0.5, max_jump = 8.0;
  int n = static_cast<int>(run.size() / 3);
  if (n < 2) return;
  std::vector<int> cuts;
  cuts.push_back(0);
  for (int i = 0; i + 1 < n; i++) {
    double dx = run[static_cast<size_t>(i + 1) * 3] - run[static_cast<size_t>(i) * 3];
    double dy = run[static_cast<size_t>(i + 1) * 3 + 1] - run[static_cast<size_t>(i) * 3 + 1];
    if (std::sqrt(dx * dx + dy * dy) > max_jump) cuts.push_back(i + 1);
  }
  cuts.push_back(n);
  for (size_t ci = 0; ci + 1 < cuts.size(); ci++) {
    int a = cuts[ci], b = cuts[ci + 1];
    int m = b - a;
    if (m < 2) continue;
    std::vector<double> L(static_cast<size_t>(m));
    L[0] = 0.0;
    for (int i = 1; i < m; i++) {
      double dx = run[static_cast<size_t>(a + i) * 3] - run[static_cast<size_t>(a + i - 1) * 3];
      double dy = run[static_cast<size_t>(a + i) * 3 + 1] - run[static_cast<size_t>(a + i - 1) * 3 + 1];
      L[static_cast<size_t>(i)] = L[static_cast<size_t>(i) - 1] + std::sqrt(dx * dx + dy * dy);
    }
    double Lend = L[static_cast<size_t>(m) - 1];
    if (Lend < step) continue;
    int cnt = static_cast<int>(Lend / step) + 1;
    Piece3 pc;
    pc.off = static_cast<int>(out_data.size() / 3);
    pc.n = cnt;
    out_pieces.push_back(pc);
    double stepv = (cnt > 1) ? Lend / (cnt - 1) : 0.0;  // np.linspace(0, Lend, cnt)
    std::vector<double> col(static_cast<size_t>(m));
    size_t base = out_data.size();
    out_data.resize(base + static_cast<size_t>(cnt) * 3);
    for (int k = 0; k < 3; k++) {
      for (int i = 0; i < m; i++) col[static_cast<size_t>(i)] = run[static_cast<size_t>(a + i) * 3 + static_cast<size_t>(k)];
      for (int i = 0; i < cnt; i++) {
        double tt = (cnt > 1 && i == cnt - 1) ? Lend : (cnt > 1 ? i * stepv : 0.0);
        out_data[base + static_cast<size_t>(i) * 3 + static_cast<size_t>(k)] = np_interp(tt, L.data(), col.data(), m);
      }
    }
  }
}

void project_lines(const pt_camera_frame& f, const CamGeom& g, const double D_[3][3], double ego_row, const pt_lane_config& cfg,
                   DetFrame& DF) {
  Mat<2, 2> Dr;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 2; j++) Dr.a[i][j] = D_[i][j];
  Mat<2, 3> Mm;
  for (int i = 0; i < 2; i++)
    for (int j = 0; j < 3; j++) Mm.a[i][j] = g.M[i][j];
  Mat<2, 3> A = mm(Dr, Mm);
  double bv[2], b[2];
  mv(Dr, g.b, bv);
  b[0] = bv[0] + D_[0][2];
  b[1] = bv[1] + D_[1][2];
  const double u_max = g.W - 1.0;
  for (int kind = 0; kind < 2; kind++) {  // 'lane' then 'edge'
    for (int li = 0; li < f.n_lane; li++) {
      const pt_lane_line& ln = f.lanes[li];
      if (ln.kind != kind) continue;
      if (ln.score < cfg.min_score) continue;
      DF.run.clear();
      std::vector<Piece3>& pcs = DF.tmp_pieces;
      for (int pi = 0; pi < ln.n_pts; pi++) {
        double u = ln.pts[pi * 2], v = ln.pts[pi * 2 + 1];
        bool have = false;
        double p[2], P[3];
        if (v >= cfg.band_top && v < ego_row && 0.0 <= u && u <= u_max) {
          have = g.ground_px(u, v, p, P);
          if (have && std::hypot(p[0], p[1]) > cfg.r_max) have = false;
        }
        if (!have) {
          pcs.clear();
          resample_run(DF.run, pcs, DF.tmp_data);
          DF.flush(kind, pcs, cfg);
          DF.run.clear();
          continue;
        }
        double z[2];
        mv(A, P, z);
        DF.run.push_back(z[0] + b[0]);
        DF.run.push_back(z[1] + b[1]);
        DF.run.push_back(std::hypot(p[0], p[1]));
      }
      pcs.clear();
      resample_run(DF.run, pcs, DF.tmp_data);
      DF.flush(kind, pcs, cfg);
      DF.run.clear();
    }
  }
}

void DetFrame::flush(int kind, const std::vector<Piece3>& pcs, const pt_lane_config& cfg) {
  for (const Piece3& pc : pcs) {
    Piece np;
    np.kind = kind;
    np.off = static_cast<int>(data.size() / 3);
    np.n = pc.n;
    for (int i = 0; i < pc.n; i++) {
      const double* X = &tmp_data[static_cast<size_t>(pc.off + i) * 3];
      data.push_back(X[0]);
      data.push_back(X[1]);
      data.push_back(std::hypot(cfg.sig0, cfg.sig_r * X[2]));
    }
    pieces.push_back(np);
  }
  tmp_data.clear();
}

void DetFrame::clear() {
  data.clear();
  pieces.clear();
  tmp_data.clear();
  run.clear();
}

// merge_candidates() of lanes.py: each side is merged outward from the car (half and half, smaller sigma), then the two
// candidates nearest the car are joined across the centre line; nothing depends on which side is which, so mirrored pieces
// give mirrored candidates.  n <= 256, sorted by y.
static int merge_candidates(const Cand* ys, int n, Cand* out) {
  const double dist = 0.8;
  Cand side[2][256];  // 0: y > 0 (left), 1: the rest; both from the car outward
  int cnt[2] = {0, 0};
  int npos = 0;
  while (npos < n && !(ys[n - 1 - npos].y <= 0)) npos++;
  for (int s = 0; s < 2; s++) {
    int len = s == 0 ? npos : n - npos;
    for (int q = 0; q < len; q++) {
      const Cand& e = s == 0 ? ys[n - npos + q] : ys[n - npos - 1 - q];
      Cand* o = side[s];
      if (cnt[s] > 0 && std::fabs(e.y - o[cnt[s] - 1].y) < dist)
        o[cnt[s] - 1] = {0.5 * (o[cnt[s] - 1].y + e.y), std::min(o[cnt[s] - 1].s, e.s)};
      else
        o[cnt[s]++] = e;
    }
  }
  int from[2] = {0, 0};
  if (cnt[0] > 0 && cnt[1] > 0 && side[0][0].y - side[1][0].y < dist) {
    Cand mid = {0.5 * (side[0][0].y + side[1][0].y), std::min(side[0][0].s, side[1][0].s)};
    int keep = mid.y > 0 ? 0 : 1;
    side[keep][0] = mid;
    from[1 - keep] = 1;
  }
  int no = 0;
  for (int i = cnt[1] - 1; i >= from[1]; i--) out[no++] = side[1][i];
  for (int i = from[0]; i < cnt[0]; i++) out[no++] = side[0][i];
  return no;
}

int DetFrame::boundaries(int kind, double x0, Cand* out) const {
  Cand ys[256];
  int ny = 0;
  for (const Piece& pc : pieces) {
    if (pc.kind != kind) continue;
    const double* X = &data[static_cast<size_t>(pc.off) * 3];
    int cnt = 0, first = -1, last = -1;
    for (int i = 0; i < pc.n; i++)
      if (std::fabs(X[i * 3] - x0) < 1.5) { cnt++; if (first < 0) first = i; last = i; }
    if (cnt >= 2) {
      double d0 = X[last * 3] - X[first * 3], d1 = X[last * 3 + 1] - X[first * 3 + 1];
      if (std::fabs(d0) >= std::fabs(d1)) {
        double sy[256 * 4], ssg[256 * 4];
        std::vector<double> ty, tsg;
        ty.reserve(static_cast<size_t>(cnt));
        tsg.reserve(static_cast<size_t>(cnt));
        (void)sy; (void)ssg;
        for (int i = 0; i < pc.n; i++)
          if (std::fabs(X[i * 3] - x0) < 1.5) { ty.push_back(X[i * 3 + 1]); tsg.push_back(X[i * 3 + 2]); }
        if (ny < 256) ys[ny++] = {np_sum(ty.data(), cnt) / cnt, np_sum(tsg.data(), cnt) / cnt};
      }
    }
  }
  std::sort(ys, ys + ny, [](const Cand& a, const Cand& b) { return a.y < b.y || (a.y == b.y && a.s < b.s); });
  return merge_candidates(ys, ny, out);
}

// ================================================================================================ candidates -> association
static const int N_XMEAS = 21;  // np.arange(-20.0, 20.1, 2.0)

static void stash(LaneMeasOut& o, int key, double x, double y, double s) {
  o.xs[key].push_back(x);
  o.ys[key].push_back(y);
  o.sg[key].push_back(s);
}

void lane_meas(const DetFrame& DF, const MapR& lm, const pt_lane_config& cfg, LaneMeasOut& out) {
  for (int k = 0; k < 4; k++) { out.xs[k].clear(); out.ys[k].clear(); out.sg[k].clear(); }
  for (int xi = 0; xi < N_XMEAS; xi++) {
    double x = -20.0 + xi * 2.0;  // np.arange(-20, 20.1, 2): start + i * delta
    Cand c[256];
    int nc = DF.boundaries(0, x, c);
    bool used[256] = {false};
    const int sds[2] = {1, -1};
    const int k1s[2] = {1, 2}, k2s[2] = {0, 3};  // L1 L2 / R1 R2
    for (int si = 0; si < 2; si++) {
      int sd = sds[si], k1 = k1s[si], k2 = k2s[si];
      int idx[256], ni = 0;
      for (int i = 0; i < nc; i++)
        if (c[i].y * sd > 0) idx[ni++] = i;
      std::stable_sort(idx, idx + ni, [&](int a, int b) { return std::fabs(c[a].y) < std::fabs(c[b].y); });
      double y1, v1, y2, v2;
      lm.get(k1, x, y1, v1);
      lm.get(k2, x, y2, v2);
      bool kn1 = v1 < KNOWN, kn2 = v2 < KNOWN;
      int m1 = -1, m2 = -1;
      const int ks[2] = {k1, k2};
      const bool kns[2] = {kn1, kn2};
      const double yss[2] = {y1, y2};
      for (int q = 0; q < 2; q++) {
        if (!kns[q]) continue;
        bool have = false;
        double bd = 0.0;
        int bi = -1;
        for (int ii = 0; ii < ni; ii++) {
          int i = idx[ii];
          double d = std::fabs(c[i].y - yss[q]);
          if (used[i] || !(d <= cfg.gate)) continue;
          if (!have || d < bd || (d == bd && i < bi)) { have = true; bd = d; bi = i; }
        }
        if (have) {
          if (ks[q] == k1) m1 = bi; else m2 = bi;
          used[bi] = true;
        }
      }
      if (!kn1) {
        double lim = !kn2 ? 4.0 : std::min(4.0, std::fabs(y2) - 2.0);
        int j = -1;
        for (int ii = 0; ii < ni && j < 0; ii++)
          if (!used[idx[ii]] && std::fabs(c[idx[ii]].y) < lim) j = idx[ii];
        if (j >= 0) { m1 = j; used[j] = true; }
      }
      bool have_ref = false;
      double ref = 0.0;
      if (m1 >= 0) { ref = std::fabs(c[m1].y); have_ref = true; }
      else if (kn1) { ref = std::fabs(y1); have_ref = true; }
      if (!kn2 && have_ref) {
        int j = -1;
        for (int ii = 0; ii < ni && j < 0; ii++) {
          int i = idx[ii];
          double w = std::fabs(c[i].y) - ref;
          if (!used[i] && 2.8 <= w && w <= 4.5) j = i;
        }
        if (j >= 0) { m2 = j; used[j] = true; }
      }
      if (m1 >= 0) stash(out, k1, x, c[m1].y, c[m1].s);
      if (m2 >= 0) stash(out, k2, x, c[m2].y, c[m2].s);
    }
  }
}

void edge_meas(const DetFrame& DF, const MapR& em, const MapR& lm, const pt_lane_config& cfg, LaneMeasOut& out) {
  for (int k = 0; k < 2; k++) { out.xs[k].clear(); out.ys[k].clear(); out.sg[k].clear(); }
  for (int xi = 0; xi < N_XMEAS; xi++) {
    double x = -20.0 + xi * 2.0;
    Cand c[256];
    int nc = DF.boundaries(1, x, c);
    const int sds[2] = {1, -1};      // EL, ER
    const int k1s[2] = {1, 2};       // L1, R1
    for (int e = 0; e < 2; e++) {
      int sd = sds[e];
      int idx[256], ni = 0;
      for (int i = 0; i < nc; i++)
        if (c[i].y * sd > 0) idx[ni++] = i;
      std::stable_sort(idx, idx + ni, [&](int a, int b) { return std::fabs(c[a].y) < std::fabs(c[b].y); });
      double ye, ve;
      em.get(e, x, ye, ve);
      int j = -1;
      if (ve < KNOWN) {
        bool have = false;
        double bd = 0.0;
        int bi = -1;
        for (int ii = 0; ii < ni; ii++) {
          int i = idx[ii];
          double d = std::fabs(c[i].y - ye);
          if (!(d <= cfg.edge_gate)) continue;
          if (!have || d < bd || (d == bd && i < bi)) { have = true; bd = d; bi = i; }
        }
        if (have) j = bi;
      } else {
        double lo = cfg.edge_min;
        double y1, v1;
        lm.get(k1s[e], x, y1, v1);
        if (v1 < KNOWN) lo = std::max(lo, std::fabs(y1) - 0.3);
        for (int ii = 0; ii < ni && j < 0; ii++) {
          double a = std::fabs(c[idx[ii]].y);
          if (lo <= a && a <= cfg.edge_max) j = idx[ii];
        }
      }
      if (j >= 0) stash(out, e, x, c[j].y, c[j].s);
    }
  }
}

// ================================================================================================ comma report
// -> per key (L2 L1 R1 R2) points in the ego frame; present[k] false when the line is not used
void comma_consume(const pt_comma_lanes& msg, const pt_lane_config& cfg, CommaOut& out) {
  for (int k = 0; k < 4; k++) { out.present[k] = false; out.x[k].clear(); out.y[k].clear(); out.sg[k].clear(); }
  for (int k = 0; k < msg.n_lines && k < 4; k++) {
    if (msg.prob[k] <= cfg.comma_pmin) continue;
    int cnt = 0;
    for (int i = 0; i < msg.n_pts[k]; i++)
      if (msg.x[k][i] >= cfg.comma_xmin && std::isfinite(msg.y[k][i])) cnt++;
    if (cnt < 2) continue;
    out.present[k] = true;
    for (int i = 0; i < msg.n_pts[k]; i++) {
      double x = msg.x[k][i], y = msg.y[k][i];
      if (x >= cfg.comma_xmin && std::isfinite(y)) {
        out.x[k].push_back(x + cfg.comma_cam_x);
        out.y[k].push_back(-y);
        out.sg[k].push_back(msg.std[k] + cfg.comma_p1 * x);
      }
    }
  }
}

// ================================================================================================ couplings
void lane_heading_update(RectTracker& trk, const MapR& lm, const pt_lane_config& L, double dt) {
  if (dt <= 0) return;   // no time passed: no new information
  double Rm = radians(L.c1_sig_deg) * radians(L.c1_sig_deg) * (REF_CYCLE_S / dt);
  const int sub = lm.sub;
  const int nco = (lm.ns + sub - 1) / sub;  // stations of the 4 m view
  double XS[PT_MAX_STATIONS];
  for (int i = 0; i < nco; i++) XS[i] = lm.XS[i * sub];
  for (int ti = 0; ti < trk.nt; ti++) {
    Track& t_ = trk.tracks[ti];
    int cls = t_.cls();
    if (!t_.has_rect || !(cls == 0 || cls == 1) || std::hypot(t_.rect.x[0], t_.rect.x[1]) > L.c1_max_r) continue;
    double x = t_.rect.x[0];
    if (!(XS[0] <= x && x < XS[nco - 1])) continue;
    int j = std::min(static_cast<int>(pyfloordiv(x - XS[0], XS[1] - XS[0])), nco - 2);
    bool have = false;
    double bd = 0.0, bang = 0.0;
    for (int k = 0; k < 4; k++) {
      double v0 = lm.var[k][j * sub], v1 = lm.var[k][(j + 1) * sub];
      if (v0 >= KNOWN || v1 >= KNOWN) continue;
      double ya = lm.y[k][j * sub], yb_ = lm.y[k][(j + 1) * sub];
      double xp[2] = {XS[j], XS[j + 1]}, fp[2] = {ya, yb_};
      double yb = np_interp(x, xp, fp, 2);
      double d = std::fabs(yb - t_.rect.x[1]);
      if (d < 6.0 && (!have || d < bd)) {
        have = true;
        bd = d;
        bang = std::atan2(yb_ - ya, XS[j + 1] - XS[j]);
      }
    }
    if (!have) continue;
    double d = pymod(bang - t_.rect.x[2] + PI / 2, PI) - PI / 2;
    if (std::fabs(d) > radians(L.c1_gate_deg)) continue;
    double Kg[7], row[7];
    for (int i = 0; i < 7; i++) { Kg[i] = t_.rect.P[i][2] / (t_.rect.P[2][2] + Rm); row[i] = t_.rect.P[2][i]; }
    for (int i = 0; i < 7; i++) t_.rect.x[i] = t_.rect.x[i] + Kg[i] * d;
    for (int i = 0; i < 7; i++)
      for (int q = 0; q < 7; q++) t_.rect.P[i][q] = t_.rect.P[i][q] - Kg[i] * row[q];
  }
}

// lane_strip(): the adjacent-lane strip from the 4 m snapshot (float32 values, as the reference's snapshot()); false =
// unknown
static bool lane_strip(const MapR& lm, int sd, double st[4][3]) {
  const int sub = lm.sub;
  int k1 = sd > 0 ? 1 : 2, k2 = sd > 0 ? 0 : 3;
  const int nco = (lm.ns + sub - 1) / sub;
  int idx[4];
  for (int q = 0; q < 4; q++) {
    int best = 0;
    double bd = std::fabs(lm.XS[0] - ZONE_STATIONS[q]);
    for (int i = 1; i < nco; i++) {
      double d = std::fabs(lm.XS[i * sub] - ZONE_STATIONS[q]);
      if (d < bd) { bd = d; best = i; }
    }
    idx[q] = best * sub;
  }
  const float known32 = static_cast<float>(KNOWN);
  const float lim32 = static_cast<float>(0.3);
  float y1[4], v1[4], y2[4], v2[4];
  for (int q = 0; q < 4; q++) {
    y1[q] = static_cast<float>(lm.y[k1][idx[q]]);
    v1[q] = static_cast<float>(lm.var[k1][idx[q]]);
    y2[q] = static_cast<float>(lm.y[k2][idx[q]]);
    v2[q] = static_cast<float>(lm.var[k2][idx[q]]);
  }
  for (int q = 0; q < 4; q++)
    if (v1[q] >= known32) return false;
  for (int q = 0; q < 4; q++)
    if (y1[q] * static_cast<float>(sd) <= lim32) return false;
  for (int q = 0; q < 4; q++) {
    double a = std::fabs(static_cast<double>(y1[q]));
    double w = std::fabs(static_cast<double>(y2[q])) - a;
    double b = (v2[q] < known32 && 2.8 <= w && w <= 4.5) ? std::fabs(static_cast<double>(y2[q])) : a + W_NOM;
    st[q][0] = ZONE_STATIONS[q];
    st[q][1] = a;
    st[q][2] = b;
  }
  return true;
}

static bool in_strip(const double poly[4][2], int sd, const double st[4][3], double x_lo, double x_hi) {
  double P[17][2];
  int np_ = 0;
  for (int i = 0; i < 4; i++) {
    const double* a = poly[i];
    const double* b = poly[(i + 1) % 4];
    const double ts[4] = {0.0, 0.25, 0.5, 0.75};
    for (int q = 0; q < 4; q++) {
      P[np_][0] = a[0] + (b[0] - a[0]) * ts[q];
      P[np_][1] = a[1] + (b[1] - a[1]) * ts[q];
      np_++;
    }
  }
  double mx[4] = {poly[0][0], poly[1][0], poly[2][0], poly[3][0]};
  double my[4] = {poly[0][1], poly[1][1], poly[2][1], poly[3][1]};
  P[np_][0] = np_sum(mx, 4) / 4;
  P[np_][1] = np_sum(my, 4) / 4;
  np_++;
  double xs[4], yi[4], yo[4];
  for (int q = 0; q < 4; q++) { xs[q] = st[q][0]; yi[q] = st[q][1]; yo[q] = st[q][2]; }
  for (int i = 0; i < np_; i++) {
    if (!(x_lo <= P[i][0] && P[i][0] <= x_hi)) continue;
    double y = P[i][1] * sd;
    if (np_interp(P[i][0], xs, yi, 4) < y && y < np_interp(P[i][0], xs, yo, 4)) return true;
  }
  return false;
}

void lane_zone(const MapR& lm, const OutRec* outs, int nouts, int sd, const pt_zone_config& zc, LaneZone& lz) {
  double st[4][3];
  bool known = lane_strip(lm, sd, st);
  lz.has_strip = known;
  if (known)
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 3; j++) lz.strip[i][j] = st[i][j];
  bool occ = false;
  double x0, x1, y0, y1;
  zone_bsz(zc, sd, x0, x1, y0, y1);   // the strip is judged over the zone's own fore-aft extent (one definition: ZoneConfig)
  for (int i = 0; i < nouts; i++) {
    double s[5];
    bool has;
    rect_state(outs[i], s, has);
    bool finite = true;  // F.1: a track whose position is not a number is no evidence that the lane is free
    for (int k = 0; k < 5; k++) finite = finite && std::isfinite(s[k]);
    if (!finite) { occ = true; break; }
    double poly[4][2];
    rect_corners(s, s[2], s[4], s[3], poly);
    bool hit = known ? in_strip(poly, sd, st, x0, x1) : overlap_axis_rect(poly, x0, x1, y0, y1);
    if (hit) { occ = true; break; }
  }
  lz.mode_rect = !known;
  lz.occ = occ;
}

}  // namespace pt
