// Package 2 (world_filters.hpp): track/world/filters.py and track/world/shape.py, rule for rule.  Owner: W2.
//
// Where Python would raise, these void functions cannot say so (the header has no error return); see each place.  No allocation anywhere.
#include "world_filters.hpp"

namespace ptw {
namespace {

// Python's max(a, b) / min(a, b) keep the first argument unless the second is strictly larger / smaller (this decides what NaN does).
inline double py_max(double a, double b) { return b > a ? b : a; }
inline double py_min(double a, double b) { return b < a ? b : a; }
// numpy's maximum / minimum pass a NaN on.
inline double np_max(double a, double b) { return (a >= b || std::isnan(a)) ? a : b; }
inline double np_min(double a, double b) { return (a <= b || std::isnan(a)) ? a : b; }

template <int N> inline pt::Mat<N, N> load(const double (*P)[N]) {
  pt::Mat<N, N> m;
  for (int i = 0; i < N; i++)
    for (int j = 0; j < N; j++) m.a[i][j] = P[i][j];
  return m;
}

// shape.BINS = arange(72) * 2 * pi / 72 and its cosines / sines.
struct Bins {
  double a[NB], c[NB], s[NB];
  Bins() {
    for (int i = 0; i < NB; i++) {
      a[i] = static_cast<double>(2 * i) * PI / NB;
      c[i] = std::cos(a[i]);
      s[i] = std::sin(a[i]);
    }
  }
};
const Bins& bins() {
  static const Bins b;
  return b;
}

// shape.GRID: 8 x 4 sample points of a footprint (numpy linspace: i * step + start, the last one exactly the end).
struct Grid {
  double x[32], y[32];
  Grid() {
    double gx[8], gy[4];
    for (int i = 0; i < 8; i++) gx[i] = -0.45 + i * ((0.45 - -0.45) / 7);
    gx[7] = 0.45;
    for (int i = 0; i < 4; i++) gy[i] = -0.42 + i * ((0.42 - -0.42) / 3);
    gy[3] = 0.42;
    for (int j = 0; j < 4; j++)
      for (int i = 0; i < 8; i++) { x[8 * j + i] = gx[i]; y[8 * j + i] = gy[j]; }
  }
};
const Grid& grid() {
  static const Grid g;
  return g;
}

// (v ptp) of the four values
inline double ptp4(const double* v) {
  double hi = v[0], lo = v[0];
  for (int i = 1; i < 4; i++) { hi = np_max(hi, v[i]); lo = np_min(lo, v[i]); }
  return hi - lo;
}

}  // namespace

void start_states(const double O[2], double az, double R, double sa, double sr, double sb, double psi, const WorldCfg& c, Track& k) {
  const double j[2] = {std::cos(az), std::sin(az)};
  const double q[2] = {-j[1], j[0]};
  const double along = R * R * (sr * sr + sb * sb), across = (R * sa) * (R * sa);
  double A[2][2];
  for (int i = 0; i < 2; i++)
    for (int l = 0; l < 2; l++) A[i][l] = along * (j[i] * j[l]) + across * (q[i] * q[l]);
  const double p[2] = {O[0] + R * j[0], O[1] + R * j[1]};
  const double e[2] = {std::cos(psi), std::sin(psi)};
  const double f[2] = {-e[1], e[0]};
  const double va = c.v0_along * c.v0_along, vc = c.v0_across * c.v0_across;
  const double cross = -R * (sb * sb);
  for (int i = 0; i < 3; i++)
    for (int l = 0; l < 3; l++) k.PS[i][l] = 0.0;
  for (int i = 0; i < 5; i++)
    for (int l = 0; l < 5; l++) k.PM[i][l] = 0.0;
  k.xS[0] = p[0]; k.xS[1] = p[1]; k.xS[2] = 0.0;
  k.xM[0] = p[0]; k.xM[1] = p[1]; k.xM[2] = 0.0; k.xM[3] = 0.0; k.xM[4] = 0.0;
  for (int i = 0; i < 2; i++) {
    for (int l = 0; l < 2; l++) {
      k.PS[i][l] = A[i][l];
      k.PM[i][l] = A[i][l];
      k.PM[2 + i][2 + l] = va * (e[i] * e[l]) + vc * (f[i] * f[l]);
    }
    k.PS[i][2] = k.PS[2][i] = cross * j[i];
    k.PM[i][4] = k.PM[4][i] = cross * j[i];
  }
  k.PS[2][2] = sb * sb;
  k.PM[4][4] = sb * sb;
}

void predict(Track& k, double dt, const WorldCfg& c) {
  k.PS[0][0] += c.q_stand * c.q_stand * dt;
  k.PS[1][1] += c.q_stand * c.q_stand * dt;
  pt::Mat<5, 5> F = pt::eye<5>();
  F.a[0][2] = F.a[1][3] = dt;
  double x[5];
  pt::mv(F, k.xM, x);
  for (int i = 0; i < 5; i++) k.xM[i] = x[i];
  const double q = c.acc * c.acc * dt;
  pt::Mat<5, 5> P = pt::mm(pt::mm(F, load<5>(k.PM)), pt::tr(F));
  for (int i = 0; i < 2; i++) {
    P.a[i][i] += q * dt * dt / 3;
    P.a[i][i + 2] += q * dt / 2;
    P.a[i + 2][i] += q * dt / 2;
    P.a[i + 2][i + 2] += q;
  }
  for (int i = 0; i < 5; i++)
    for (int l = 0; l < 5; l++) k.PM[i][l] = P.a[i][l];
  k.p_stand = 0.5 + (k.p_stand - 0.5) * std::exp(-c.switch_rate * dt);
}

namespace {
template <int N> void forget_one(double* x, double (*P)[N], double keep, double sb) {
  const int i = N - 1;                                // b is the last entry of both states
  x[i] *= keep;
  for (int l = 0; l < N; l++) P[i][l] *= keep;
  for (int l = 0; l < N; l++) P[l][i] *= keep;
  P[i][i] += (1 - keep * keep) * (sb * sb);
}
}  // namespace

void forget_bias(Track& k, double keep, double sb) {
  if (keep >= 0.9999) return;
  forget_one<3>(k.xS, k.PS, keep, sb);
  forget_one<5>(k.xM, k.PM, keep, sb);
}

template <int N> Innov<N> innovation(const double x[N], const double P[N][N], double az, double lr, double sa, double sr, const double O[2], double lag) {
  constexpr int ib = N - 1;
  double px = x[0], py = x[1];
  const bool moved = N == 5 && lag != 0.0;
  if constexpr (N == 5) {
    if (moved) { px = px - x[2] * lag; py = py - x[3] * lag; }
  }
  const double dx = px - O[0], dy = py - O[1];
  const double r2 = py_max(dx * dx + dy * dy, 0.25);
  Innov<N> n{};
  n.H[0][0] = -dy / r2; n.H[0][1] = dx / r2;
  n.H[1][0] = dx / r2; n.H[1][1] = dy / r2;
  n.H[1][ib] = 1.0;
  if constexpr (N == 5) {
    if (moved)
      for (int i = 0; i < 2; i++) { n.H[i][2] = -lag * n.H[i][0]; n.H[i][3] = -lag * n.H[i][1]; }
  }
  n.y[0] = wrap(az - std::atan2(dy, dx));
  n.y[1] = lr - 0.5 * std::log(r2) - x[ib];
  n.Rn[0] = sa * sa; n.Rn[1] = sr * sr;
  pt::Mat<2, N> H;
  for (int i = 0; i < 2; i++)
    for (int l = 0; l < N; l++) H.a[i][l] = n.H[i][l];
  const pt::Mat<2, 2> S = pt::mm(pt::mm(H, load<N>(P)), pt::tr(H));
  for (int i = 0; i < 2; i++)
    for (int l = 0; l < 2; l++) n.S[i][l] = S.a[i][l] + (i == l ? n.Rn[i] : 0.0);
  n.det = n.S[0][0] * n.S[1][1] - n.S[0][1] * n.S[0][1];
  n.Si[0][0] = n.S[1][1] / n.det; n.Si[0][1] = -n.S[0][1] / n.det;
  n.Si[1][0] = -n.S[1][0] / n.det; n.Si[1][1] = n.S[0][0] / n.det;
  double ys[2];
  pt::Mat<2, 2> Si;
  for (int i = 0; i < 2; i++)
    for (int l = 0; l < 2; l++) Si.a[i][l] = n.Si[i][l];
  pt::vm(n.y, Si, ys);
  n.d2 = pt::dot(ys, n.y, 2);
  return n;
}

template <int N> void update(double x[N], double P[N][N], const Innov<N>& n, double gate) {
  pt::Mat<2, N> H;
  for (int i = 0; i < 2; i++)
    for (int l = 0; l < N; l++) H.a[i][l] = n.H[i][l];
  pt::Mat<2, 2> Rn = pt::zeros<2, 2>(), Si;
  Rn.a[0][0] = n.Rn[0]; Rn.a[1][1] = n.Rn[1];
  for (int i = 0; i < 2; i++)
    for (int l = 0; l < 2; l++) Si.a[i][l] = n.Si[i][l];
  const pt::Mat<N, N> P0 = load<N>(P);
  if (n.d2 > gate) {
    Rn = Rn * (n.d2 / gate);                          // the zeros too: 0 * inf is NaN, as in numpy
    const pt::Mat<2, 2> S = pt::mm(pt::mm(H, P0), pt::tr(H)) + Rn;
    if (!pt::inv<2>(S, Si)) {
      // np.linalg.inv raises here (the reference then resets).  No error return in the header: poison the state, so that the track is dropped
      // as non-finite.  Needs sa or sr = 0 or a broken P; the measurement model has floors on both.
      for (int i = 0; i < N; i++) x[i] = NaN;
      return;
    }
  }
  const pt::Mat<N, 2> K = pt::mm(pt::mm(P0, pt::tr(H)), Si);
  double dx[N];
  pt::mv(K, n.y, dx);
  for (int i = 0; i < N; i++) x[i] += dx[i];
  const pt::Mat<N, N> A = pt::eye<N>() - pt::mm(K, H);
  const pt::Mat<N, N> Q = pt::mm(pt::mm(A, P0), pt::tr(A)) + pt::mm(pt::mm(K, Rn), pt::tr(K));     // Joseph form
  for (int i = 0; i < N; i++)
    for (int l = 0; l < N; l++) P[i][l] = (Q.a[i][l] + Q.a[l][i]) / 2;
}

template <int N> double update_scalar(double x[N], double P[N][N], int i, double y, double var, double outlier) {
  double s = P[i][i] + var;
  const double d2 = y * y / s;
  const double out2 = outlier * outlier;
  if (d2 > out2) {
    var *= d2 / out2;
    s = P[i][i] + var;
  }
  double K[N], row[N];
  for (int l = 0; l < N; l++) { K[l] = P[l][i] / s; row[l] = P[i][l]; }
  for (int l = 0; l < N; l++) x[l] += K[l] * y;
  pt::Mat<N, N> Q;
  for (int l = 0; l < N; l++)
    for (int m = 0; m < N; m++) Q.a[l][m] = P[l][m] - K[l] * row[m];
  for (int l = 0; l < N; l++)
    for (int m = 0; m < N; m++) P[l][m] = (Q.a[l][m] + Q.a[m][l]) / 2;
  return s <= 0.0 ? NaN : d2 + std::log(s);           // math.log raises for s <= 0: NaN tells the caller
}

template Innov<3> innovation<3>(const double*, const double (*)[3], double, double, double, double, const double*, double);
template Innov<5> innovation<5>(const double*, const double (*)[5], double, double, double, double, const double*, double);
template void update<3>(double*, double (*)[3], const Innov<3>&, double);
template void update<5>(double*, double (*)[5], const Innov<5>&, double);
template double update_scalar<3>(double*, double (*)[3], int, double, double, double);
template double update_scalar<5>(double*, double (*)[5], int, double, double, double);

void shape_init(Track& k, double psi) {
  const Prior& pr = PRIOR[k.cls];
  for (double& v : k.hist) v = 0.0;
  k.L = pr.L; k.vL = pr.sL * pr.sL; k.W = pr.W; k.vW = pr.sW * pr.sW;
  k.h = psi;
  k.n_shape = 0;
}

namespace {
// One of length / width: `z` is this picture's reading, `sg` its sigma, (mu, s0) the class value and sigma.
void size_update(double& x0, double& V0, double z, double sg, double mu, double s0, const WorldCfg& c) {
  const double grown = s0 * c.sh_size_q;
  const double V = py_min(V0 + grown * grown, s0 * s0);
  x0 += c.size_pull * (mu - x0);
  const double K = V / (V + sg * sg);
  x0 = x0 + K * py_max(-c.sh_size_step, py_min(c.sh_size_step, z - x0));
  V0 = V * (1 - K);
}
}  // namespace

void shape_update(Track& k, const Box& b, const double O[2], double psi, const WorldCfg& c, const double* row_heading) {
  const double* pp = k.pos();
  const double p[2] = {pp[0], pp[1]};
  const double r = py_max(c.sh_r_min, std::hypot(p[0] - O[0], p[1] - O[1]));
  const Prior& pr = PRIOR[k.cls];
  const double v0 = k.vx(), v1 = k.vy();
  const double speed = std::hypot(v0, v1);
  if (k.cls != 0 && k.cls != 1) {
    k.h = speed > c.sh_move_min ? std::atan2(v1, v0) : psi;
    k.L = pr.L; k.W = pr.W;
    return;
  }
  const Bins& bn = bins();
  // the centre tells this picture's common elevation error; the corners are moved by it, then read as (across, along) of their ray
  const double shift = b.centre_ok ? (1.0 / r - 1.0 / b.R) : 0.0;
  double gR[4], ca[4], sa[4];
  bool ok[4], any = false, all = true;
  for (int i = 0; i < 4; i++) {
    gR[i] = 1.0 / np_max(1.0 / b.pR[i] + shift, 1.0 / (r + c.sh_corner_far));
    ok[i] = std::isfinite(gR[i]) && b.pok[i];
    any = any || ok[i];
    all = all && ok[i];
    ca[i] = std::cos(b.paz[i]);
    sa[i] = std::sin(b.paz[i]);
  }
  if (any) {
    double Lc[4], Wc[4], gRf[4], ll[NB];
    for (int i = 0; i < 4; i++) {
      Lc[i] = CORN[i][0] * k.L;
      Wc[i] = CORN[i][1] * k.W;
      gRf[i] = ok[i] ? gR[i] : 0.0;
    }
    const double sl = c.sh_along0 + c.sh_along_r * r;
    for (int h = 0; h < NB; h++) {
      double sum = 0.0;
      for (int i = 0; i < 4; i++) {
        double e = 0.0;
        if (ok[i]) {
          const double X = p[0] + bn.c[h] * Lc[i] - bn.s[h] * Wc[i] - O[0];
          const double Y = p[1] + bn.s[h] * Lc[i] + bn.c[h] * Wc[i] - O[1];
          const double across = -X * sa[i] + Y * ca[i];
          const double along = X * ca[i] + Y * sa[i] - gRf[i];
          const double u = across / c.sh_across, w = along / sl;
          e = np_min(u * u, c.sh_clip_across) + np_min(w * w, c.sh_clip_along);
        }
        sum += e;
      }
      ll[h] = -0.5 * sum;
    }
    double top = ll[0];
    for (int h = 1; h < NB; h++) top = np_max(top, ll[h]);
    for (int h = 0; h < NB; h++) k.hist[h] = k.hist[h] * c.heading_keep + c.heading_gain * (ll[h] - top);
    double m = k.hist[0];
    for (int h = 1; h < NB; h++) m = np_max(m, k.hist[h]);
    for (double& x : k.hist) x -= m;
    k.n_shape += 1;
  }
  double H[NB];
  for (int i = 0; i < NB; i++) H[i] = k.hist[i];
  if (!k.stand && speed > c.sh_vel_min) {
    const double a = std::atan2(v1, v0);
    const double vvar = py_max(py_max(k.PM[2][2], k.PM[3][3]), 0.0);
    const double sg = py_max(c.sh_vel_floor, c.sh_vel_k / speed + std::sqrt(vvar) / speed);
    for (int i = 0; i < NB; i++) {
      const double d = wrap(bn.a[i] - a) / sg;
      H[i] += np_max(-0.5 * (d * d), -c.sh_vel_clip);
    }
  }
  for (int i = 0; i < NB; i++)
    H[i] += c.sh_prior_axis * std::pow(np_max(std::cos(2 * (bn.a[i] - psi)), 0.0), 4.0) + c.sh_prior_quad * std::cos(4 * (bn.a[i] - psi));
  if (row_heading)
    for (int i = 0; i < NB; i++) H[i] += c.row_weight * std::cos(2 * (bn.a[i] - *row_heading));
  double top = H[0];
  for (int i = 1; i < NB; i++) top = np_max(top, H[i]);
  // tie (a mirrored run must pick the mirrored bin): the one nearest the shown heading, then our direction, then the lowest
  int best = -1;
  double bk = 0, bp = 0;
  for (int i = 0; i < NB; i++) {
    if (!(H[i] >= top - 1e-9)) continue;
    const double dk = std::fabs(wrap(bn.a[i] - k.h)), dp = std::fabs(wrap(bn.a[i] - psi));
    if (best < 0 || dk < bk || (dk == bk && dp < bp)) { best = i; bk = dk; bp = dp; }
  }
  // best < 0 only when H holds a NaN; the reference raises there (header: no error return).  Heading and size are left as they are.
  if (best < 0) return;
  const double a = H[(best + NB - 1) % NB], mid = H[best], cc = H[(best + 1) % NB];
  const double f = 0.5 * (a - cc) / py_min(a - 2 * mid + cc, -1e-6);
  double h = bn.a[best] + py_max(-0.5, py_min(0.5, f)) * 2 * PI / NB;
  if (row_heading && std::cos(h - k.h) < 0) h += PI;      // a row says the axis, not which end is the front
  const double turn = wrap(h - k.h);
  k.h = wrap(k.h + turn * ((k.n_shape < c.sh_quick_n || std::fabs(turn) > c.sh_quick_rad) ? 1.0 : c.sh_slow));
  if (!all) return;
  // size: read in the corrected footprint along / across the shown heading; slow, the class value is a permanent pull
  const double u[2] = {std::cos(k.h), std::sin(k.h)};
  const double w[2] = {-u[1], u[0]};
  pt::Mat<4, 2> q;
  for (int i = 0; i < 4; i++) {
    q.a[i][0] = O[0] + gR[i] * ca[i] - p[0];
    q.a[i][1] = O[1] + gR[i] * sa[i] - p[1];
  }
  const double asp = std::fabs(std::sin(b.az - k.h));
  const double sL = (c.sh_len0 + c.sh_size_r * r) / py_max(asp, c.sh_asp) * c.sh_size_k;
  const double sW = (c.sh_wid0 + c.sh_size_r * r) / py_max(std::sqrt(py_max(1 - asp * asp, 0.0)), c.sh_asp) * c.sh_size_k;
  double qu[4], qw[4];
  pt::mv(q, u, qu);
  pt::mv(q, w, qw);
  size_update(k.L, k.vL, ptp4(qu), sL, pr.L, pr.sL, c);
  size_update(k.W, k.vW, ptp4(qw), sW, pr.W, pr.sW, c);
}

double overlap(const double pa_in[2], double ha, double La, double Wa, const double pb_in[2], double hb, double Lb, double Wb) {
  const double *pa = pa_in, *pb = pb_in;
  if (La * Wa < Lb * Wb) {
    std::swap(pa, pb);
    std::swap(ha, hb);
    std::swap(La, Lb);
    std::swap(Wa, Wb);
  }
  const Grid& g = grid();
  const double cb = std::cos(hb), sb = std::sin(hb), ca = std::cos(ha), sa = std::sin(ha);
  const double d0 = pb[0] - pa[0], d1 = pb[1] - pa[1];
  int n = 0;
  for (int i = 0; i < 32; i++) {
    const double qx = g.x[i] * Lb, qy = g.y[i] * Wb;
    const double X = d0 + cb * qx - sb * qy;
    const double Y = d1 + sb * qx + cb * qy;
    n += (std::fabs(ca * X + sa * Y) < La / 2) && (std::fabs(-sa * X + ca * Y) < Wa / 2);
  }
  return n / 32.0;
}

double keep_off_ego(double x, double y, double h, double L, double W, const pt_zone_config& z) {
  const double c = std::fabs(std::cos(h)), s = std::fabs(std::sin(h));
  const double ex = (c * L + s * W) / 2, ey = (s * L + c * W) / 2;
  if (x + ex <= z.ego_rear || x - ex >= z.ego_front) return y;
  const double side = y >= 0 ? 1.0 : -1.0;
  // half extent across our car of the part of the footprint that is level with our body
  const double cn = std::cos(h), sn = std::sin(h);
  double cx[4], cy[4];
  for (int i = 0; i < 4; i++) {
    const double a = CORN[i][0], b = CORN[i][1];
    cx[i] = x + cn * a * L - sn * b * W;
    cy[i] = y + sn * a * L + cn * b * W;
  }
  double inner = 0.0;
  bool found = false;
  for (int i = 0; i < 4; i++) {
    const int j = (i + 1) % 4;
    for (int m = 0; m < 9; m++) {                     // 9 points per edge: sampling resolution
      const double u = m * 0.125;                     // np.linspace(0, 1, 9)
      const double rx = cx[i] + (cx[j] - cx[i]) * u, ry = cy[i] + (cy[j] - cy[i]) * u;
      if (z.ego_rear <= rx && rx <= z.ego_front) {
        inner = found ? py_min(inner, side * ry) : side * ry;
        found = true;
      }
    }
  }
  if (!found) return y;
  const double push = z.ego_half_width - inner;
  if (push <= 0 || std::fabs(y) > z.ego_half_width + ey + ex) return y;
  return y + side * push;
}

}  // namespace ptw
