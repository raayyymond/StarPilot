// Port of track/zone.py (zone probability, decision rule) and the rect_state / heading helpers of track/geometry.py.
#include "internal.hpp"

#include <algorithm>

namespace pt {

// default_rng(0).normal(size=(48, 3)) of the research, frozen in the reference as literals (zone.Z_TABLE)
const double Z_TABLE[48][3] = {
  {0.1257302210933933, -0.1321048632913019, 0.6404226504432821},
  {0.10490011715303971, -0.535669373161111, 0.36159505490948474},
  {1.3040000451301372, 0.9470809631292422, -0.7037352358069926},
  {-1.2654214710460525, -0.6232744625373522, 0.0413259793472436},
  {-2.3250307746388343, -0.21879166393254573, -1.2459109472530652},
  {-0.7322673547034516, -0.5442589828573099, -0.31630015636915454},
  {0.4116305363741328, 1.0425133694426776, -0.12853466294403426},
  {1.3664634705496859, -0.6651946734866135, 0.3515100700930197},
  {0.9034701816518086, 0.09401229776087457, -0.7434992493538084},
  {-0.9217253762584194, -0.45772582566733916, 0.2201951234700494},
  {-1.009618183538736, -0.20917557487171307, -0.15922500991447772},
  {0.5408455846858077, 0.2146591225063409, 0.3553727090399214},
  {-0.6538286094183394, -0.12961363369276946, 0.7839754700613295},
  {1.4934311452207607, -1.2590655321041202, 1.5139237747390626},
  {1.3458754237823045, 0.7813114007004275, 0.2644556303293035},
  {-0.3139228145364278, 1.4580206835369587, 1.9602583164499647},
  {1.801634869866125, 1.31510376473437, 0.357380410658956},
  {-1.2083186322821715, -0.004454133120083229, 0.6564749350763358},
  {-1.2883614637495544, 0.39512206018200824, 0.42986369482223},
  {0.6960427239628685, -1.184117966757189, -0.6617025720390349},
  {-0.43643524714322124, -1.169801907772864, 1.739367877130134},
  {-0.4959107284421519, 0.3289696294602021, -0.258572545473924},
  {1.5834728788021222, 1.3203609870818391, 0.6333526228249152},
  {-2.2035098806466507, 0.05202897425988651, 0.6836861907765345},
  {1.0039615758421696, -0.6179070447076008, 1.8220113633283233},
  {-1.3204309700132935, -0.6615280218152191, 0.9350499881140221},
  {0.049054613825311656, 2.002392583645255, 0.18851919251246557},
  {-0.6331940901922267, -0.37756350523280824, -1.0911461176191954},
  {-1.277680166386608, 0.6304114907682319, 0.5811658124128057},
  {1.294558819441117, -0.7546057912599311, 1.689107452443673},
  {-0.2873877078086663, 1.5744082788445868, -0.4327858471825968},
  {-0.735483292342275, 0.24978537155866684, 1.0314530848694723},
  {0.16100957671534466, -0.5855288241233366, -1.341219714076669},
  {-1.401520214917428, 0.5026828498748657, 0.989713033285805},
  {-0.1642945926252907, -1.0743648582284346, 0.8730421526217066},
  {-1.2803939447145731, -0.7130680950592722, 0.6210178535400985},
  {-2.2501411735745918, 0.38636959756630584, -0.5816408364095031},
  {0.10927969747781388, -0.07570152622082311, 0.20211439504395987},
  {0.6941719367070082, -0.7583697508984092, 1.4209820223119163},
  {0.726093788947765, 0.843732662303268, 1.1648639811110282},
  {0.7875882217058694, 0.844078680578592, 0.07559361074288512},
  {-1.4267738509897323, -0.13504510003701392, -0.7695146401767057},
  {-1.4227417685154136, 0.25845279091298756, -0.5685494541476426},
  {-1.0298044380114637, -1.0430010800715654, 0.26841707970891465},
  {0.35867194917034445, 1.3224574697668332, -0.013914668524093734},
  {1.0418397592128221, 1.4022648267725224, 1.1501656361496921},
  {-2.3653039062769743, 1.228683719203421, 0.33962000824864264},
  {0.42377135285334727, 0.37122741773625884, 0.3827571602707609},
};

void zone_bsz(const pt_zone_config& z, int side, double& x0, double& x1, double& y0, double& y1) {
  double a = z.ego_half_width + z.lat_min;
  double b = z.ego_half_width + z.lat_max;
  x0 = z.ego_rear - z.bsz_behind;
  x1 = z.ego_front;
  if (side > 0) { y0 = a; y1 = b; } else { y0 = -b; y1 = -a; }
}

int zone_rule(const pt_zone_config& zc, int side, const OutRec* outs, int nouts, double t, double th, SideZoneState& zs, pt_zone_out& Z) {
  double x0, x1, y0, y1;
  zone_bsz(zc, side, x0, x1, y0, y1);
  double q = 1.0, newest = 0.0;
  bool held = false, now = false, hidden = false, occluded = false, any = false;
  std::vector<SideZoneState::Seen> seen;
  for (int i = 0; i < nouts; i++) {
    const OutRec& o = outs[i];
    const double po = p_overlap(o, x0, x1, y0, y1, zc.scale);
    const double pe = std::isfinite(o.p_exist) ? std::min(1.0, o.p_exist) : 1.0;  // F.1: a non-finite existence counts as certain
    const double t_seen = zc.unseen_in_s >= 0 ? o.t_seen : t;    // < 0: the unseen rule is off (the research-parity tests)
    const double age = t - t_seen;
    SideZoneState::Seen rec{o.id, t_seen, pe * po >= zc.p_on};
    for (const auto& r : zs.seen)
      if (r.id == o.id && !(t_seen > r.t_seen)) rec = r;
    seen.push_back(rec);
    for (auto g = zs.gone.begin(); g != zs.gone.end(); ++g)
      if (g->id == o.id && t_seen > g->t_seen) {
        zs.gone.erase(g);          // the same road user, detected again: nothing has vanished
        break;
      }
    const bool still_in = rec.was_in && po >= zc.p_on;
    auto lost = std::find_if(zs.lost.begin(), zs.lost.end(), [&o](const SideZoneState::Lost& l) { return l.id == o.id; });
    if (still_in && age > zc.unseen_out_s + 1e-6) {
      if (lost == zs.lost.end()) zs.lost.push_back({o.id, rec.t_seen});
      else lost->t_seen = rec.t_seen;
    } else if (lost != zs.lost.end()) {
      zs.lost.erase(lost);       // seen again, or predicted to have left
    }
    double part = 0.0;
    if (still_in && age <= zc.unseen_in_s + 1e-6) {
      part = std::max(pe * po, zc.p_on);
      held = true;
    } else if (age <= zc.unseen_out_s + 1e-6) {
      part = pe * po;
    } else {
      occluded = occluded || (still_in && o.hidden);
      // last seen outside, predicted inside by now: too old to raise `occupied` (TH-2), too recent to call the side empty
      hidden = hidden || (!rec.was_in && po >= zc.p_on && age <= zc.unseen_in_s + 1e-6);
    }
    if (part > 0) {
      q *= 1.0 - part;
      Z.ids[Z.n_ids++] = o.id;
      now = now || rec.was_in || age <= zc.hold_tol_s;
      newest = any ? std::max(newest, t_seen) : t_seen;
      any = true;
    }
  }
  zs.seen.swap(seen);
  for (auto l = zs.lost.begin(); l != zs.lost.end();) {
    const bool present = std::any_of(zs.seen.begin(), zs.seen.end(), [&l](const SideZoneState::Seen& r) { return r.id == l->id; });
    if (!present || t - l->t_seen > zc.unseen_in_s + 1e-6) {
      auto g = std::find_if(zs.gone.begin(), zs.gone.end(), [&l](const SideZoneState::Lost& x) { return x.id == l->id; });
      if (g == zs.gone.end()) zs.gone.push_back(*l);
      else g->t_seen = l->t_seen;
    }
    if (present) ++l;
    else l = zs.lost.erase(l);
  }
  const auto older = [](const SideZoneState::Lost& a, const SideZoneState::Lost& b) { return a.t_seen < b.t_seen; };
  while (zs.gone.size() > 8) zs.gone.erase(std::min_element(zs.gone.begin(), zs.gone.end(), older));     // zone.py VANISHED_MAX
  Z.vanished_t = zs.gone.empty() ? -1.0 : std::max_element(zs.gone.begin(), zs.gone.end(), older)->t_seen;
  const double p = 1.0 - q;
  const bool raw_on = held || p >= zc.p_on;
  if (raw_on) {
    // the hold timer starts now, except when only unseen tracks that were never in the zone raise it: then from their last detection
    const double start = (held || now) ? th : std::min(th, newest + (th - t));
    zs.last_on_t = zs.has_last_on ? std::max(zs.last_on_t, start) : start;
    zs.has_last_on = true;
  }
  Z.p_occupied = p;
  Z.raw_on = raw_on;
  Z.on_hold = raw_on || (zs.has_last_on && th - zs.last_on_t <= zc.hold_s + zc.hold_tol_s);
  return hidden ? 1 : (occluded ? 2 : 0);    // the reason of an `unknown`: "hidden" / "occluded" (zone.py)
}

// rect_state(): (x, y, heading, L, W) and has_rect (the filter state when present, else the point state; `has` then
// means "a heading is known" exactly as in the reference)
void rect_state(const OutRec& o, double s[5], bool& has) {
  if (o.has_rect) {
    for (int i = 0; i < 5; i++) s[i] = o.rect[i];
    has = true;
    return;
  }
  double hd = 0.0;
  bool have_hd = false;
  if (std::hypot(o.x[2], o.x[3]) > 2.0) { hd = std::atan2(o.x[3], o.x[2]); have_hd = true; }
  else if (o.has_yaw) { hd = o.yaw; have_hd = true; }
  double w0, l0;
  prior_wl(o.cls, w0, l0);
  s[0] = o.x[0]; s[1] = o.x[1]; s[2] = have_hd ? hd : 0.0; s[3] = l0; s[4] = w0;
  (void)have_hd;
  has = false;
}

// one published estimate, one footprint per track (K4 of docs/POD_TRACKER_LATENCY_ONE_STATE.md): the rectangle state when the track publishes one
// (publish-time gate P withholds a runaway rectangle), else the point state with the class-size box
double p_overlap(const OutRec& o, double x0, double x1, double y0, double y1, double scale) {
  // F.1: a state whose position is not a number is no evidence that the zone is empty (a NaN comparison reads `no overlap`)
  if (!std::isfinite(o.x[0]) || !std::isfinite(o.x[1])) return 1.0;
  if (o.has_rect)
    for (int i = 0; i < 5; i++)
      if (!std::isfinite(o.rect[i])) return 1.0;
  double s[5];
  bool has;
  rect_state(o, s, has);
  double P[3][3];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) P[i][j] = 0.0;
  if (has && o.has_rect) {
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) P[i][j] = (o.rect_P[i * 3 + j] * scale) * scale;
  } else {
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 2; j++) P[i][j] = (o.P2[i * 2 + j] * scale) * scale;
  }
  bool finite = true;
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) finite = finite && std::isfinite(P[i][j]);
  bool sym = true;
  for (int i = 0; i < 3; i++)
    for (int j = i + 1; j < 3; j++) sym = sym && std::fabs(P[i][j] - P[j][i]) <= 1e-6 * (1.0 + std::fabs(P[i][j]) + std::fabs(P[j][i]));
  // The covariance must be representable BEFORE it may bound anything: finite, symmetric, position variance within 200^2 and a Cholesky factor of the
  // floored matrix.  A track whose uncertainty cannot be represented is no evidence that the zone is empty: never quick-rejected nearer than
  // max(8 m, half diagonal), and overlapping (probability 1) within that reach.
  double dx = std::max(std::max(x0 - s[0], 0.0), s[0] - x1);
  double dy = std::max(std::max(y0 - s[1], 0.0), s[1] - y1);
  double reach = 0.5 * std::hypot(s[3], s[4]);
  double L[3][3];
  bool ok = finite && sym && std::max(P[0][0], P[1][1]) <= (200.0 * 200.0) * scale * scale;
  if (ok) {
    const double r1 = radians(1.0);
    P[0][0] += 0.1 * 0.1;
    P[1][1] += 0.1 * 0.1;
    P[2][2] += r1 * r1;
    ok = cholesky3(P, L);
  }
  if (!ok) return std::hypot(dx, dy) > std::max(reach, 8.0) ? 0.0 : 1.0;
  static const double z_max = [] {
    double m = 0.0;
    for (int zi = 0; zi < 48; zi++) m = std::max(m, std::sqrt(Z_TABLE[zi][0] * Z_TABLE[zi][0] + Z_TABLE[zi][1] * Z_TABLE[zi][1] + Z_TABLE[zi][2] * Z_TABLE[zi][2]));
    return m;
  }();
  // P[0][0], P[1][1] now include the 0.1^2 floor
  reach += z_max * std::sqrt(P[0][0] + P[1][1]) + 1e-9;
  if (std::hypot(dx, dy) > reach) return 0.0;
  int hit = 0;
  for (int zi = 0; zi < 48; zi++) {
    const double* z = Z_TABLE[zi];
    double d[3];
    for (int i = 0; i < 3; i++) {
      double acc = 0.0;
      for (int j = 0; j < 3; j++) acc = std::fma(L[i][j], z[j], acc);  // 3x3 @ 3 (OpenBLAS gemv: last-bit differences only)
      d[i] = acc;
    }
    double c[2] = {s[0] + d[0], s[1] + d[1]};
    double poly[4][2];
    rect_corners(c, s[2] + d[2], s[4], s[3], poly);
    if (overlap_axis_rect(poly, x0, x1, y0, y1)) hit++;
  }
  return hit / 48.0;
}

// ---------------------------------------------------------------- the raw-box guard (zone.py boxes_block)
void prune_box_votes(std::vector<BoxVote>& votes, double t) {
  size_t k = 0;
  for (const BoxVote& v : votes)
    if (v.t > t - 2 * 0.5) votes[k++] = v;
  votes.resize(k);
}

void add_box_vote(std::vector<BoxVote>& votes, double t, int cls, double score, double x, double y) {
  if (score >= 0.45 && (cls == 0 || cls == 1 || cls == 2 || cls == 4)) votes.push_back(BoxVote{t, x, y});
}

bool boxes_block(const std::vector<BoxVote>& votes, double t, const pt_zone_config& zc, int side, int n) {
  if (n <= 0) return false;
  const double y0 = zc.ego_half_width + zc.lat_min, y1 = zc.ego_half_width + zc.lat_max;
  const double x0 = zc.ego_rear - zc.bsz_behind, x1 = zc.ego_front;
  const double lo = side > 0 ? y0 : -y1, hi = side > 0 ? y1 : -y0;
  const double hl = 2.1, hw = 0.9, d = 0.3;
  int k = 0;
  for (const BoxVote& v : votes)
    if (v.t <= t + 1e-6 && t - v.t <= 0.5 + 1e-6 && std::min(v.x + hl, x1) - std::max(v.x - hl, x0) >= d &&
        std::min(v.y + hw, hi) - std::max(v.y - hw, lo) >= d)
      k++;
  return k >= n;
}

}  // namespace pt
