// Internal declarations shared by the translation units of the tracker core.  Module names follow the Python reference
// (openpilot/starpilot/sidepod/track/<module>.py); every function names the Python function it ports.
#pragma once
#include <cmath>
#include <deque>
#include <memory>
#include <map>
#include <vector>

#include "../podtrack.h"
#include "../podtrack_comp.h"
#include "../podtrack_near.h"
#include "../podtrack_timing.h"
#include "numerics.hpp"

namespace pt {

constexpr int MAXC = PT_MAX_CAMERAS;
constexpr int MAXT = PT_MAX_TRACKS;
constexpr int NRMAX = 24;  // longest residual vector (5 keypoints x 2 + priors, or 10 + 6 temporal terms)

// ================================================================================================ measurement.py
extern const double B_SIGMA;
constexpr double DET_CONF = 0.2;
constexpr double BORDER = 12.0;
constexpr double RECT_IMG_MIN = 10.0;

struct CamGeom {  // measurement.CamGeom (+ rect_fit.cam_setup: the same numbers)
  double K[3][3], Kinv[3][3], n[3], h;
  double rt[3], fw[3];
  int W, H;
  double M[2][3], b[2];  // camera 3D -> vehicle 2D (linear part, offset)
  void init(const double K9[9], const double n3[3], double hh, int w, int hgt);
  void set_vehicle(const double M6[6], const double b2[2]);
  void plane_to_3d(const double p[2], double P[3]) const;
  void to_vehicle(const double P3[3], const double R2[2][2], double zv[2], double Rv[2][2]) const;
  bool ground_px(double u, double v, double p[2], double P[3]) const;
};

struct IP {  // (keypoint index, plane point)
  int i;
  double p[2];
};

struct MeasureOut {
  double z[2], R[2][2], P3[3];
  int kind;  // 0 box, 1 centre, 2 rect, 3 rect_clip, 4 rect_img
  bool has_yaw;
  double yaw;
  int n_conf;
  bool clipped, plane;
  bool has_c_size;
  double c_size[3];
};

void plane_basis(const double n[3], double rt[3], double fw[3]);
void covariance(const double p[2], int kind, double score, int n_conf, bool clipped, double R[2][2]);
bool measure(const double box[4], double score, int cls, const double kpts[5][3], const CamGeom& cam, double kconf,
             bool use_rect_img, bool want_size, MeasureOut& out);
bool fit_rect(const IP* corner, int nc, const IP* border, int nb, const double* centre, double w, double l, double out[4]);
bool fit_rect_img(const double uv[5][2], const int* idx, int nidx, const double K[3][3], const double n[3], const double rt[3],
                  const double fw[3], double w, double l, const double c0[3], double psi0, double c_out[3], double* rms);
extern const double PRIOR_WL[5][2];
inline void prior_wl(int cls, double& w, double& l) {
  if (cls >= 0 && cls <= 4) { w = PRIOR_WL[cls][0]; l = PRIOR_WL[cls][1]; } else { w = 1.93; l = 4.62; }
}

// plane_state.py
struct CamPlaneEstimator {
  double n0[3], h, rt[3], fw[3];
  double w[3];
  double Q0[3][3], P[3][3];
  bool has_t;
  double t;
  double omega_imu[2];
  int n_obs;
  void init(const double n0_[3], double h_, const double rt_[3], const double fw_[3]);
  void predict(double t_);
  void set_imu(const double om[2]) { omega_imu[0] = om[0]; omega_imu[1] = om[1]; }
  bool observe(const double c[3]);
  void normal(double n[3]) const;
  void rebase(const double n0_[3], double h_, const double rt_[3], const double fw_[3]);
  double height() const { return h + w[2]; }
  double pitch_sigma() const { return std::sqrt(std::max(P[0][0], 0.0)); }
};
void imu_omega(const double g_now[3], const double g_mean[3], const double rt[3], const double fw[3], double om[2]);
constexpr double PLANE_SIG0 = 0.0073;
// process noise as rates (docs/POD_TRACKER_NOISE.md): variance per second = s^2 x NOISE_REF_S; REF_CYCLE_S = the research cycle
constexpr double NOISE_REF_S = 0.02007;
constexpr double REF_CYCLE_S = 0.1;
constexpr double CYCLE_REF_S = 0.1;   // docs/POD_TRACKER_TIMING.md E.3: the cycle of the product
constexpr double GAP_RESET_S = 2.0;   // a step this long after the previous cycle restarts the tracker
constexpr double MERGE_HOLD_S = 0.030;   // duplicate-track merge: agreement without a break for this long (research: 3 batches)
constexpr double RECT_GATE_M = 4.0, RECT_GATE_REL = 0.3;   // publish-time gate P: a rectangle farther than max(4 m, 0.3 x range) from its track's point state is not published
constexpr double BOX_W = 0.5;   // image-box velocity smoothing: weight of the new value at every hit of the same camera (constant, docs/POD_TRACKER_TIMING.md B)

// ================================================================================================ kalman.py
struct EgoMotion {
  double dt, dx, dy, dpsi, speed, yaw_rate, q_d, q_e;   // q_d (m^2/s), q_e (rad^2/s): ego translation / yaw variance rates
  void set(double dt_, double dx_, double dy_, double dpsi_, bool has_speed, double speed_, bool has_yr, double yr_);
  static EgoMotion zero();
  static EgoMotion from_can_imu(double speed, double yaw_rate, double dt);
};

struct KF {
  int cls;
  double x[5];
  double P[5][5];
  int src;  // camera index or -1
  double q_scale;
  void init(const double z[2], const double R[2][2], const double hb[2], int cls_, const double v0[2], const double sig_v0[2]);
  void reset_bias();
  void acc_sigma(double& lon, double& lat, double& sp) const;
  void predict(const EgoMotion& ego);
  void clamp_speed();
  double mahalanobis(const double z[2], const double R[2][2], const double hb[2]) const;
  double implied_accel(const double z[2], const double R[2][2], const double hb[2], double dt_since) const;
  double update(const double z[2], const double R_in[2][2], const double hb[2], double floor_);
  void sa_matrix(double Sa[2][2]) const;   // acceleration variance matrix in the current axes (before NOISE_REF_S)
};
void bias_col(const double p[2], const double cam_v[2], double h, double out[2]);
double acc_limit_lon(int cls);

// ================================================================================================ rect_fit.py / rect_kf.py
struct Constraint {
  int typ;  // 0 corner, 1 centre, 2 border
  int j;
  double g[2];
  double Wm[2][2];
  double S[2][2];
};
struct Cons {
  int n = 0;
  Constraint c[5];
};
struct Prior {  // (L0, W0), (sL, sW)
  double L0, W0, sL, sW;
};
Prior prior_get(bool line2, int cls);

void pix_to_plane_ok(const CamGeom& cam, const double q[2], bool& ok, double xy[2], double J[2][2]);
void rf_prep(const double kpts[5][3], const CamGeom& cam, const double box[4], double sig_scale, Cons& cons);
int rf_residuals(const double s[6], const Cons& cons, const double cam_xy[2], double h, const double* priors /*6 or null*/,
                 const double* x_pred /*6 or null*/, const double* Linv /*6x6 or null*/, double* r);
struct FitResult {
  double s[6];
  double info[6][6];
  double cost;
  int n_corner, n_border;
  bool centre;
};
struct FitOpts {
  bool has_init = false;
  double init[3] = {0, 0, 0};
  bool fixed_size = false;
  bool free_dh = true;
  const double* x_pred = nullptr;  // 6
  const double* P_pred = nullptr;  // 6x6 row-major
  double sig_scale = 1.0;
  bool line2 = true;
};
bool rf_fit(const double kpts[5][3], int cls, const CamGeom& cam, const double box[4], const FitOpts& o, FitResult& out);
double sig_dh(double rng, double scale);
// rect_fit.cov_ok: may a rectangle filter start / update from this covariance (inverse of a fit information matrix)?
// Cholesky of the lower triangle succeeds AND trace(P[:3,:3]) <= max(100, |s[:2]|^2).  Exposed to the test API.
bool rf_cov_ok(const double P[6][6], const double s[6]);

struct RectKFConfigI {
  bool fixed_size, no_dh;
  double sig_scale, size_anchor;
};
struct RectKF {
  double x[7];
  double P[7][7];
  int n;
  void init(const double s6[6], const double P6[6][6], double v0);
  void predict(double dt, const double d[2], double dpsi, const RectKFConfigI& cfg);
  bool update(const double kpts[5][3], int cls, const CamGeom& cam, const double box[4], const RectKFConfigI& cfg, bool line2);
};

// ================================================================================================ geometry.py
void rect_corners(const double p[2], double yaw, double w, double l, double C[4][2]);
bool overlap_axis_rect(const double poly[4][2], double x0, double x1, double y0, double y1);
double rect_gap(const double p[2], double yaw, double w, double l, double q[2]);

// ================================================================================================ ego.py / views.py
struct EgoTrack {
  static constexpr int CAP = 2048;
  static constexpr double KEEP_S = 6.0;
  double t[CAP], x[CAP], y[CAP], yaw[CAP], v[CAP], w[CAP];
  int n;
  bool use_pose, has_last;
  double last_t;
  int dropped;
  std::vector<const pt_ego_sample*> order;       // scratch
  mutable std::vector<double> sc_ts, sc_ys, sc_terms;  // scratch
  void clear();
  void add(const pt_ego_sample* s, int ns);
  bool ready() const { return n > 0; }
  double age(double t_) const { return has_last ? std::max(0.0, t_ - last_t) : INF; }
  void at(double t_, double o[2], double& yaw_) const;
  void T(double t_, double Tm[3][3]) const;
  double integral(const double* arr, double t0, double t1) const;
  EgoMotion motion(double t0, double t1) const;
};

struct CamView {
  double K[3][3];
  double R[3][3];
  double t[3];
  double zg;
  int width, height;
  bool has_ego_row;
  double ego_row;
  void at_cycle_end(const double K9[9], const double T12[12], const double D[3][3], double plane_h, int w, int h, bool has_row, double row);
  void to_cam(const double p[2], double P[3]) const;
};
bool fov_test(const CamView* views, int nv, const double p[2]);
bool vis_test(const CamView* views, int nv, double r_max, double band_top, const double p[2]);

void inv3(const double A[3][3], double out[3][3]);
void mul3(const double A[3][3], const double B[3][3], double out[3][3]);

// ================================================================================================ tracker.py / rect_tracker.py
enum { ST_TENT = 0, ST_CONF = 1, ST_COAST = 2 };

struct Meas {
  double zv[2], Rv[2][2], hb[2], Rtot[2][2];
  double score;
  int cls;
  double box[4];
  int cam;
  int kind;
  bool has_yaw_v;
  double yaw_v;
  double kpts[5][3];
  bool has_cons;
  Cons cons;
};

struct BoxRec {
  int cam;
  double t;
  double box[4];
  bool has_v;
  double bv[4];
};

struct Votes {
  int n = 0;
  int cls[PT_MAX_CLASSES];
  double v[PT_MAX_CLASSES];
  double get(int c) const;
  void add(int c, double s);
  int argmax() const;
};

struct HitFrames {
  static constexpr int CAP = 64;
  int n = 0;
  int f[CAP];
  bool has(int fr) const;
  void add(int fr);
  void prune_below(int fr);
  void unite(const HitFrames& o);
};

struct MergeT {   // other track id -> time since which the pair agrees without a break
  static constexpr int CAP = 64;
  int n = 0;
  int id[CAP];
  double t0[CAP];
  void pop(int i);
  double first(int i, double t);   // stored time of the pair, or t (stored) when the pair is new
};

struct Track {
  int id;
  KF kf;
  Votes votes;
  int state;
  int hits, miss, age;
  double t_update, t_first, p, score, max_score;
  double t_merged;  // newest sighting taken over from a track merged into this one (the zone's "last seen")
  bool has_yaw;
  double yaw;
  MergeT merge_t;
  int tent_age;   // cycles in which the age of a tentative track counted (RectTracker::evidence)
  int n_meas, last_kind;
  bool in_view, occluded;
  HitFrames hit_frames;
  double R_last[2][2];
  int nboxes;
  BoxRec boxes[MAXC];
  bool has_rect;
  RectKF rect;
  bool tied;     // K2: the two filters were tied at the first miss of this coast (cleared when the track is not coasting)
  bool is_long;
  int long_ext_n;
  // "standing": the raw places of the last window (ring kept in time order), the state and its hysteresis
  static constexpr int ST_HIST_MAX = 48;
  struct Place { double t; int cam; double x, y; };
  Place st_hist[ST_HIST_MAX];
  int st_n;
  bool standing, st_has_locked;
  int st_passes;
  double st_ratio, st_locked;
  int cls() const { return votes.argmax(); }
  BoxRec* box_for(int cam);
  const BoxRec* box_for(int cam) const;
  void remove_box(int cam);
};

// counters of RectTracker.stats (the order of first increment is kept)
enum Stat {
  S_line_init, S_matched_kd_lt1, S_matched_kd_1_3, S_matched_kd_3_9, S_matched_kd_ge9, S_rect_reinit_kd, S_long_by_votes,
  S_long_by_extent, S_rect_reinit, S_rect_reinit_lt15m, S_rect_reinit_15_30m, S_rect_reinit_ge30m, S_rect_update_lt15m,
  S_rect_update_15_30m, S_rect_update_ge30m, S_slaved, S_rect_init, S_dup_new_merged, S_pregate_reject, S_kp_reject,
  S_kp_fallback, S_acc_reject, S_kp_cost_used, S_merged, S_gap_cycles, S_gap_restarts, S_rect_tie, S_rect_withheld, S_comp_clamped,
  S_xpod_n_0, S_xpod_n_1, S_xpod_n_2, S_xpod_n_3, S_xpod_n_4, S_xpod_r_0, S_xpod_r_1, S_xpod_r_2, S_xpod_r_3, S_xpod_r_4,   // cross-pod residual (S5)
  S_stand_enter, S_stand_exit,
  S_COUNT
};
extern const char* const STAT_NAMES[S_COUNT];

struct FovFn {
  const CamView* views = nullptr;
  int nv = 0;
  bool operator()(const double p[2]) const { return fov_test(views, nv, p); }
};

struct Pair {
  double c;
  int i, j;
};

struct RtSnap {   // the saved state of a RectTracker (the event log of the per-frame path): the alive tracks and the counters
  std::vector<Track> tracks;
  bool has_t, has_geom, has_fov, has_fov_cyc;
  double t, ego_v[2], yaw_rate;
  int frame, next_id, stat_next, dropped_tracks;
  std::vector<unsigned long long> distinct;
  int cam_group[MAXC];
  double stat_val[S_COUNT];
  int stat_seq[S_COUNT];
  CamGeom geom;
  FovFn fov, fov_cyc;
};

struct RectTracker {
  const pt_params* P = nullptr;
  const pt_rect_tracker_config* C = nullptr;
#ifdef PODTRACK_TEST_API
  bool test_no_tie = false;   // test hook (pt_test_switch): K2 off
#endif
  Track* tracks = nullptr;  // MAXT slots
  int nt = 0;
  bool has_t = false;
  double t = 0.0;
  double ego_v[2] = {0, 0}, yaw_rate = 0.0;
  int frame = 0;
  int next_id = 1;
  std::vector<unsigned long long> distinct;  // track id pairs updated from the same image: never merged
  int cam_group[MAXC] = {0};                 // camera slot -> camera group (pod): see merge_tracks
  double stat_val[S_COUNT];
  int stat_seq[S_COUNT];
  int stat_next = 0;
  CamGeom geom;
  bool has_geom = false;
  FovFn fov;             // views of all cameras with a fresh image
  bool has_fov = false;
  FovFn fov_cyc;         // views of the cameras that delivered a frame in this cycle
  bool has_fov_cyc = false;
  int dropped_tracks = 0;
  std::vector<int> id_queue;  // replay: the ids the replayed frame gave its new tracks the first time, in creation order
  std::vector<int> created;   // ids of the tracks started since the caller cleared it
  std::vector<Meas> scratch_meas;
  std::vector<Pair> pairs;

  RectTracker() {}
  void restart();  // every track retired, filter clock and per-cycle state cleared; id counter and statistics stay
  RectTracker(const RectTracker&) = delete;
  RectTracker& operator=(const RectTracker&) = delete;
  ~RectTracker();
  void init(const pt_params* P_, const pt_rect_tracker_config* C_);
  void reset();
  void save(RtSnap& s) const;
  void load(const RtSnap& s);
  void stat_add(Stat s, double v = 1.0);
  void stand(Track& trk, const Meas& m, int cam);      // RectTracker._stand
  void stand_predict(const EgoMotion& ego);            // standing tracks stay at speed 0; the remembered places stay where they are on the road
  void erase_track(int i);
  void predict(double t_, const EgoMotion& ego);
  void update(Meas* meas, int nm, int cam);
  void end_frame(double dt_frame, double t_frame_start, bool has_bin = false, int bin = 0);   // has_bin: the per-frame close of bin `bin`
  bool evidence(const double p[2]) const;
  int retire_source(int cam);
  void published_cov(const Track& tr, double P4[4][4]) const;
  void published_cov_of(const KF& kf, const double R_last[2][2], double P4[4][4]) const;   // the same for the filter `kf` (a predicted copy)
  int n_confirm(const Track& tr) const;
  // internals
  bool point_cost(const Track& trk, const Meas& m, double gate, double& out);
  bool cost(const Track& trk, const Meas& m, double gate, double& out);
  bool kp_d2(const Track& trk, const Meas& m, double& out);
  bool class_ok(const Track& trk, int c) const;
  int greedy(Track* const* trs, int ntr, Meas* const* ms, int nm, double gate, Track** mt, Meas** mmeas, Meas** rest, int* nrest);
  void tracker_update(Meas* meas, int nm, int cam);
  void init_track(Track& trk, int tid, const Meas& m);
  double tau(Track& trk, const int* confirmed, int nconf, int self_idx);
  void merge_tracks(int cam);
  void dedup_new(Meas* meas, int nm, int cam);
  bool distinct_has(int a, int b) const;
  void distinct_add(int a, int b);
  double v0(double psi) const;
  void new_rect(Track& trk, const double s6[6], const double P6[6][6], double v0_);
  void tie(Track& trk);   // K2
};

// K2 (docs/POD_TRACKER_LATENCY_ONE_STATE.md 7): covariance-intersection fusion of the point filter (x, y, vx, vy; 4x4 block) with the rectangle
// filter's view of itself; false (nothing written) when a matrix is singular or the result is not finite.  Port of rect_tracker.tie_fuse.
bool tie_fuse(const KF& kf, const RectKF& r, double xc[4], double Pc[4][4]);

double box_iou(const double a[4], const double b[4]);

// ================================================================================================ zone.py (records of published tracks)
extern const double Z_TABLE[48][3];
struct OutRec {  // published-track record ('outs' of the reference) used by the zone logic
  int id, cls;
  double x[4];
  bool has_yaw;
  double yaw;
  int state, age;
  double p_exist;
  bool has_rect;
  double rect[7];
  double rect_P[9];
  double P2[4];
  bool is_long;
  double t_seen;   // time of the track's last detection
  bool hidden;     // its place is in no view of the cameras that delivered, or behind another track
};
void zone_bsz(const pt_zone_config& z, int side, double& x0, double& x1, double& y0, double& y1);
double p_overlap(const OutRec& o, double x0, double x1, double y0, double y1, double scale);
void rect_state(const OutRec& o, double s[5], bool& has);

// ================================================================================================ lanes.py
extern const double KNOWN;

struct MapR {
  static constexpr double VAR0 = 25.0, Q0 = 0.01 * 0.01, Q_M = 0.01 * 0.01, GATE = 16.0, CLAMP = 0.4 * 0.4, FORGET = 1.0;
  static constexpr int RESET_N = 3;
  int nkeys = 0;
  double nominal[4];
  int ns = 0, sub = 1;
  double XS[PT_MAX_STATIONS];
  double y[4][PT_MAX_STATIONS], var[4][PT_MAX_STATIONS], nhit[4][PT_MAX_STATIONS];
  int nrej[4][PT_MAX_STATIONS];
  bool upd[4][PT_MAX_STATIONS];
  int confirm = 0;
  double q_miss = 0;
  bool lane_change = false;
  double x_meas[2];
  bool carry_info = true;
  double max_gap = 8, max_extrap = 2;
  double stats[6];  // updates rejects resets shifts expired dropped_tentative
  int bad_lines = 0;  // boundaries dropped by guard() (in the health record only when not zero)
  std::vector<double> sx, sy, ss;
  std::vector<int> sord;
  bool init(int nkeys_, const double* nominal_, int confirm_, double q_miss_, bool lane_change_, double spacing, bool carry_info_,
            double max_gap_, double max_extrap_);
  void reset();
  void predict(double dx, double dy, double dpsi, double dt = REF_CYCLE_S);
  void guard();
  void shift(const int* chain, int n);
  int update(int key, const double* xs, const double* ys, const double* sg, int n);
  int scalar(int key, int j, double ym, double R);
  void end_frame(const CamView* views, int nv, double r_max, double band_top, double dt = REF_CYCLE_S);
  void get(int key, double x, double& yv, double& vv) const;
};

struct Cand {
  double y, s;
};
struct Piece {  // a resampled line piece in DetFrame::data
  int kind, off, n;
};
struct Piece3 {
  int off, n;
};
struct DetFrame {  // the frame's pieces of all cameras, as boundary candidates
  std::vector<double> data;  // (x, y, sigma) triples
  std::vector<Piece> pieces;
  std::vector<double> run, tmp_data;
  std::vector<Piece3> tmp_pieces;
  void clear();
  void flush(int kind, const std::vector<Piece3>& pcs, const pt_lane_config& cfg);
  int boundaries(int kind, double x0, Cand* out) const;
};
struct LaneMeasOut {
  std::vector<double> xs[4], ys[4], sg[4];
};
struct CommaOut {
  bool present[4];
  std::vector<double> x[4], y[4], sg[4];
};
struct LaneZone {
  bool mode_rect, occ, has_strip;
  double strip[4][3];
};

void resample(const double* xn, const double* yn, const double* vn, int n, const double* xt, int nt_, double* out);
void project_lines(const pt_camera_frame& f, const CamGeom& g, const double D_[3][3], double ego_row, const pt_lane_config& cfg,
                   DetFrame& DF);
void lane_meas(const DetFrame& DF, const MapR& lm, const pt_lane_config& cfg, LaneMeasOut& out);
void edge_meas(const DetFrame& DF, const MapR& em, const MapR& lm, const pt_lane_config& cfg, LaneMeasOut& out);
void comma_consume(const pt_comma_lanes& msg, const pt_lane_config& cfg, CommaOut& out);
void lane_heading_update(RectTracker& trk, const MapR& lm, const pt_lane_config& L, double dt = REF_CYCLE_S);
void lane_zone(const MapR& lm, const OutRec* outs, int nouts, int sd, const pt_zone_config& zc, LaneZone& lz);

// ================================================================================================ nearedge.py
struct NearPic {                 // one picture with a lane part: its road-edge points (x, y pairs, ego dead-reckoning world frame), never changed
  double t;
  int side;                      // +1 left, -1 right
  std::shared_ptr<const std::vector<double>> xy;
};
struct NearEdges {
  std::vector<NearPic> pics;
  bool has_ok[2] = {false, false}, has_t_last = false, has_last[2] = {false, false};
  double ok_since[2] = {0, 0}, t_last = 0, last_t[2] = {0, 0}, last_d[2] = {0, 0};
  int last_id[2] = {0, 0}, next_id = 1;
  pt_near_edge out[2] = {};      // zero = not known, no data
  void reset();
  void forget();
  void add_picture(double t, int side, const std::vector<double>& xy);
  void evaluate(double t, const double (*Tend)[3], const MapR* em, const pt_zone_config& zc, const double lens_h[2], const bool has_h[2]);
  pt_near_edge side_value(int zi, double t, const double (*Tend)[3], const MapR* em, const pt_zone_config& zc, const double lens_h[2],
                          const bool has_h[2]);
};

// ================================================================================================ pod_tracker.py
struct LastFrame {
  int cam;
  double t;
  double T[12];
};

struct GravSample {
  double t;
  double g[3];
};

// zone.py: the raw-box guard (BOX_GUARD_* and boxes_block)
struct BoxVote {
  double t, x, y;
};
bool boxes_block(const std::vector<BoxVote>& votes, double t, const pt_zone_config& zc, int side, int n);
void add_box_vote(std::vector<BoxVote>& votes, double t, int cls, double score, double x, double y);
void prune_box_votes(std::vector<BoxVote>& votes, double t);

struct SideZoneState {
  bool has_last_on = false;
  double last_on_t = 0.0;
  bool has_t_hold = false;   // delay compensation: the newest hold time (reference time) given to this side, monotone
  double t_hold = 0.0;
  struct Seen {
    int id;
    double t_seen;
    bool was_in;     // overlapped the zone at that detection
  };
  std::vector<Seen> seen;
  struct Lost {
    int id;
    double t_seen;
  };
  std::vector<Lost> lost;      // last seen in the zone, not detected now and still predicted in it (zone.py `lost`)
  std::vector<Lost> gone;      // zone.py `gone`: vanished road users, cancelled when the same track is detected again
};
// zone.SideZone.update up to the state: fills ids, p_occupied, raw_on, on_hold of `Z`; t: core time, th: the hold timer's time.  -> the unseen-track rule
// expired for a car that may still be there but cannot be seen (`hidden`, only meaningful when the side is not on).
int zone_rule(const pt_zone_config& zc, int side, const OutRec* outs, int nouts, double t, double th, SideZoneState& zs, pt_zone_out& Z);

// ================================================================================================ compensate.cpp (delay compensation, T7)
constexpr double T_PROC_S = 0.010, COMP_MAX_S = 0.160, CLAMP_EPS_S = 1e-9;
// lead = clamp(t_ref - t_core, 0, COMP_MAX_S); `clamped`: the raw lead was outside the range (or not finite).  Port of compensate.lead_of.
double comp_lead(double t_core, double t_ref, bool& clamped);
struct PredState {   // a track's filters predicted by the lead (copies; the track is not touched)
  KF kf;
  RectKF rect;
  bool has_rect;
};
// Port of compensate.predict_view for one track: the ordinary KF::predict / RectKF::predict applied to copies.
void out_predict_track(const RectTracker& tr, const Track& trk, const EgoMotion& ego, PredState& out);

struct Core {
  pt_config cfg;
  bool active[MAXC];       // slot in use; frames of an inactive slot are refused
  pt_camera_calib cams[MAXC];
  int calib_seq = 0, reseat_retired = 0;  // health: kept by reset()
  long comp_clamped = 0;   // delay compensation: outputs with a clamped lead (output-only: not in the tracker's stats, so no replay rolls it back); cleared by reset()
  RectTracker tracker;
#ifdef PODTRACK_TEST_API
  bool test_no_gate = false;   // test hook (pt_test_switch): P off
#endif
  MapR lm, em;
  bool has_em = false;
  NearEdges near;          // information only: nothing reads it back
  SideZoneState zones[2];  // [0] left (+1), [1] right (-1)
  SideZoneState out_zone[2];   // delay compensation on the per-frame path: the output-only hold timers (never captured, never restored by a replay)
  EgoTrack ego;
  CamPlaneEstimator pe[MAXC];
  bool pe_init[MAXC];
  std::vector<GravSample> ghist[MAXC];
  int nlast = 0;
  LastFrame last[MAXC];
  bool has_t_prev = false, has_t_lane = false, has_t_cycle = false, has_t_start = false;
  double t_prev = 0, t_lane = 0, t_cycle = 0, t_start = 0;
  int cycle = 0;
  int refused = 0, dropped_dets = 0, dropped_other = 0, health_ref_raise = 0;
  char err[256];
  pt_output* out = nullptr;
  // scratch
  std::vector<Meas> meas_buf;
  std::vector<BoxVote> box_votes;   // pod_tracker.py box_votes (captured and restored by a replay)
  std::vector<int> order;
  struct Done {
    const pt_camera_frame* f;
    CamGeom g;
    double T[12];
  };
  std::vector<Done> done;
  DetFrame DF;
  LaneMeasOut lmo;
  CommaOut co;
  std::vector<OutRec> outs;
  CamView views[MAXC];
  CamView views_cyc[MAXC];   // the views of the cameras that delivered a frame in this cycle
  // delay compensation (T7): the reference time of the NEXT output (consumed by it) and the compensation record of the newest output
  bool has_out_ref = false;
  double out_ref = 0.0;
  pt_comp_out* comp_out = nullptr;
  std::vector<OutRec> outs_core;   // the published records at the core's time (only filled when a lead is applied)

  Core();
  ~Core();
  bool init(const pt_config* c, const pt_camera_calib* calib, int n);
  void reset();
  int step(double t, const pt_measurements* meas, const pt_ego_sample* ego_s, int n_ego);
  void cycle_run(double t, const pt_measurements* meas);   // the body of one cycle (the ego samples are already added)
  void restart(double t);
  int find_camera(const char* name) const;
  int check_calib(const pt_camera_calib* c);
  int set_camera(const pt_camera_calib* c, int mode);
  int remove_camera(const char* name);
  void drop_camera_state(int slot);
  void near_picture(double t, int cam, const double Tend[3][3], size_t first_piece);   // the edge pieces DF got from this frame
  void near_evaluate(double t, const double (*Tend)[3]);
  void sync_groups();   // RectTracker::cam_group from the calibrations
  void cam_geom(const pt_camera_calib& calib, const double T[12], const double* n, const double* h, CamGeom& g) const;
  void plane_update(const pt_camera_frame& f, int cam, const CamGeom& g0, const std::vector<Meas>* /*unused*/, const double* dets_box,
                    const double* dets_kp, const int* dets_cls, const double* dets_score, int ndet, double n_out[3], double* sig,
                    double* h_out);
  void build_output(double t, double t_start_local, const char* unk_left, const char* unk_right, int n_frames, int mode);

  // ---------------------------------------------------------------- the per-frame timing path (timing.cpp; PodTracker.frame / tick / ...)
  static constexpr double BIN_S = 0.1, FRAME_AGE_MAX_S = 0.150, CLOCK_BOUND_S = 0.010, SLOW_LAG_S = 0.150, RING_S = 0.25;
  enum { REF_NONE = 0, REF_CAMERA, REF_EGO, REF_TIME, REF_FUTURE, REF_AGE, REF_NOT_NEWER, REF_CLOSED_BIN, REF_RING, REF_REPLAY, REF_COUNT };
  struct OwnedLane { int kind; double score; std::vector<double> pts; };
  struct PendFrame {
    int cam;
    double t;
    double T[12];
    CamGeom g;
    int n_lane;                       // < 0: the frame has no lane part (yet)
    std::vector<OwnedLane> lines;     // deep copy: the caller's frame memory is not persistent
  };
  struct ZoneLast { bool has = false; int state = 0; bool has_reason = false; char reason[PT_REASON_LEN]; pt_zone_out z; };
  int mode = 0;                       // 0 none yet, 1 cycle (step), 2 timing (frame / tick); the two are not mixed
  bool has_bin_closed = false;
  long long bin_closed = 0;
  std::map<long long, std::vector<PendFrame>> pend;
  std::map<long long, unsigned> sides_hit;   // bit 0 left, bit 1 right
  // ---- EXACT out-of-sequence handling by replay (METHOD CHOSEN BY THE ORCHESTRATOR, not the designer's text, not owner-approved): the event log of the
  // last RING_S (frames and bin closes, with their inputs), each event with the state saved before it.  A frame older than the tracker's time restores
  // the state before the first later event, is applied, and every later event is applied again in order.
  struct CoreSnap {
    RtSnap tracker;
    MapR lm, em;
    NearEdges near;
    SideZoneState zones[2];
    std::vector<BoxVote> box_votes;
    CamPlaneEstimator pe[MAXC];
    bool pe_init[MAXC];
    std::vector<GravSample> ghist[MAXC];
    int nlast;
    LastFrame last[MAXC];
    bool has_t_prev, has_t_lane, has_t_cycle, has_t_start;
    double t_prev, t_lane, t_cycle, t_start;
    int cycle;
    ZoneLast zone_last[2];
    bool lane_last_rect[2], lane_last_occ[2];
    bool has_bin_closed;
    long long bin_closed;
    int last_close_frames;
    CamView views[MAXC], views_cyc[MAXC];
  };
  struct OwnedComma {
    pt_comma_lanes c;
    std::vector<double> xs[4], ys[4];
  };
  struct Ev {
    bool is_frame = true;
    double t = 0;
    std::unique_ptr<CoreSnap> snap;
    pt_camera_frame f;                  // frame: the input (detections owned below; the lane part is not needed again)
    std::vector<pt_detection> dets;
    double T[12];
    long long b = 0;
    int zi = 0;
    std::vector<int> ids;               // ids this frame gave its new tracks
    int verdict = -1;                   // the verdict of its side when it was applied (0 occupied, 1 free, 2 unknown)
    std::vector<PendFrame> recs;        // close: the frames of the bin
    unsigned hit = 0;
    bool has_comma = false;
    OwnedComma comma;
  };
  std::deque<Ev> ring;
  bool has_ring_floor = false;
  double ring_floor = 0;
  int replay_runs = 0, replay_frames = 0, replay_closes = 0, replay_f2o = 0, replay_o2f = 0, replay_other = 0;
  ZoneLast zone_last[2];
  bool lane_last_rect[2] = {true, true}, lane_last_occ[2] = {false, false};
  bool unk_has[2] = {false, false};
  char unk_reason[2][PT_REASON_LEN];
  int replay_max = 4;   // REPLAY_MAX_EVENTS of pod_tracker.py (NOT APPROVED BY THE OWNER): kept by reset()
  int replay_cost(double m) const;
  int refused_by[REF_COUNT];
  int oos_frames = 0, last_close_frames = 0, lanes_late = 0;
  static long long bin_of(double t) { return static_cast<long long>(std::floor(t * 10.0 + 1e-9)); }
  int side_of(int cam) const { return cams[cam].group == 1 ? -1 : 1; }
  int timing_refusal(const pt_camera_frame& f, double now, bool has_now) const;
  void timing_reset();
  std::unique_ptr<CoreSnap> capture() const;
  void restore(const CoreSnap& s);
  void prune();
  void apply_frame(const pt_camera_frame& f, const double T[12], double m, long long b, int zi, CamGeom& g, pt_zone_out& Z, bool& changed);
  void log_frame(const pt_camera_frame& f, const double T[12], double m, long long b, int zi, std::unique_ptr<CoreSnap> snap, const pt_zone_out& Z);
  void replay(const pt_camera_frame& f, const double T[12], double m, long long b, int zi, CamGeom& g, pt_zone_out& Z);
  int close_core(long long b, const std::vector<PendFrame>& recs, unsigned hit_sides, const pt_comma_lanes* comma, pt_tick_result* res);
  void records(bool count);                                   // `outs` from the tracker as it is
  void zone_eval(int zi, double tz, pt_zone_out& Z, bool& changed);   // the verdict of side zi at tz from `outs`, recorded as the newest
  void snapshot_zones(double t, const OutRec* o, int n);
  int frame(const pt_camera_frame& f, double now, bool has_now, pt_frame_result* res);
  bool prepare(const pt_camera_frame& f, const double T[12], CamGeom& g);   // _measurements: meas_buf and the geometry of the frame
  int tick(double now, const pt_comma_lanes* comma, pt_tick_result* res);
  int close_bin(long long b, const pt_comma_lanes* comma, pt_tick_result* res);
  void restart_timing(long long b_last);
  void lane_state(double t, double Tend[3][3], double Tei[3][3], const std::vector<PendFrame>& recs, const pt_comma_lanes* comma, int nvc, double dt_frame);
  int attach_lanes(int cam, double t, int n_lane, const pt_lane_line* lanes);
  int snapshot(const pt_output** o);
  int eval_side(int side, pt_zone_out* z, int* changed);
  int set_unknown(int side, const char* reason);
};

}  // namespace pt
