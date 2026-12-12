// podtrack_bench: replay a raw replay file (tools/export_replay.py) through the C ABI, time every pt_step and optionally
// dump the published tracks.   usage: podtrack_bench replay.bin [repeats=1] [--dump out.txt]
// Timing is per tracker cycle (one pt_step = all camera frames of the cycle); "per camera frame" = cycle time / frames.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "../podtrack.h"

namespace {
struct Reader {
  std::vector<char> buf;
  size_t pos = 0;
  template <class T> T get() { T v; std::memcpy(&v, &buf[pos], sizeof v); pos += sizeof v; return v; }
  template <class T> void get(T* p, size_t n) { if (n == 0) return; std::memcpy(p, &buf[pos], n * sizeof(T)); pos += n * sizeof(T); }
};
struct Cycle {
  double t;
  int fresh;
  std::vector<pt_ego_sample> ego;
  std::vector<std::vector<double>> cx, cy;
  pt_measurements meas;
  std::vector<pt_camera_frame> frames;
  std::vector<std::vector<pt_detection>> dets;
  std::vector<std::vector<pt_lane_line>> lines;
  std::vector<std::vector<std::vector<double>>> pts;
};
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) { std::fprintf(stderr, "usage: %s replay.bin [repeats] [--dump file]\n", argv[0]); return 2; }
  int repeats = 1;
  const char* dump = nullptr;
  for (int i = 2; i < argc; i++) {
    if (!std::strcmp(argv[i], "--dump") && i + 1 < argc) dump = argv[++i];
    else repeats = std::atoi(argv[i]);
  }
  Reader R;
  FILE* f = std::fopen(argv[1], "rb");
  if (!f) { std::perror("open"); return 2; }
  std::fseek(f, 0, SEEK_END);
  R.buf.resize(static_cast<size_t>(std::ftell(f)));
  std::fseek(f, 0, SEEK_SET);
  if (std::fread(R.buf.data(), 1, R.buf.size(), f) != R.buf.size()) return 2;
  std::fclose(f);
  if (std::memcmp(R.buf.data(), "PTRP1\0\0\0", 8) != 0) { std::fprintf(stderr, "bad magic\n"); return 2; }
  R.pos = 8;
  int ncam = R.get<int>();
  std::vector<pt_camera_calib> cams(static_cast<size_t>(ncam));
  R.get(cams.data(), cams.size());
  pt_config cfg;
  R.get(&cfg, 1);
  int ncyc = R.get<int>();
  std::vector<Cycle> cyc(static_cast<size_t>(ncyc));
  for (Cycle& c : cyc) {
    c.t = R.get<double>();
    c.fresh = R.get<int>();
    int ne = R.get<int>();
    c.ego.resize(static_cast<size_t>(ne));
    R.get(c.ego.data(), c.ego.size());
    std::memset(&c.meas, 0, sizeof c.meas);
    c.meas.has_comma = R.get<int>();
    if (c.meas.has_comma) {
      c.cx.resize(4);
      c.cy.resize(4);
      c.meas.comma.n_lines = 4;
      for (int k = 0; k < 4; k++) {
        int n = R.get<int>();
        c.cx[static_cast<size_t>(k)].resize(static_cast<size_t>(n));
        c.cy[static_cast<size_t>(k)].resize(static_cast<size_t>(n));
        R.get(c.cx[static_cast<size_t>(k)].data(), static_cast<size_t>(n));
        R.get(c.cy[static_cast<size_t>(k)].data(), static_cast<size_t>(n));
        c.meas.comma.n_pts[k] = n;
        c.meas.comma.x[k] = c.cx[static_cast<size_t>(k)].data();
        c.meas.comma.y[k] = c.cy[static_cast<size_t>(k)].data();
      }
      R.get(c.meas.comma.prob, 4);
      R.get(c.meas.comma.std, 4);
    }
    int nf = R.get<int>();
    c.frames.resize(static_cast<size_t>(nf));
    c.dets.resize(static_cast<size_t>(nf));
    c.lines.resize(static_cast<size_t>(nf));
    c.pts.resize(static_cast<size_t>(nf));
    for (size_t i = 0; i < c.frames.size(); i++) {
      pt_camera_frame& fr = c.frames[i];
      R.get(&fr, 1);
      c.dets[i].resize(static_cast<size_t>(fr.n_det));
      R.get(c.dets[i].data(), c.dets[i].size());
      fr.det = c.dets[i].data();
      int nl = fr.n_lane > 0 ? fr.n_lane : 0;
      c.lines[i].resize(static_cast<size_t>(nl));
      c.pts[i].resize(static_cast<size_t>(nl));
      for (int j = 0; j < nl; j++) {
        pt_lane_line& ln = c.lines[i][static_cast<size_t>(j)];
        ln.kind = R.get<int>();
        ln.score = R.get<double>();
        ln.n_pts = R.get<int>();
        c.pts[i][static_cast<size_t>(j)].resize(static_cast<size_t>(ln.n_pts) * 2);
        R.get(c.pts[i][static_cast<size_t>(j)].data(), c.pts[i][static_cast<size_t>(j)].size());
        ln.pts = c.pts[i][static_cast<size_t>(j)].data();
      }
      fr.lanes = nl ? c.lines[i].data() : nullptr;
    }
    c.meas.n_frames = nf;
    c.meas.frames = c.frames.data();
  }
  std::vector<double> us, per_frame;
  FILE* df = dump ? std::fopen(dump, "w") : nullptr;
  size_t tracks = 0, frames_total = 0;
  for (int rep = 0; rep < repeats; rep++) {
    pt_tracker* tr = pt_create(&cfg, cams.data(), ncam);
    if (!tr) { std::fprintf(stderr, "pt_create: %s\n", pt_last_error(nullptr)); return 1; }
    for (size_t ci = 0; ci < cyc.size(); ci++) {
      Cycle& c = cyc[ci];
      if (c.fresh) pt_reset(tr);
      const pt_output* out = nullptr;
      auto t0 = std::chrono::steady_clock::now();
      int rc = pt_step(tr, c.t, &c.meas, c.ego.data(), static_cast<int>(c.ego.size()), &out);
      auto t1 = std::chrono::steady_clock::now();
      if (rc != PT_OK) { std::fprintf(stderr, "pt_step %zu: %s\n", ci, pt_last_error(tr)); return 1; }
      double d = std::chrono::duration<double, std::micro>(t1 - t0).count();
      us.push_back(d);
      per_frame.push_back(d / std::max(1, c.meas.n_frames));
      tracks += static_cast<size_t>(out->n_tracks);
      frames_total += static_cast<size_t>(c.meas.n_frames);
      if (df && rep == 0)
        for (int i = 0; i < out->n_tracks; i++) {
          const pt_track_out& o = out->tracks[i];
          std::fprintf(df, "%zu %d %d %d %.17g %.17g %.17g %.17g\n", ci, o.id, o.cls, o.state, o.p_exist, o.x, o.y, o.heading);
        }
    }
    pt_destroy(tr);
  }
  if (df) std::fclose(df);
  auto pct = [](std::vector<double> v, double p) {
    std::sort(v.begin(), v.end());
    return v[static_cast<size_t>(p * static_cast<double>(v.size() - 1))];
  };
  double sum = 0;
  for (double v : per_frame) sum += v;
  std::printf("%s\ncycles %zu x %d repeats, camera frames %zu, published tracks %zu\n", pt_version(), cyc.size(), repeats, frames_total, tracks);
  std::printf("per camera frame (cycle time / frames in the cycle), us: mean %.1f  p50 %.1f  p99 %.1f  max %.1f\n", sum / static_cast<double>(per_frame.size()),
              pct(per_frame, 0.5), pct(per_frame, 0.99), pct(per_frame, 1.0));
  std::printf("per cycle, us: p50 %.1f p99 %.1f max %.1f\n", pct(us, 0.5), pct(us, 0.99), pct(us, 1.0));
  return 0;
}
