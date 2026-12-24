// Package 7: cost of pw_frame and pw_publish of the native world tracker on this machine, on a made-up stream: one pod, two cameras at 20 pictures/s
// each, five cars and four lane lines in every picture, a published cycle every 100 ms.  No build rule (a named binary in the Makefile must also be
// registered in common/pod_isolation): by hand, in track/native after `make`:
//   g++ -std=c++17 -O2 -I. -Isrc tools/bench_world.cpp build/*.o -o <somewhere>/bench_world && <somewhere>/bench_world [cycles]
// Owner: W7.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <vector>

#include "podtrack_world.h"

namespace {
constexpr double PI = 3.14159265358979323846;

// made-up camera: optical frame (x right, y down, z forward) -> vehicle (x forward, y left, z up)
pw_camera camera(int view) {
  pw_camera c{};
  c.side = PW_LEFT;
  c.view = view;
  c.lens = pw_lens{600.0, 600.0, 960.0, 540.0, {0.0, 0.0, 0.0, 0.0}, 1920, 1080};
  const double yaw = (view == PW_FRONT ? 45.0 : 135.0) * PI / 180.0, down = 30.0 * PI / 180.0;
  const double f[3] = {std::cos(down) * std::cos(yaw), std::cos(down) * std::sin(yaw), -std::sin(down)};
  const double r[3] = {std::sin(yaw), -std::cos(yaw), 0.0};
  const double d[3] = {f[1] * r[2] - f[2] * r[1], f[2] * r[0] - f[0] * r[2], f[0] * r[1] - f[1] * r[0]};
  for (int i = 0; i < 3; i++) {
    c.R[3 * i] = r[i];
    c.R[3 * i + 1] = d[i];
    c.R[3 * i + 2] = f[i];
  }
  c.p[0] = 1.0;
  c.p[1] = 1.0;
  c.p[2] = 1.0;
  c.n_poly = 1;
  c.poly_n[0] = 3;
  const double corner[3][2] = {{0, 1000}, {200, 1080}, {0, 1080}};
  for (int e = 0; e < 3; e++) {
    c.poly[0][e][0] = corner[e][0];
    c.poly[0][e][1] = corner[e][1];
  }
  return c;
}

double seconds() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

void report(const char* name, std::vector<double>& v) {
  if (v.empty()) return;
  std::sort(v.begin(), v.end());
  std::printf("%-11s n %zu  p50 %.1f us  p99 %.1f us  max %.1f us\n", name, v.size(), 1e6 * v[v.size() / 2], 1e6 * v[v.size() * 99 / 100],
              1e6 * v.back());
}
}  // namespace

int main(int argc, char** argv) {
  const int cycles = argc > 1 ? std::atoi(argv[1]) : 3000;
  const pt_zone_config zone{3.0, -1.0, 1.0, 0.5, 3.5, 3.0, 0.5, 0.5, 0.2, 1.0, 1.0, 1.0, 1.0};
  std::unique_ptr<pw_tracker, void (*)(pw_tracker*)> t(pw_create(&zone, 1, nullptr, 0), pw_destroy);
  if (!t) {
    std::fprintf(stderr, "pw_create failed\n");
    return 1;
  }
  for (int view = 0; view < 2; view++) {
    auto c = std::make_unique<pw_camera>(camera(view));
    if (pw_set_camera(t.get(), c.get(), PW_REFINE) != PT_OK) {
      std::fprintf(stderr, "pw_set_camera failed\n");
      return 1;
    }
  }

  double xs[40], ys[4][40];
  pw_line lines[4];
  for (int k = 0; k < 40; k++) {
    xs[k] = 40.0 + 45.0 * k;
    for (int j = 0; j < 4; j++) ys[j][k] = 450.0 + 120.0 * j + 0.05 * k * j;
  }
  for (int j = 0; j < 4; j++) lines[j] = pw_line{40, xs, ys[j]};

  std::vector<double> frame_s, publish_s;
  long refused = 0;
  int tracks = 0;
  for (int i = 0; i < 4 * cycles; i++) {
    const double time = 100.0 + 0.025 * i;
    pw_det dets[5];
    for (int n = 0; n < 5; n++) {
      const double u = 300.0 + 280.0 * n + 100.0 * std::sin(0.3 * time + n), v = 650.0 + 20.0 * n;
      pw_det& d = dets[n];
      d.cls = 0;
      d.score = 0.9;
      const double du[5] = {-80, 80, -60, 60, 0}, dv[5] = {0, 0, -90, -90, -40};
      for (int k = 0; k < 5; k++) {
        d.kx[k] = u + du[k];
        d.ky[k] = v + dv[k];
        d.vis[k] = 1.0;
      }
    }
    pw_picture p{};
    p.t = time;
    p.side = PW_LEFT;
    p.view = i % 2;
    p.pose[0] = 20.0 * (time - 100.0);
    p.speed = 20.0;
    p.n_dets = 5;
    p.dets = dets;
    p.n_lines = 4;
    p.lines = lines;
    double a = seconds();
    const int rc = pw_frame(t.get(), &p);
    frame_s.push_back(seconds() - a);
    if (rc < 0) {
      std::fprintf(stderr, "pw_frame %d\n", rc);
      return 1;
    }
    refused += rc;
    if (i % 4 == 3) {
      const pw_out* out = nullptr;
      a = seconds();
      if (pw_publish(t.get(), time, p.pose, nullptr, &out) != PT_OK) {
        std::fprintf(stderr, "pw_publish failed\n");
        return 1;
      }
      publish_s.push_back(seconds() - a);
      tracks = out->n;
    }
  }
  std::printf("pw_abi %d, %d cycles of 100 ms, %ld pictures refused, %d tracks at the end\n", pw_abi(), cycles, refused, tracks);
  report("pw_frame", frame_s);
  report("pw_publish", publish_s);
  return 0;
}
