"""The parity fixture's detections and lane pieces replayed through podtrackd as pod messages, with the real (Python) core.

The fixture is PandaSet (five pinhole cameras, 10 Hz synchronised frames); the daemon's topology is two pods x two unsynchronised
cameras.  So this is NOT an exact parity test (that is test_track_parity.py): the back camera is left out, frames are re-grouped
into 100 ms windows of measurement time, extrinsics are the static first-frame ones and ego motion comes from the poses as a
carState stream.  It proves that real recorded-style input flows end to end and that the tracks agree with the research output
where both can see the same cars.
"""
# ruff: noqa: C408
import os

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, podtrackd
from openpilot.starpilot.sidepod.calibration import AdapterStats, CameraModel, Lens, PodCalibration
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import car_msg, det_msg, lane_msg, link_msg, prefs, zone
from openpilot.starpilot.sidepod.tests.test_track_parity import FIXTURE, load_fixture, make_calibs
from openpilot.starpilot.sidepod.track import Detection, LaneLine

CLS = ["car", "largeVehicle", "rider", "pedestrian", "parkedTwoWheeler"]
CAM_MAP = {"fl": ("left", 0), "left": ("left", 1), "fr": ("right", 0), "right": ("right", 1)}      # the back camera has no pod
CYCLES = 40
DOUBLE = bool(int(os.environ.get("PODTRACKD_REPLAY_20HZ", "0")))


class PinholeModel(CameraModel):
  """the fixture's pinhole cameras: identity input transform, calibration straight from the fixture."""
  fixture_calib = None

  def calib(self, name):
    c = self.fixture_calib
    return type(c)(name, c.K, c.T_cam_to_vehicle, c.width, c.height, c.plane_n, c.plane_h, c.ego_mask_row)

  def convert_detection(self, cls, score, kx, ky, vis):
    return Detection(int(cls), float(score), np.c_[kx, ky, vis].astype(float), (min(kx), min(ky), max(kx), max(ky)))

  def convert_line(self, kind, score, xs, ys):
    return [LaneLine(int(kind), float(score), np.c_[xs, ys].astype(np.float32))]


def pinhole_calibration(F):
  calibs = {c.name: c for c in make_calibs(F)}
  cams = {"left": {}, "right": {}}
  for name, (side, cam) in CAM_MAP.items():
    sign = 1.0 if side == "left" else -1.0       # the geometry the daemon's side rule looks at (the fixture's own calib is used for tracking)
    m = PinholeModel(cam, 1280, 720, Lens(1, 1, 0, 0, (0, 0, 0, 0)), 90.0, (0, sign * 0.95, 0), sign * (45.0 if cam == 0 else 135.0), 0, 0)
    m.fixture_calib = calibs[name]
    cams[side][cam] = m
  return {side: PodCalibration(f"{side[0].upper()}SER", cams[side]) for side in cams}


@pytest.mark.skipif(not FIXTURE.exists(), reason="fixture missing")
def test_fixture_replayed_as_pod_messages_agrees_with_research_tracks():
  F = load_fixture()
  cals = pinhole_calibration(F)
  d = podtrackd.PodTrackDaemon(prefs(), lambda name, serial: cals["left" if serial == "LSER" else "right"], core="python")
  cam_index = {str(n): i for i, n in enumerate(F["cam_names"])}
  seq0 = int(F["c_seq"][0])
  n_cycles = min(CYCLES, int(np.sum(F["c_seq"] == seq0)))
  a, b = int(F["pose_off"][0]), int(F["pose_off"][1])
  pt, px, py, pyaw = (F[k][a:b] for k in ("pose_t", "pose_x", "pose_y", "pose_yaw"))
  speeds = np.r_[0.0, np.hypot(np.diff(px), np.diff(py)) / np.diff(pt)]
  yaw_rates = np.r_[0.0, np.diff(pyaw) / np.diff(pt)]
  # arrival-ordered event list: (arrival ns, kind, payload)
  events, fid = [], {}
  for ci in range(n_cycles):
    for bi in range(int(F["c_b0"][ci]), int(F["c_b0"][ci]) + int(F["c_nb"][ci])):
      name = [n for n, i in cam_index.items() if i == int(F["b_cam"][bi])][0]
      if name not in CAM_MAP:
        continue
      side, cam = CAM_MAP[name]
      fid[(side, cam)] = fid.get((side, cam), 0) + 1
      mid = int(F["b_ts"][bi] * 1e9)
      rows = F["det_cents"][F["b_det_off"][bi]:F["b_det_off"][bi + 1]] / 100.0
      dets = [(CLS[int(r[5])], float(r[4]), r[6:21:3].tolist(), r[7:21:3].tolist(), r[8:21:3].tolist()) for r in rows]
      p0, p1 = int(F["b_piece_off"][bi]), int(F["b_piece_off"][bi + 1])
      start = int(F["piece_n"][:p0].sum())
      lines = []
      for p in range(p0, p1):
        n = int(F["piece_n"][p])
        pts = F["piece_pts"][start:start + n]
        start += n
        lines.append(("lane" if F["piece_kind"][p] == 0 else "roadEdge", float(F["piece_score"][p]), pts[:, 0].tolist(), pts[:, 1].tolist()))
      events.append((mid + 20_000_000, "det", det_msg(side, cam, fid[(side, cam)], mid, dets)))
      events.append((mid + 25_000_000, "lane", lane_msg(side, cam, fid[(side, cam)], mid, lines)))
      if DOUBLE:                      # the product rate: every camera at 20 Hz (the fixture is 10 Hz), second copy 50 ms later
        fid[(side, cam)] += 1
        events.append((mid + 70_000_000, "det", det_msg(side, cam, fid[(side, cam)], mid + 50_000_000, dets)))
        events.append((mid + 75_000_000, "lane", lane_msg(side, cam, fid[(side, cam)], mid + 50_000_000, lines)))
  for t, _x, _y, v, w in zip(pt, px, py, speeds, yaw_rates, strict=True):
    events.append((int(t * 1e9) - 150_000_000, "car", car_msg(int(t * 1e9), float(v), float(w))))
  events.sort(key=lambda e: e[0])
  t_end = max(e[0] for e in events) + 600_000_000
  t = events[0][0]
  i = 0
  records = []
  while t < t_end:
    while i < len(events) and events[i][0] <= t:
      kind, msg = events[i][1], events[i][2]
      if kind == "det":
        d.on_detections(msg, t)
      elif kind == "lane":
        d.on_lanes(msg, t)
      else:
        d.on_car_state(msg)
      i += 1
    if int(t) % 500_000_000 < 5_000_000:
      d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), t)
    d.tick(t)
    while d.process_one():
      records.append((d.valid_ns, [(tr.x, tr.y, tr.cls, tr.id) for tr in d.output.tracks]))
    t += 5_000_000
  pm = sorted(d.proc_ms)
  c = d.counters
  print(f"cycles {c.cycles} dropped {c.dropped_cycles} frames {c.used} process ms p50 {np.percentile(pm, 50):.0f} p99 {np.percentile(pm, 99):.0f}")
  if DOUBLE:                                  # measurement mode (20 Hz x 4 cameras): no pass/fail on the rate, only that it is bounded
    assert d.counters.core_errors == 0
    return
  assert d.counters.dropped_cycles == 0 and d.counters.core_errors == 0 and d.counters.used > 100
  assert d.counters.refused_age == 0 and d.counters.refused_late == 0
  m = d.build(t - 550_000_000)
  assert str(m.podTracks.health.core) == "0" or m.podTracks.health.core == 0
  # compare to the research output at the matching time (second half: tracks are mature)
  ti, tf = F["e_tr_i"], F["e_tr_f"].astype(np.float64)
  near, total = 0, 0
  for ci in range(n_cycles // 2, n_cycles):
    rec = min(records, key=lambda r: abs(r[0] - int(F["c_t"][ci] * 1e9)))
    if abs(rec[0] - int(F["c_t"][ci] * 1e9)) > 60_000_000:
      continue
    mine = np.array([(x, y) for x, y, _, _ in rec[1]]).reshape(-1, 2)
    for r in np.nonzero(ti[:, 0] == ci)[0]:
      ref = tf[r, 2:4]
      if np.hypot(*ref) > 25 or ti[r, 2] > 1:                    # vehicles within 25 m
        continue
      total += 1
      near += int(len(mine) > 0 and np.min(np.hypot(*(mine - ref).T)) < 2.0)
  print(f"replay agreement: {near}/{total} research vehicle tracks within 2 m of a daemon track")
  assert total > 20 and near / total >= AGREEMENT
  assert len(records) >= 5
  assert zone(m, "left")[0] in ("free", "occupied", "unknown")


AGREEMENT = 0.5
_ = (calibration, AdapterStats)
