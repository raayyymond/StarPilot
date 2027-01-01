"""podtrackd cycle timing and late frames (docs POD_TRACKER_TIMING.md A.3-A.8, T-A1..T-A10, and E.4 T-E4).

Rule under test: window(m) = m // 100 ms, close(w) = end(w) + D (fixed latency budget, 100 ms by default) on the comma clock; every
window is stepped at its close with or without frames; a frame part arriving after its window closed is refused and counted (per
camera for detection parts); staleness is judged in measurement time (a camera's newest frame more than 300 ms before validTimeNs);
validTimeNs = the end of the last stepped window; podTracks is published at k * 50 ms + (D + 20 ms) % 50 ms.
Fake clock with 1 ms passes (`feed_stream(step_ns=MS)`); `FakeCore` unless a test says REAL core.  The REAL-core tests put the tracker core
behind the daemon unchanged and render each frame's detections from a scene at the frame's own time (`SceneCore`): which frames reach
which step, and when, is decided by the daemon alone.
`pytest -rP` prints the measured frame-loss table of T-A3.
"""
# ruff: noqa: C408
import random

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, podtrackd
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import (MS, T0, FakeCore, det_msg, example_document, fake_factory, feed_stream,
                                                                   lane_msg, link_msg, loader, new_daemon, prefs, zone)
from openpilot.starpilot.sidepod.tests.test_track_invariance import CORES, TOL, Y_THR, cam_frame, compare, labels, left_cars, rcars
from openpilot.starpilot.sidepod.track import EgoSample, Measurements, PodTracker

try:
  from openpilot.starpilot.sidepod.track import native as N
except ImportError:
  N = None

W = 100 * MS
CAMS = (("left", 0), ("left", 1), ("right", 0), ("right", 1))
LEFT = (("left", 0), ("left", 1))
S0 = T0 + 1_000 * MS                       # start of the simulated runs: a window start (T0 is a multiple of 100 ms)
STALE_GAP_NS = 300 * MS                    # TIMING A.5, the design's number (asserted against the daemon's constant below)


def next_publish_ns(now_ns, phase_ns):
  return podtrackd.next_publish_ns(now_ns, phase_ns)


def test_constants_are_the_designed_ones():
  assert podtrackd.STALE_GAP_NS == STALE_GAP_NS and podtrackd.LATENCY_BUDGET_S == 0.100 and podtrackd.PROC_BUDGET_S == 0.020
  assert not hasattr(podtrackd, "REORDER_S") and not hasattr(podtrackd, "EMPTY_FILL_MAX")


def ns(t_s):
  return int(round(t_s * 1e9))


def end_of(mid_ns):
  return (mid_ns // W + 1) * W


# ---------------------------------------------------------------- helpers
class Publisher:
  """the main loop's publisher on the fake clock: a message at every instant k * 50 ms + phase (A.4), from the pass at or after it."""

  def __init__(self, d):
    self.d, self.next, self.msgs = d, None, []

  def __call__(self, t):
    if self.next is None:
      self.next = next_publish_ns(t - 1, self.d.publish_phase_ns)
    if t >= self.next:
      m = self.d.build(t)
      p = m.podTracks
      self.msgs.append(dict(t=t, valid=int(p.validTimeNs), left=zone(m, "left"), right=zone(m, "right"), left_age=p.health.leftAgeMs,
                            tracks=len(p.tracks), late_mask=int(p.health.lateCameraMask)))
      self.next = next_publish_ns(t, self.d.publish_phase_ns)


class Passes:
  """on_tick of a run: the publisher plus the pass time at which each window's result became the daemon's output."""

  def __init__(self, d, publish=True, also=None):
    self.d, self.pub, self.also = d, (Publisher(d) if publish else None), also
    self.valid = 0
    self.out_at = []          # (validTimeNs, pass time)

  def __call__(self, t):
    if self.d.valid_ns != self.valid:
      self.valid = self.d.valid_ns
      self.out_at.append((self.valid, t))
    if self.also:
      self.also(t)
    if self.pub:
      self.pub(t)


def one_cam_loader(name, serial):
  """the example pod with only its camera 0 calibrated: the side then depends on that one camera alone."""
  doc = example_document(serial)
  doc["cameras"] = [c for c in doc["cameras"] if c["cam"] == 0]
  return calibration.parse(doc)


def one_cam_daemon(**kw):
  return podtrackd.PodTrackDaemon(prefs(right=None), one_cam_loader, core_factory=fake_factory(), **kw)


def frames_seen(core):
  """(camera, mid ns, step ns) of every frame the core was given, in the order given."""
  return [(f[0], ns(f[1]), ns(call[0])) for call in core.calls for f in call[1]]


def quantile_fn(p50, p99, mx):
  """latency (s) from a uniform draw: piecewise linear through (0, 0.9 p50), (0.5, p50), (0.99, p99), (1, max): the measured link
  figures of TIMING A.2 (the simulation of ttd/latsim.py)."""
  pts = [(0.0, 0.9 * p50), (0.5, p50), (0.99, p99), (1.0, mx)]

  def q(u):
    for (u0, v0), (u1, v1) in zip(pts, pts[1:], strict=False):
      if u <= u1:
        return v0 + (v1 - v0) * (u - u0) / (u1 - u0)
    return mx
  return q


DISTS = {"binned ML only": quantile_fn(0.0539, 0.0565, 0.071), "binned + video": quantile_fn(0.0613, 0.064, 0.081),
         "4K ML only": quantile_fn(0.0816, 0.092, 0.108), "4K + video": quantile_fn(0.110, 0.133, 0.137)}


def drawn_latency(dist, seed):
  """a latency FUNCTION per camera: seeded draws from one of the distributions above."""
  rngs = {c: random.Random(seed * 10 + i) for i, c in enumerate(CAMS)}
  return {c: (lambda cam, mid, r=rngs[c]: ns(DISTS[dist](r.random()))) for c in CAMS}


# ---------------------------------------------------------------- the real core behind the daemon
class SceneCore:
  """REAL tracker core (Python or native) with the scene's detections: the daemon's frame `l0` at mid-exposure m becomes the scene's
  `L0` image rendered at m (relative to `base_ns`); the ego motion is the scene's (constant speed, straight), sampled every 50 ms."""

  def __init__(self, which, config, base_ns, left, right):
    cal = [S.make_calib(n) for n in S.CAM_NAMES]
    self.calibs = {c.name: c for c in cal}
    self.core = (PodTracker if which == "python" else N.NativePodTracker)(config, cal)
    self.base_ns, self.left, self.right = base_ns, left, right
    self.steps, self.outs, self.used = [], [], []
    self.ego_t = None

  def set_camera(self, calib, mode="refine"):
    return 0                  # the scene's own cameras are the core's: the daemon's calibration of the rig is not used here

  def remove_camera(self, name):
    pass

  def rel(self, t):
    return round((ns(t) - self.base_ns) * 1e-9, 9)

  def step(self, t, meas, ego):
    tr = self.rel(t)
    assert not self.steps or tr > self.steps[-1], (self.steps[-1], tr)          # core time strictly increasing
    frames = []
    for f in meas.frames:
      name, tf = f.cam.upper(), self.rel(f.t)
      frames.append(cam_frame(name, self.calibs[name], tf, self.left if name[0] == "L" else self.right))
      self.used.append((f.cam, ns(f.t)))
    if self.ego_t is None:
      self.ego_t = round(tr - 0.15, 9)
    samples = []
    while self.ego_t + 0.05 <= tr + 1e-9:
      self.ego_t = round(self.ego_t + 0.05, 9)
      samples.append(EgoSample(self.ego_t, S.EGO_V, 0.0))
    out = self.core.step(tr, Measurements(frames, None), samples)
    self.steps.append(tr)
    self.outs.append(out)
    return out


def scene_daemon(which, left, right, **kw):
  holder = []

  def make(config, calibs, which_=None):
    holder.append(SceneCore(which, config, S0, left, right))
    return holder[-1], which
  d = new_daemon(core_factory=make, **kw)
  return d, holder


def side_diffs(ref, got, side):
  """discrete differences of one side between two output lists (ids under first-appearance labels, zone state, raw_on, occupying)."""
  sgn = 1 if side == "left" else -1

  def lab(outs):
    lb = {}
    for o in outs:
      for t in sorted((t for t in o.tracks if sgn * t.y > 0 and t.id not in lb), key=lambda t: (round(t.x / 0.5), round(t.y / 0.5))):
        lb[t.id] = len(lb) + 1
    return lb
  la, lb = lab(ref), lab(got)
  diffs = []
  for k, (a, b) in enumerate(zip(ref, got, strict=True)):
    ia = sorted(la[t.id] for t in a.tracks if sgn * t.y > 0)
    ib = sorted(lb[t.id] for t in b.tracks if sgn * t.y > 0)
    if ia != ib:
      diffs.append((k, "ids", ia, ib))
    za, zb = a.zones[side], b.zones[side]
    for f in ("state", "raw_on"):
      if getattr(za, f) != getattr(zb, f):
        diffs.append((k, "zone", f, getattr(za, f), getattr(zb, f)))
    if sorted(la.get(i, -i) for i in za.occupying_ids) != sorted(lb.get(i, -i) for i in zb.occupying_ids):
      diffs.append((k, "zone", "occupying_ids"))
  return diffs


# ================================================================ T-A1 / T-A2: one camera, constant latency, every phase
def run_one_camera(period_ms, latency_ms, phase_ms, budget_ms=None, healthy_second=False):
  """`healthy_second`: the pod has both cameras; camera 1 delivers at once for the whole run, so the side is judged on camera 0's
  loss alone (`handed` lists camera 0's frames only)."""
  FakeCore.instances.clear()
  kw = {} if budget_ms is None else dict(latency_budget_ms=budget_ms)
  d = podtrackd.PodTrackDaemon(prefs(right=None), loader, core_factory=fake_factory(), **kw) if healthy_second else one_cam_daemon(**kw)
  cam, second = ("left", 0), ("left", 1)
  cameras = (cam, second) if healthy_second else (cam,)
  until = S0 + 1_000 * MS                                 # frames with mid-exposure in the first second, then 0.6 s to drain
  handed = []
  t = feed_stream(d, S0, until + 600 * MS, step_ns=MS, cameras=cameras, period_ns=period_ms * MS, latency_ns={cam: latency_ms * MS},
                  phases_ns=dict.fromkeys(cameras, phase_ms * MS), lanes=False,
                  keep=lambda c, fid, mid: c == second or (mid < until and not handed.append(mid)))
  return d, handed, t


@pytest.mark.parametrize("period_ms", [50, 100])
@pytest.mark.parametrize("latency_ms", [0, 54, 64, 81, 100])
def test_TA1_every_frame_within_the_budget_is_used_whatever_its_phase(period_ms, latency_ms):
  for phase in range(0, 100, 5):
    d, handed, _ = run_one_camera(period_ms, latency_ms, phase)
    seen = frames_seen(FakeCore.instances[-1]) if FakeCore.instances else []
    assert d.counters.refused_late == 0 and d.counters.refused_late_by_cam == [0, 0, 0, 0], (phase, d.counters)
    assert [m for _, m, _ in seen] == handed, phase                                  # each exactly once, in time order
    assert all(step == end_of(m) for _, m, step in seen), phase                      # in its own window, stepped at the window end


@pytest.mark.parametrize("period_ms", [50, 100])
@pytest.mark.parametrize("latency_ms", [110, 137, 170, 250])
def test_TA2_frames_lost_equal_the_closed_form(period_ms, latency_ms):
  for phase in range(0, 100, 5):
    d, handed, t = run_one_camera(period_ms, latency_ms, phase, healthy_second=latency_ms == 250)
    lost = [m for m in handed if (m - S0) % W + latency_ms * MS > 200 * MS]          # offset in the window + latency > W + D
    seen = frames_seen(FakeCore.instances[-1]) if FakeCore.instances else []
    seen = [f for f in seen if f[0] == "l0"]                                         # camera 0, the slow one
    assert d.counters.refused_late == len(lost) == d.counters.refused_late_by_cam[0], (phase, d.counters, len(lost))
    assert [m for _, m, _ in seen] == [m for m in handed if m not in lost], phase
    assert all(step == end_of(m) for _, m, step in seen), phase
    if latency_ms == 250:
      assert len(lost) == len(handed) > 0
      m = d.build(t)                                       # 0.6 s after the last frame: all lost, the camera stale, its late bit set
      assert zone(m, "left") == ("unknown", "stale") and d.stale_cameras("left") == [0]
      assert m.podTracks.health.lateCameraMask == 0b0001 and list(m.podTracks.health.refusedLateByCamera)[0] == len(lost)


# ================================================================ T-A3: four cameras, drawn latencies, 10 minutes
def run_drawn(dist, budget_ms, seconds=600.0):
  d = new_daemon(latency_budget_ms=budget_ms)
  handed = dict.fromkeys(CAMS, 0)
  masks = [0, 0]                                           # [OR of the per-window masks, last window seen]

  def every_window(t):
    if t // W != masks[1]:
      masks[1] = t // W
      masks[0] |= d.late_camera_mask(t)

  def count(c, fid, mid):
    handed[c] += 1
    return True
  feed_stream(d, S0, S0 + ns(seconds), step_ns=MS, cameras=CAMS, latency_ns=drawn_latency(dist, 1),
              phases_ns={("left", 0): 0, ("left", 1): 25 * MS, ("right", 0): 13 * MS, ("right", 1): 38 * MS},
              drift_ppm={("left", 0): 100.0, ("left", 1): 100.0, ("right", 0): -80.0, ("right", 1): -80.0},
              lanes=False, car=False, event_ticks=True, keep=count, on_tick=every_window)
  n = sum(handed.values())
  late = d.counters.refused_late_by_cam
  return n, sum(late), [late[i] / max(1, handed[c]) for i, c in enumerate(CAMS)], masks[0]


def test_TA3_frame_loss_of_the_measured_latency_distributions():
  rows, res = [], {}
  for budget in (100, 150):
    for dist in DISTS:
      n, late, per_cam, mask = run_drawn(dist, budget)
      res[(dist, budget)] = (late / n, mask)
      rows.append(f"{dist:16s} budget {budget:3d} ms: frames {n}, refused late {late} ({100.0 * late / n:.3f} %), per camera "
                  f"{' '.join(f'{100 * x:.2f}' for x in per_cam)} %, lateCameraMask seen 0b{mask:04b}")
  print("\nT-A3 frames lost by the window rule (10 min, 4 cameras, drift +100 / -80 ppm, seeded):\n" + "\n".join(rows))
  assert res[("binned ML only", 100)][0] == 0.0 and res[("binned + video", 100)][0] == 0.0
  assert res[("4K ML only", 100)][0] <= 0.001
  assert abs(res[("4K + video", 100)][0] - 0.13) <= 0.015 and res[("4K + video", 100)][1] == 0b1111
  assert all(res[(dist, 150)][0] == 0.0 for dist in DISTS)
  assert res[("binned + video", 100)][1] == 0 and res[("4K + video", 150)][1] == 0


@pytest.fixture
def measurement_rule_only(monkeypatch):
  """the 250 ms arrival rule off (test_podtrackd_silent.py has it): these tests are about the gap in MEASUREMENT time (TIMING A.5)."""
  monkeypatch.setattr(podtrackd, "SILENT_NS", 10 ** 18)


# ================================================================ T-A4: 7 s silence of both pods, then data
def test_TA4_silence_steps_every_window_and_goes_stale_in_measurement_time(measurement_rule_only):
  FakeCore.instances.clear()
  d = new_daemon()
  rec = Passes(d)
  last = {}

  def note(c, fid, mid):
    last[c] = mid
    return True
  t = feed_stream(d, S0, S0 + 1_500 * MS, step_ns=MS, keep=note, on_tick=rec)
  last_before = dict(last)
  silence_end = t + 7_000 * MS
  t = feed_stream(d, t, silence_end, step_ns=MS, cameras=(), on_tick=rec)
  after = []
  t = feed_stream(d, t, t + 1_000 * MS, step_ns=MS, keep=lambda c, fid, mid: not after.append(mid), on_tick=rec)
  core = FakeCore.instances[-1]
  steps = [ns(c[0]) for c in core.calls]
  assert all(b - a == W for a, b in zip(steps, steps[1:], strict=False)), "a window was skipped, repeated or stepped backwards"
  msgs = [m for m in rec.pub.msgs if m["valid"] > 0]
  assert all(m["valid"] % W == 0 and 120 * MS <= m["t"] - m["valid"] <= 170 * MS for m in msgs)
  assert max(m["left_age"] for m in msgs) >= 7000 and all(m["tracks"] == 0 for m in msgs)
  gap_ok = lambda m, side: all(m["valid"] - last_before[c] <= STALE_GAP_NS for c in CAMS if c[0] == side)   # noqa: E731
  silent = [m for m in msgs if max(last_before.values()) < m["valid"] <= silence_end - 300 * MS]
  assert silent and any(not gap_ok(m, "left") for m in silent)
  for m in silent:
    for side in ("left", "right"):
      if gap_ok(m, side):
        assert m[side][1] != "stale", m
      else:
        assert m[side] == ("unknown", "stale"), m
  assert min(after) >= silence_end and min(after) in {m for _, m, _ in frames_seen(core)}      # the first frame after the silence is used
  assert d.counters.refused_late == 0


# ================================================================ T-A5: one side is independent of the other pod's latency (REAL core)
RIGHT_CASES = ["absent", "54", "137", "250", "dies_5s", "4K_video"]


def run_two_pods(which, case, n_s=15.0):
  d, holder = scene_daemon(which, left_cars(Y_THR), rcars())
  rec = Passes(d, publish=False)
  cams = LEFT if case == "absent" else CAMS
  lat = {c: 54 * MS for c in LEFT}
  if case == "4K_video":
    lat.update({c: f for c, f in drawn_latency("4K + video", 7).items() if c[0] == "right"})
  elif case not in ("absent", "dies_5s"):
    lat.update({c: int(case) * MS for c in CAMS if c[0] == "right"})
  else:
    lat.update({c: 54 * MS for c in CAMS if c[0] == "right"})
  keep = (lambda c, fid, mid: c[0] == "left" or mid < S0 + 5_000 * MS) if case == "dies_5s" else None
  feed_stream(d, S0, S0 + ns(n_s), step_ns=MS, cameras=cams, latency_ns=lat, phases_ns={("left", 0): 7 * MS, ("left", 1): 32 * MS,
              ("right", 0): 20 * MS, ("right", 1): 45 * MS}, lanes=False, keep=keep, on_tick=rec)
  assert len(holder) == 1 and d.counters.core_errors == 0
  return holder[0], rec.out_at, d


_TA5_REF = {}
@pytest.mark.parametrize("case", RIGHT_CASES[1:])
@pytest.mark.parametrize("which", CORES)
def test_TA5_left_side_independent_of_the_right_pod(which, case):
  if which not in _TA5_REF:
    _TA5_REF[which] = run_two_pods(which, "absent")
  ref_core, ref_at, _ = _TA5_REF[which]
  assert any(o.zones["left"].state == "occupied" for o in ref_core.outs) and any(o.zones["left"].state == "free" for o in ref_core.outs)
  core, at, d = run_two_pods(which, case)
  assert core.steps == ref_core.steps                                              # the same windows, stepped at the same times
  assert at == ref_at                                                              # each window's output at the same wall time
  w, diffs = compare(ref_core.outs, core.outs)
  kinds = sorted({(x[1], x[2]) if x[1] == "zone" else (x[1],) for x in diffs}, key=str)
  print(f"T-A5 {which} right={case}: {w} discrete {len(diffs)} {kinds} late {d.counters.refused_late}")
  if diffs:
    k = diffs[0][0]
    print("  first difference, cycle", k, "t", core.steps[k], [(t.id, round(t.x, 2), round(t.y, 2), t.state, round(t.p_exist, 3),
                                                                round(float(np.sqrt(np.asarray(t.point_cov)[1, 1])), 2)) for t in core.outs[k].tracks])
  assert not diffs, diffs[:5]
  assert w["pos"] <= TOL["pos"] and w["heading_deg"] <= TOL["heading_deg"] and w["speed"] <= TOL["speed"], w
  assert w["cov_rel"] <= TOL["cov_rel"] and w["p_exist"] <= TOL["p_exist"] and w["p_zone"] == 0.0, w
  if case == "250":
    assert d.counters.refused_late > 0 and sum(d.counters.refused_late_by_cam[:2]) == 0


# ================================================================ T-A6: start-up
def test_TA6_first_frame_defines_the_grid_and_an_old_frame_cannot_start_it():
  FakeCore.instances.clear()
  d = new_daemon()
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), S0)
  mid = S0 + 37 * MS                                       # an arbitrary phase
  formed = []
  d.on_detections(det_msg("left", 0, 1, mid - 230 * MS), mid)       # older than W + D when it arrives: its window has closed
  assert d.counters.refused_late == 1 and d.last_window is None and d.pending == {}
  for t in range(mid, mid + 400 * MS, MS):
    if t == mid + 10 * MS:
      d.on_detections(det_msg("left", 0, 2, mid), t)
    d.tick(t)
    while d.cycles:                                        # (the worker takes it)
      cy = d.cycles.popleft()
      formed.append((t, cy.window, len(cy.frames)))
  assert formed[0] == (end_of(mid) + 100 * MS, mid // W, 1)                           # the first frame's window, closed at its end + D
  assert [f[0] for f in formed] == [end_of(mid) + 100 * MS + k * W for k in range(len(formed))]


# ================================================================ T-A7: frame gaps, stale in measurement time
GAPS_MS = (250, 300, 350, 2000)


def gap_keep(shift_ns):
  """per camera: 1.5 s at 20 Hz, then each gap of GAPS_MS (consecutive delivered frames that far apart) followed by 1 s at 20 Hz."""
  drop = []
  k = 30
  for g in GAPS_MS:
    drop.append((k + 1, k + g // 50 - 1))
    k += g // 50 + 20
  return (lambda c, fid, mid: not any(a <= fid - 1 <= b for a, b in drop)), k


def run_gaps(shift_ms, extra_latency_ms=0, event_ticks=False):
  FakeCore.instances.clear()
  d = podtrackd.PodTrackDaemon(prefs(right=None), loader, core_factory=fake_factory())
  keep, k_end = gap_keep(shift_ms * MS)
  delivered = {c: [] for c in LEFT}
  out = []

  def k2(c, fid, mid):
    ok = keep(c, fid, mid)
    if ok:
      delivered[c].append(mid)
    return ok

  def after(t):
    if not out or out[-1][0] != d.valid_ns:
      out.append((d.valid_ns, d.side_reason("left", t) == "stale"))
  start = S0 + shift_ms * MS
  feed_stream(d, start, start + k_end * 50 * MS + 400 * MS, step_ns=MS, cameras=LEFT, latency_ns=(15 + extra_latency_ms) * MS,
              phases_ns={("left", 0): 0, ("left", 1): 25 * MS}, lanes=False, car=False, keep=k2, on_tick=after, event_ticks=event_ticks)
  out = [o for o in out if o[0] > 0]
  expect = []
  for v, _ in out:
    gaps = [v - max(m for m in delivered[c] if m < v) for c in LEFT if any(m < v for m in delivered[c])]   # windows end exclusive
    expect.append(len(gaps) < 2 or max(gaps) > STALE_GAP_NS)
  return out, expect, delivered


def test_TA7_stale_exactly_in_the_cycles_more_than_300ms_after_the_last_frame(measurement_rule_only):
  out, expect, delivered = run_gaps(0)
  assert [s for _, s in out] == expect
  first = min(min(v) for v in delivered.values())
  steady = [(v, s) for (v, s) in out if v > first + 400 * MS]
  # the 250 / 300 ms gaps never make the side stale; 350 ms and 2 s do, in exactly the cycles that the rule names
  t350 = S0 + (30 + 5 + 20 + 6 + 20) * 50 * MS            # frame index where the 350 ms gap starts (camera 0)
  assert not any(s for v, s in steady if v <= t350)
  assert any(s for v, s in steady if t350 < v < t350 + 400 * MS) and sum(s for _, s in steady) >= 1 + 16
  base = [s for _, s in out]
  for shift in range(1, 100):
    o, e, _ = run_gaps(shift, event_ticks=True)
    assert [s for _, s in o] == e, shift
    o2, e2, _ = run_gaps(shift, extra_latency_ms=40, event_ticks=True)
    assert [s for _, s in o2] == [s for _, s in o] and e2 == e, shift                 # 40 ms more latency changes nothing
  assert base == [s for _, s in run_gaps(0, extra_latency_ms=40)[0]]


# ================================================================ T-A8: the publisher is phase-locked to the grid
@pytest.mark.parametrize("step_ms,budget_ms", [(15, 100), (25, 100), (15, 150)])
def test_TA8_publish_instants_and_what_they_carry(step_ms, budget_ms):
  d = new_daemon(latency_budget_ms=budget_ms)
  pub = Publisher(d)

  def worker_then_publish(t):
    if d.cycles and t >= d.cycles[0].t_end_ns + d.budget_ns + step_ms * MS:      # the step takes step_ms after the window closes
      d.process_one()
    pub(t)
  feed_stream(d, S0, S0 + 3_000 * MS, step_ns=MS, process=False, on_tick=worker_then_publish)
  phase = (budget_ms + 20) % 50
  assert d.publish_phase_ns == phase * MS
  assert all((m["t"] - T0) % (50 * MS) == phase * MS for m in pub.msgs)
  first = [m for m in pub.msgs if m["valid"] > 0 and (m["t"] - budget_ms * MS - 20 * MS) % W == 0 and m["t"] > S0 + 1_000 * MS]
  assert len(first) >= 15
  for m in first:
    e = m["t"] - (budget_ms + 20) * MS                                                # the window that ended D + 20 ms ago
    assert m["valid"] == (e if step_ms <= 15 else e - W), (m, e)


def test_publish_phase_formula():
  assert next_publish_ns(T0 + 19 * MS, 20 * MS) == T0 + 20 * MS and next_publish_ns(T0 + 20 * MS, 20 * MS) == T0 + 70 * MS
  assert podtrackd.latency_budget_ns({}) == 100 * MS
  assert podtrackd.latency_budget_ns({"PODTRACKD_LATENCY_BUDGET_MS": "150"}) == 150 * MS
  assert podtrackd.latency_budget_ns({"PODTRACKD_LATENCY_BUDGET_MS": "20"}) == 60 * MS
  assert podtrackd.latency_budget_ns({"PODTRACKD_LATENCY_BUDGET_MS": "900"}) == 250 * MS
  assert podtrackd.latency_budget_ns({"PODTRACKD_LATENCY_BUDGET_MS": "x"}) == 100 * MS


def test_budget_is_read_from_the_environment_once_at_start_and_published(monkeypatch):
  monkeypatch.setenv("PODTRACKD_LATENCY_BUDGET_MS", "150")
  d = new_daemon()
  monkeypatch.setenv("PODTRACKD_LATENCY_BUDGET_MS", "80")
  assert d.budget_ns == 150 * MS and d.valid_age_max_ns == 350 * MS
  t = feed_stream(d, S0, S0 + 600 * MS)
  assert d.build(t).podTracks.health.reorderDelayMs == pytest.approx(150.0)


# ================================================================ T-A9: the main loop stalls 1 s (REAL core)
@pytest.mark.parametrize("which", CORES)
def test_TA9_stall_drops_what_it_says_and_the_state_equals_a_run_without_those_frames(which):
  stall = (S0 + 6_037 * MS, S0 + 7_037 * MS)
  lat = {c: 54 * MS for c in CAMS}
  d, holder = scene_daemon(which, left_cars(Y_THR), rcars())
  handed = [0]

  def count(c, fid, mid):
    handed[0] += 1
    return True
  t = feed_stream(d, S0, S0 + 12_000 * MS, step_ns=MS, latency_ns=lat, lanes=False, stall=stall, keep=count)
  a = holder[-1]
  c = d.counters
  assert c.core_errors == 0 and all(y > x for x, y in zip(a.steps, a.steps[1:], strict=False))
  assert c.dropped_cycles >= 1 and c.dropped_frames >= c.dropped_cycles and c.refused_late > 0
  in_flight = len(d.pending) + sum(len(cy.frames) for cy in d.cycles)
  assert handed[0] == c.used + c.refused_late + c.dropped_frames + in_flight          # every frame is accounted for
  assert d.build(t).podTracks.health.droppedFrames == c.dropped_frames
  used = set(a.used)
  d2, holder2 = scene_daemon(which, left_cars(Y_THR), rcars())
  feed_stream(d2, S0, S0 + 12_000 * MS, step_ns=MS, latency_ns=lat, lanes=False,
              keep=lambda cam, fid, mid: (f"{cam[0][0]}{cam[1]}", mid) in used)
  b = holder2[-1]
  assert d2.counters.refused_late == 0 and d2.counters.dropped_cycles == 0
  resume = (stall[1] - S0) * 1e-9
  ka = [k for k, s in enumerate(a.steps) if s > resume]
  kb = [b.steps.index(a.steps[k]) for k in ka]
  assert len(ka) > 30
  w, diffs = compare([b.outs[k] for k in kb], [a.outs[k] for k in ka])
  print(f"T-A9 {which}: after the stall vs the same frames without it: {w} discrete {len(diffs)}")
  assert not diffs, diffs[:5]
  assert w["pos"] <= 1e-5 and w["speed"] <= 1e-5 and w["p_exist"] <= 1e-6 and w["cov_rel"] <= 1e-5 and w["p_zone"] <= 1e-6, w


# ================================================================ T-A10: late lane part, late detection part
def test_TA10_late_parts():
  FakeCore.instances.clear()
  d = new_daemon()
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), S0)
  mid = S0 + 40 * MS
  close = end_of(mid) + 100 * MS

  def run(t0, t1, events):
    for t in range(t0, t1, MS):
      for at, fn in events:
        if at == t:
          fn(t)
      d.tick(t)
      while d.process_one():
        pass
  # (1) detection part on time, lane part after the window closed: the frame is used with lanes None
  run(S0, close + 50 * MS, [(mid + 10 * MS, lambda t: d.on_detections(det_msg("left", 0, 1, mid), t)),
                            (close + 10 * MS, lambda t: d.on_lanes(lane_msg("left", 0, 1, mid), t))])
  core = FakeCore.instances[-1]
  assert d.counters.refused_late == 1 and d.counters.refused_late_by_cam == [0, 0, 0, 0]
  assert core.lanes_none == [("l0", True)] and d.counters.used == 1
  # (2) lane part on time, detection part late: no evidence, both counts + 1
  mid2 = mid + 200 * MS
  close2 = end_of(mid2) + 100 * MS
  run(close + 50 * MS, close2 + 50 * MS, [(mid2 + 10 * MS, lambda t: d.on_lanes(lane_msg("left", 0, 2, mid2), t)),
                                          (close2 + 5 * MS, lambda t: d.on_detections(det_msg("left", 0, 2, mid2), t))])
  assert d.counters.refused_late == 2 and d.counters.refused_late_by_cam == [1, 0, 0, 0]
  assert d.counters.used == 1 and d.counters.incomplete_frames == 1 and len(core.lanes_none) == 1


def test_part_arriving_exactly_at_the_close_is_used_one_ms_later_is_refused():
  d = new_daemon()
  d.on_link_state(link_msg([dict(serial="LSER"), dict(serial="RSER")]), S0)
  mid = S0 + 90 * MS                                       # window end S0 + 100, close S0 + 200
  d.on_detections(det_msg("left", 0, 1, mid), S0 + 200 * MS)
  d.on_detections(det_msg("left", 1, 1, mid), S0 + 201 * MS)
  assert len(d.pending) == 1 and d.counters.refused_late_by_cam == [0, 1, 0, 0]


# ================================================================ T-E4: link outages at the daemon level (hand-over A13-A15, P6 part)
def run_outage(which, gap_ms):
  """left pod: consecutive frames `gap_ms` apart once (both cameras), from scene time 6.0 s; a car standing in the left zone, cars on the
  right.  gap_ms None: no outage (reference)."""
  zone_car = [S.Car(0.0, 3.2, 0.0, -1.0)]
  d, holder = scene_daemon(which, zone_car, rcars())
  rec = Passes(d)
  reasons = []

  def note(t):
    if not reasons or reasons[-1][0] != d.valid_ns:
      reasons.append((d.valid_ns, d.side_reason("left", t), d.side_reason("right", t)))
  rec.also = note
  phases = {("left", 0): 7 * MS, ("left", 1): 32 * MS, ("right", 0): 20 * MS, ("right", 1): 45 * MS}
  out_start = S0 + 6_000 * MS

  def keep(c, fid, mid):
    if gap_ms is None or c[0] == "right":
      return True
    last_before = out_start + phases[c] - 50 * MS
    return not last_before < mid < last_before + gap_ms * MS
  n_s = 6.0 + (gap_ms or 0) / 1000 + 3.0
  feed_stream(d, S0, S0 + ns(n_s), step_ns=MS, latency_ns=54 * MS, phases_ns=phases, lanes=False, keep=keep, on_tick=rec)
  return holder[-1], rec, reasons, d, out_start


def zone_car_ids(core):
  return [[t.id for t in o.tracks if abs(t.y - 3.2) < 1.5 and abs(t.x + 1.0) < 2.5 and t.state != "tentative"] for o in core.outs]


@pytest.mark.parametrize("which", CORES)
def test_TE4_link_outages(which, measurement_rule_only):
  ref, ref_rec, _, _, out_start = run_outage(which, None)
  t_out = (out_start - S0) * 1e-9
  for gap in (300, 2000, 10_000):
    core, rec, reasons, d, _ = run_outage(which, gap)
    ret = t_out - 0.05 + gap / 1000                                       # scene time of the first frame after the outage (camera 0)
    steps = core.steps
    assert all(abs((b - a) - 0.1) < 1e-9 for a, b in zip(steps, steps[1:], strict=False)), gap      # stepped every window, no restart
    assert d.counters.dropped_cycles == 0 and d.counters.core_errors == 0
    # stale exactly when a camera's newest frame is more than 0.3 s (measurement time) before the cycle end
    stale_cycles = [(v - S0) * 1e-9 for v, rl, _ in reasons if rl == "stale" and v > S0 + 1_000 * MS]
    if gap <= 300:
      assert not stale_cycles, gap
    else:
      lo, hi = t_out - 0.05 + 0.032 + 0.3, ret                             # camera 1's last frame + 0.3 s ... the return
      assert stale_cycles and min(stale_cycles) > lo - 0.1 and min(stale_cycles) <= lo + 0.1 and max(stale_cycles) <= hi + 0.1, gap
    # the published left side is never free with the car standing in its zone
    assert not any(m["left"][0] == "free" for m in rec.pub.msgs), gap
    # the zone car keeps its id through the outage when the existence carries it (0.3 s and 2 s; E.2 numbers)
    ids = zone_car_ids(core)
    before = [i for i, s in zip(ids, steps, strict=True) if t_out - 1.0 < s < t_out]
    after = [i for i, s in zip(ids, steps, strict=True) if ret + 0.2 < s < ret + 1.0]
    if gap <= 2000:
      assert before and after and before[-1] == after[0], (gap, before[-1:], after[:1])
      first_fresh = next(k for k, s in enumerate(steps) if s >= ret + 0.05 - 1e-9)      # the window holding both cameras' first frames
      assert core.outs[first_fresh].zones["left"].state == "occupied", gap   # the core reads occupied in the first all-fresh cycle
    # the other side: discrete outputs identical to the run without the outage (A5)
    k0 = len(ref.steps) if len(ref.steps) < len(steps) else len(steps)
    diffs = side_diffs(ref.outs[:k0], core.outs[:k0], "right")
    assert not diffs, (gap, diffs[:5])
    # 0.3 s: the left side's discrete state after the return equals the run without the outage
    if gap == 300:
      k1 = next(k for k, s in enumerate(steps) if s > ret + 0.5)
      ld = [x for x in side_diffs(ref.outs[k1:k0], core.outs[k1:k0], "left")]
      assert not ld, ld[:5]
