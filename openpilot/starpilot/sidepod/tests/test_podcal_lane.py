"""podcal revision 4, step 4: the ray-domain lane tests (design 3.3): slots, sub-blocks, T1 coplanarity, T2 direction against a running
median, pair blocks with T3, singles.  Synthetic geometry uses the simulator's own lens and camera basis, never the library's."""
import functools
import inspect
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import facade, lane_direction as ld
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.lens import Lens
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

D = math.pi / 180
CAM = np.array([0.0, 0.0, 1.0])                                  # the lens, 1 m above the road


class Road:
  """a LEFT pod's forward camera (45 deg to the left of the travel direction, 30 deg down) looking at straight lines in a flat road"""

  def __init__(self, seed, offsets=(1.8, 5.4, 9.0), extra_pitch_deg=0.0, noise_px=1.5):
    self.rng = np.random.default_rng(seed)
    self.offsets = offsets
    self.noise = noise_px
    self.bias = [np.zeros(2) for _ in offsets]
    axes = ps.camera_axes(45 * D, (30 + extra_pitch_deg) * D)
    self.axes = axes
    self.lens = ps.FACTORY_LENS

  def frame(self, taper_idx=None, taper=0.0):
    out = []
    for j, off in enumerate(self.offsets):
      x = np.linspace(2.0, 45.0, 40)
      y = off - (taper * x if j == taper_idx else np.zeros_like(x))
      pts = np.stack([x, y, np.zeros_like(x)], 1) - CAM
      u, v, th = ps.project(self.lens, pts @ self.axes)
      ok = (th < 67 * D) & (u >= 0) & (u <= 1919) & (v >= 0) & (v <= 1279) & ((pts @ self.axes)[:, 2] > 0.05)
      a = math.exp(-0.05 / 5.0)
      self.bias[j] = a * self.bias[j] + self.rng.normal(0, 1.0 * math.sqrt(1 - a * a), 2)
      if ok.sum() >= 8:
        uv = np.stack([u[ok], v[ok]], 1) + self.bias[j] + self.rng.normal(0, self.noise, (int(ok.sum()), 2))
        out.append(ld.LaneLine(0, 0.9, uv))
    return out

  def truth_normals(self):
    """plane normal of each line in the camera frame (for matching slots)"""
    ns = []
    for off in self.offsets:
      p = np.array([[5.0, off, 0.0], [30.0, off, 0.0]]) - CAM
      c = p @ self.axes
      ns.append(ld._unit(np.cross(c[0], c[1])))
    return ns


def run(road, n_sub, taper_idx=None, taper=0.0, cam=None):
  cam = cam or ld.CameraLanes(Lens())
  subs = []
  for _ in range(n_sub * ld.SUB_FRAMES):
    cam.add_frame(road.frame(taper_idx, taper), 0.0)
    if cam.last is not None:
      subs.append(cam.last)
  return cam, subs


def _slot_dropped(sub, truth_n):
  if sub.reason == "taper" and not any(k for _, k in sub.slots):
    return True
  for n, kept in sub.slots:
    if math.degrees(ld._angle(n, truth_n)) < 2.5:
      return not kept
  return None


def test_L1_straight_lines_are_not_rejected_whatever_the_mount_attitude():
  """3 deg of extra pitch, straight parallel lines: nothing is rejected for geometry (the revision-3 spacing test rejected the forward camera)"""
  road = Road(1, extra_pitch_deg=3.0)
  cam, subs = run(road, 40)
  assert len(subs) == 40
  assert sum(1 for s in subs if s.reason) <= 2
  assert "spacing" not in cam.reasons


def test_L1b_clean_straight_drive_has_few_geometric_rejections_in_both_cameras(monkeypatch):
  """design 10.1: geometric rejections <= 15 % (mean per camera, pooled over drives); front / rear gap <= 5 points (MEDIAN over drives;
  Monte-Carlo: median 0.7 points, max 25).  R4c-patch T1: the original drive (seed 21) keeps its per-drive 15 % ceiling; the gap rule and the
  pooled 15 % are applied to a set of 5 drives (seeds 21-25)"""
  # Not a product setting: the product runs with facade.LANE_BLOCKS_USE_COMMA off; this exercises the switch turned on.
  monkeypatch.setattr(facade, "LANE_BLOCKS_USE_COMMA", True)      # short sub-blocks, so there are enough to take shares of
  gaps, pooled = [], [[0, 0], [0, 0]]
  for seed in (21, 22, 23, 24, 25):
    scn = ps.Scenario(profile="straight", duration_s=150, seed=seed, inject=ps.Inject(taper_share=0.0),
                      pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 4.0, 3.0)),))
    cal = PodCalibrator("P0")
    ps.drive(scn, {"P0": cal}, lanes=True)
    share = []
    for role in (0, 1):
      c = cal.acc[role]
      tot = c.sub_accepted + c.sub_rejected
      assert tot > 20 and "spacing" not in c.reasons
      share.append(c.sub_rejected / tot)
      pooled[role][0] += c.sub_rejected
      pooled[role][1] += tot
    if seed == 21:
      assert max(share) <= 0.15, share
    gaps.append(abs(share[0] - share[1]))
  assert all(r / t <= 0.15 for r, t in pooled), pooled
  assert float(np.median(gaps)) <= 0.05, gaps


@pytest.mark.parametrize("idx,need", [(0, 0.95), (1, 0.80), (2, 0.40)])
def test_L2_one_to_fifty_taper_with_three_lines_drops_the_tapering_slot(idx, need):
  """lines whose normals are >= 8 deg apart (T1's own condition); the far line's residual (0.17 deg) sits at the 0.15 threshold"""
  road = Road(2 + idx, offsets=(1.2, 3.0, 6.5))
  cam, _ = run(road, 15)                                       # straight road first: the T2 reference exists
  truth = road.truth_normals()[idx]
  cam, subs = run(road, 80, taper_idx=idx, taper=0.02, cam=cam)
  seen = [_slot_dropped(s, truth) for s in subs]
  seen = [x for x in seen if x is not None]
  assert len(seen) > 40
  assert sum(seen) / len(seen) >= need, sum(seen) / len(seen)


def test_L3_two_line_taper_after_15_s_of_straight_road_is_rejected_by_T2():
  road = Road(5, offsets=(1.8, 5.4))
  cam, subs = run(road, 15)
  assert sum(1 for s in subs if s.reason) <= 1
  cam, subs = run(road, 30, taper_idx=1, taper=0.02, cam=cam)
  rej = sum(1 for s in subs if s.reason == "taper")
  assert rej / len(subs) >= 0.80, rej / len(subs)
  assert cam.step_candidate                                        # 12 of 20 rejected: raised, not silently accepted


def test_L4_vertical_curvature_cancels_in_the_pod_direction():
  eps = 0.2 * D
  d_f = np.array([math.cos(eps), 0.0, -math.sin(eps)])         # a crest: the road falls away in front ...
  d_r = np.array([-math.cos(eps), 0.0, -math.sin(eps)])        # ... and behind
  m, d_az, d_el = ld.pair_direction(d_f, d_r, np.array([0.0, 0.0, 1.0]))
  assert math.degrees(math.acos(float(m @ np.array([1.0, 0, 0])))) < 0.1
  assert math.degrees(ld._angle(d_f, np.array([1.0, 0, 0]))) >= 0.15 and math.degrees(ld._angle(d_r, np.array([-1.0, 0, 0]))) >= 0.15
  assert abs(math.degrees(d_el)) == pytest.approx(0.4, abs=0.02) and abs(d_az) < 1e-9
  assert ld.pair_ok(d_az, d_el)
  assert not ld.pair_ok(0.0, 1.2 * D) and not ld.pair_ok(3.0 * D, 0.0)


def test_L5_no_function_of_the_module_takes_an_attitude_or_a_height():
  allowed = {"near_line_offset", "_ground_xy"}                   # the side check's near-line offset (a sign, never B)
  bad = ("r_vc", "r_vb", "height", "attitude", "rotation", "r_wb", "rpy")
  for name, obj in vars(ld).items():
    fns = []
    if inspect.isfunction(obj):
      fns = [(name, obj)]
    elif inspect.isclass(obj) and obj.__module__ == ld.__name__:
      fns = [(f"{name}.{n}", f) for n, f in vars(obj).items() if inspect.isfunction(f)]
    for qual, f in fns:
      if qual in allowed:
        continue
      for p in inspect.signature(f).parameters:
        assert not any(b in p.lower() for b in bad), f"{qual}({p})"


def test_pair_and_single_blocks_close_as_designed():
  lens = Lens()
  pod = ld.PodLanes(lens)
  road_f, road_r = Road(7), Road(8)
  events = []
  for i in range(400):                                          # forward camera alone: 15 sub-blocks make a single block
    why, ev = pod.add_frame(0, road_f.frame(), 0.0)
    events += ev
  assert [e[0] for e in events] == ["single"] * len(events) and len(events) >= 1
  pod.reset()
  events = []
  for i in range(150):                                          # both: 5 + 5 sub-blocks make a pair block
    for role, road in ((0, road_f), (1, road_r)):
      why, ev = pod.add_frame(role, road.frame(), 0.0)
      events += ev
  assert events and events[0][0] == "pair"
