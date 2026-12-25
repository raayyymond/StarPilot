"""The SidepodTracker switch of podtrackd (track/world/wiring.py): old (default) / shadow / new."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, ownmask as OM
from openpilot.starpilot.sidepod.podtrackd import PodTrackDaemon
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests.test_owncar_filter import outlines
from openpilot.starpilot.sidepod.tests.test_ownmask import document
from openpilot.starpilot.sidepod.track.world import wiring


def left_car():
  """a car on the road 9 m behind the left pod's rear camera lens, seen by that camera (camera 1 of the dev rig below)."""
  m = calibration.parse(document()).cameras[1]
  pts = [(-7.0 + a * 2.3, 3.4 + b * 0.92, 0.0) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
  pts.append((-7.0, 3.4, 0.0))
  kx, ky = [], []
  for p in pts:
    d = m.rotation().T @ (np.array(p) - np.array(m.position))
    u, v = m.ray_to_pixel(d / np.linalg.norm(d))
    kx.append(float(u))
    ky.append(float(v))
  return ("car", 0.9, kx, ky, [1.0] * 5)


def run(mode, T_ns=2_000 * U.MS, with_outlines=True, threaded=False):
  d = U.new_daemon(prefs=U.prefs(right=None), own_car_mask=True)
  d.load_calibration = lambda name, serial: calibration.parse(document(serial))
  d.reload_calibrations()
  if with_outlines:
    d.body_outlines = outlines()
  d.set_tracker_mode(mode, **({"threaded": threaded, "isolate": False} if mode in ("shadow", "new") else {}))
  car = left_car()
  msgs = []
  U.feed_stream(d, U.T0, U.T0 + T_ns, cameras=(("left", 0), ("left", 1)), link_pods=[dict(serial="LSER")], yaw_rate=0.0,
                dets=lambda c, mid: [car] if c[1] == 1 else [], on_tick=lambda t: msgs.append((t, d.build(t))) if t % (50 * U.MS) == 0 else None)
  return d, msgs


def digest(msgs):
  out = []
  for t, m in msgs:
    p = m.podTracks
    out.append((t, str(p.left.state), str(p.left.reason), list(p.left.occupyingIds), [(o.id, round(o.x, 6), round(o.y, 6)) for o in p.tracks]))
  return out


def test_default_is_the_old_tracker():
  d = U.new_daemon()
  assert d.world is None
  d.set_tracker_mode("old")
  assert d.world is None
  d.set_tracker_mode("nonsense")
  assert d.world is None


def test_shadow_publishes_exactly_what_old_publishes_and_logs_the_new_one():
  _, old = run("old")
  d, shadow = run("shadow")
  assert digest(shadow) == digest(old)
  assert d.world.errors == 0 and d.world.last is not None and d.world.last["n_new"] >= 1
  assert d.world.last["zones"]["left"][1] == "occupied"


def test_shadow_thread_and_a_failing_shadow_never_touch_the_output(monkeypatch):
  _, old = run("old")
  monkeypatch.setattr(wiring.WorldPipe, "cycle", lambda self, *a: (_ for _ in ()).throw(RuntimeError("boom")))
  d, shadow = run("shadow", threaded=True)
  d.world.idle.wait(5.0)
  assert digest(shadow) == digest(old) and d.world.errors > 0 and d.counters.core_errors == 0
  d.world.close()


def test_new_publishes_the_new_trackers_tracks_and_zone():
  d, msgs = run("new")
  p = msgs[-1][1].podTracks
  assert str(p.left.state) == "occupied" and list(p.left.occupyingIds)
  ids = {o.id: o for o in p.tracks}
  assert set(p.left.occupyingIds) <= set(ids)
  o = ids[p.left.occupyingIds[0]]
  assert math.hypot(o.x + 7.0, o.y - 3.4) < 2.0 and o.seenByMask == 2 and len(p.laneBoundaries) > 0
  assert d.counters.core_errors == 0 and d.counters.worker_errors == 0


def test_new_without_a_body_outline_is_unknown_never_the_old_answer():
  """SR-03: the new tracker cannot run -> unknown, and no track of the old one beside it."""
  _, old = run("old", with_outlines=False)
  d, new = run("new", with_outlines=False)
  assert {s for _, s, *_ in digest(old)} - {"unknown"} and d.counters.core_errors == 0
  assert {(s, ids == [] and tracks == []) for _, s, _, ids, tracks in digest(new)} == {("unknown", True)}


def test_new_tracker_fault_makes_the_sides_unknown(monkeypatch):
  monkeypatch.setattr(wiring.WorldPipe, "cycle", lambda self, *a: (_ for _ in ()).throw(RuntimeError("boom")))
  d, msgs = run("new")
  assert d.counters.core_errors > 0 and str(msgs[-1][1].podTracks.left.state) == "unknown"


def test_per_frame_path_stays_on_the_old_tracker():
  d = PodTrackDaemon(U.prefs(), U.loader, core_factory=U.fake_factory(), per_frame=True)
  d.set_tracker_mode("new")
  assert d.world is None


def test_ego_path_dead_reckons():
  from openpilot.starpilot.sidepod.track.ego import EgoSample
  e = wiring.EgoPath()
  e.add([EgoSample(0.01 * i, speed=10.0, yaw_rate=0.0) for i in range(101)])
  pose, v, w = e.at(0.5)
  assert pose == pytest.approx((5.0, 0.0, 0.0)) and v == 10.0 and w == 0.0
  assert OM.VIEW_NAMES == ("front", "rear")
