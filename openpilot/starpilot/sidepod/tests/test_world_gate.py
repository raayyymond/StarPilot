"""Five rules the porting gate could break without any test noticing."""
import copy
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.ownmask import PARTIAL
from openpilot.starpilot.sidepod.tests.test_world_fixes import beside, inject
from openpilot.starpilot.sidepod.tests.test_world_wiring import run
from openpilot.starpilot.sidepod.tests.world_util import World, moving, standing
from openpilot.starpilot.sidepod.podtrackd import PodTrackDaemon
from openpilot.starpilot.sidepod.track.world import WorldConfig, shape, wiring
from openpilot.starpilot.sidepod.track.world.filters import wrap


# ------------------------------------------------------------ shadow never publishes anything of the new tracker
def old_output():
  return SimpleNamespace(edges=[], t_ref=None, tracks=["old track"], zones={"left": SimpleNamespace(state="free")})


@pytest.mark.parametrize("threaded", [False, True])
def test_shadow_hands_back_the_old_output_object_every_cycle(monkeypatch, threaded):
  view = SimpleNamespace(id=7)
  answer = SimpleNamespace(state="occupied", cause="vehicle")
  monkeypatch.setattr(wiring.WorldPipe, "cycle", lambda self, *a: ([view], {"left": answer}, ("left",)))
  w = wiring.Wiring("shadow", threaded=threaded)
  try:
    for i in range(10):
      old = old_output()
      before = copy.deepcopy(old)
      got = w.apply(old, [], {}, None, None, [], 0.05 * i)
      assert got is old, i
      assert w.idle.wait(5.0)
      assert old == before, i
    assert w.errors == 0 and w.last["n_new"] == 1
  finally:
    w.close()


def test_shadow_daemon_publishes_the_object_of_the_old_core_every_cycle(monkeypatch):
  seen = []
  real = PodTrackDaemon._apply_world

  def spy(self, out, *a):
    before = (list(out.tracks), dict(out.zones))
    got = real(self, out, *a)
    seen.append(got is out and (list(out.tracks), dict(out.zones)) == before)
    return got
  monkeypatch.setattr(PodTrackDaemon, "_apply_world", spy)
  run("shadow")
  assert len(seen) >= 5 and all(seen)


# ------------------------------------------------------------ a clock restart keeps the holds (the held car is not seen again)
def test_a_restart_keeps_the_hold_of_a_car_that_is_not_seen_again():
  w = beside(T=1.0)
  held = set(w.trk.zones["left"].latch)
  for i in range(30):
    w.trk.frame(w.picture(9.0 + 0.05 * i, "rear", {}))
  a = w.trk.answers["left"]
  assert w.trk.stats["restart"] == 1 and not w.trk.tracks
  assert (a.state, a.cause) == ("occupied", "hold") and set(a.ids) == held
  assert {tv.id for tv in w.trk.publish()} >= held


# ------------------------------------------------------------ a box partly on our body is not a miss
def test_partial_boxes_do_not_count_as_misses():
  w = beside()
  w.run(1.5, {"a": standing(1.0, 3.2)}, a=dict(own=PARTIAL))       # past soft_s: these boxes no longer update the track
  (k,) = w.trk.tracks
  before = k.l
  w.run(2.0, {"a": standing(1.0, 3.2)}, a=dict(own=PARTIAL))
  assert k.l == pytest.approx(before)
  w.run(1.0, {})                                                    # and without any box it does fall: the car is in view
  assert k.l < before - 0.5


# ------------------------------------------------------------ publish looks ahead at most lead_max_s
def test_publish_looks_ahead_at_most_lead_max_s():
  w = World(v=10.0)
  w.run(2.0, {"a": moving(-8.0, 3.2, 14.0)})
  assert w.trk.tracks and WorldConfig().lead_max_s == 0.16
  at = lambda dt: [(v.id, v.x, v.y) for v in w.trk.publish(w.trk.t + dt, w.pose(w.trk.t))]
  assert at(1.0) == at(0.16)
  assert at(0.16) != at(0.0)


# ------------------------------------------------------------ heading tie: the bin nearest the shown heading
@pytest.mark.parametrize("shown", [0.3, -0.3, math.pi - 0.3, -math.pi + 0.3])
def test_a_heading_tie_goes_to_the_bin_nearest_the_shown_heading(shown):
  """our direction alone says "along the road" but not which end is the front: two equal bins, pi apart."""
  w = World(v=0.0)
  k = inject(w, 5.0, 3.2)
  cfg = w.trk.cfg
  pic = w.picture(w.t, "front", {"a": standing(5.0, 3.2)})
  box = w.trk._boxes(pic, 0.0)[0]
  box.pok = np.zeros_like(box.pok)                                  # no corner says anything
  k.hist[:] = 0.0
  k.stand, k.n_shape, k.h = True, 0, shown
  shape.update(k, box, np.array(pic.origin), 0.0, cfg)
  want = 0.0 if abs(shown) < math.pi / 2 else math.pi
  assert abs(wrap(k.h - want)) < 0.1, k.h
