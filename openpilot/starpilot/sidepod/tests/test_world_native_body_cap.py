"""Rule body_cap on the C++ core beside the reference: the made-up scenes of test_world_body_cap.py, random stories, and the whole tracker picture by picture."""
import dataclasses

import pytest

from openpilot.starpilot.sidepod.tests import test_world_body_cap as BC, world_state as WS
from openpilot.starpilot.sidepod.tests.test_world_native_zone import native_zone
from openpilot.starpilot.sidepod.tests.world_util import ZCFG, World

TOL = 1e-6


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("scene", BC.SCENES, ids=lambda f: f.__name__[6:])
def test_body_cap_scenes_on_both(scene, side):
  scene(native_zone, side=side)


@pytest.mark.parametrize("long_hold", [False, True])
@pytest.mark.parametrize("preset", ["default", "as_ported"])
def test_body_cap_never_makes_free_more_often_on_both(preset, long_hold):
  free, changed = BC.cap_never_more_free(native_zone, preset, long_hold, seeds=4)
  assert free > 10 and changed > 10, (free, changed)


class Both(World):
  """every picture goes to the reference and, as a whole frame, to the C++ core: the states must stay the same."""

  def __init__(self, side="left", v=10.0, rules=None):
    super().__init__(side=side, v=v, rules=rules)
    self.native = WS.NativeWorld(ZCFG, self.trk.cfg, self.trk.sides, rules=rules)
    self.native.set(WS.state_of(self.trk))
    frame = self.trk.frame

    def both(pic):
      self.native.picture(pic)
      self.native.stage("frame")
      taken = frame(pic)
      want = WS.state_of(self.trk)
      if not WS.close(WS.flat(want), self.native.get_flat(), TOL):
        d = WS.differences(want, self.native.get(), TOL)
        assert not d, (pic.t, d[:5])
      return taken
    self.trk.frame = both


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_whole_tracker_on_both(side):
  rules = dataclasses.replace(WS.PRESETS["default"], body_cap=True, body_cap_s=5.0)
  out = BC.ghost_drive(Both, side, 12.0, rules=rules)
  assert out[0][1].state == "occupied" and out[-1][1].block == "bodyCap"


def test_the_whole_tracker_at_a_red_light_on_both():
  rules = dataclasses.replace(WS.PRESETS["default"], body_cap=True, body_cap_s=1.0)
  assert all(a.state == "occupied" for _, a in BC.ghost_drive(Both, "left", 8.0, v=0.0, rules=rules))
