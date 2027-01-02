"""A lane line never turns a zone `free`: the heading of a car beside us is not taken from a lane line (LaneConfig.c1 off).

A line that is not parallel to the road used to turn the rectangle of the car beside us out of the zone.  Made-up scene, round numbers."""
import ctypes as C
from dataclasses import replace
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.tests.test_podtrackd_lane_range import cal_msg
from openpilot.starpilot.sidepod.track import PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track import native as N
from openpilot.starpilot.sidepod.track.types import LaneLine
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

HW = 0.9
ZONE = ZoneConfig(ego_front=4.0, ego_rear=-1.0, ego_half_width=HW)
CALIBS = {n: replace(S.make_calib(n), group=int(n[0] == "R")) for n in S.CAM_NAMES}


def line(name, off, slant_deg):
  """a line on the road beside us, `off` m from our side at x = 0, turned outward by `slant_deg` -> pixels of the camera"""
  cal, side, pts = CALIBS[name], 1.0 if name[0] == "L" else -1.0, []
  R, t = cal.T_cam_to_vehicle[:, :3], cal.T_cam_to_vehicle[:, 3]
  for x in np.arange(-6.0, 8.0, 0.1):
    q = R.T @ (np.array([x, side * (HW + off + x * math.tan(math.radians(slant_deg))), 0.0]) - t)
    if q[2] > 0.3:
      u, v = (cal.K @ (q / q[2]))[:2]
      if 0 <= u < cal.width and 0 <= v < cal.height:
        pts.append((u, v))
  return [LaneLine(0, 0.9, np.array(pts))] if len(pts) > 5 else []


def drive(core, lines, monkeypatch, c1=None):
  """a car passes on each side, 4.6 m beside us at 2 m/s: its near edge is 0.25 m inside the zone.  -> per cycle (left, right) zone states"""
  with monkeypatch.context() as m:
    real = S.render

    def render(*a):
      frames = real(*a)
      for f in frames:
        f.lanes = [LaneLine(ln.kind, ln.score, ln.pts.copy()) for ln in lines.get(f.cam, [])]
      return frames

    m.setattr(S, "render", render)
    cfg = TrackerConfig()
    cfg.zone = ZONE
    if c1 is not None:
      cfg.lane.c1 = c1
    make = PodTracker if core == "python" else N.NativePodTracker
    out = S.Drive(make, CALIBS, cars=[S.Car(0.0, 4.6, -2.0, 12.0), S.Car(0.0, -4.6, 2.0, -12.0)], config=cfg).run(160)
  return [(o.zones["left"].state, o.zones["right"].state) for o in out]


def newly_free(got, base):
  return [(k, s) for k, (g, b) in enumerate(zip(got, base, strict=True)) for s in (0, 1) if g[s] == "free" and b[s] != "free"]


@pytest.mark.parametrize("off", [0.5, 1.4])
@pytest.mark.parametrize("slant", [-6.0, -4.0, 2.0, 4.0, 6.0])
@pytest.mark.parametrize("core", ["python", "native"])
def test_a_slanted_line_does_not_free_the_zone(core, slant, off, monkeypatch):
  base = drive(core, {}, monkeypatch)
  assert {"occupied", "free"} <= {s for z in base for s in z}            # the cars are seen in the zone, and leave it
  assert newly_free(drive(core, {n: line(n, off, slant) for n in CALIBS}, monkeypatch), base) == []


@pytest.mark.parametrize("core", ["python", "native"])
def test_the_scene_can_fail(core, monkeypatch):
  """with the coupling forced on, the same scene does free the zone: the test above looks at the right thing"""
  base = drive(core, {}, monkeypatch, c1=True)
  assert newly_free(drive(core, {n: line(n, 0.5, 6.0) for n in CALIBS}, monkeypatch, c1=True), base)


def test_the_coupling_is_off_in_both_defaults():
  assert TrackerConfig().lane.c1 is False
  c = N.Config()
  N.lib().pt_config_default(C.byref(c))                                  # the compiled core has its own default list
  assert c.lane.c1 == 0


@pytest.mark.parametrize("per_frame", [False, True])
def test_the_daemon_does_not_switch_the_coupling_on(per_frame):
  """the defaults above are off, and the daemon, built the normal way and running, has not changed that in its settings or in the core it made"""
  d = podtrackd.PodTrackDaemon(U.prefs(), U.loader, per_frame=per_frame)
  d.on_pod_calibration(cal_msg({"left": "inRange", "right": "inRange"}), U.T0)
  U.feed_stream(d, U.T0, U.T0 + 500 * U.MS)
  assert d.core is not None
  assert d.config.lane.c1 is False and d.core.cfg.lane.c1 is False
  assert d.core_name != "native" or d.core._cfg_c.lane.c1 == 0           # what the compiled core was created with
