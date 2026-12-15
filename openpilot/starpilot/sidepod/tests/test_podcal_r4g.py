"""podcal package R4g (design revision 4.6): the status order after a re-plug (G2)."""
import copy
import math

import pytest

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.msg import Status
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests.test_podcal_r4f import bg_state  # noqa: F401  (the calibrated B-and-G state, module fixture)


def test_TU1_a_counted_link_up_reads_recalibrating_at_once_and_range_zero():
  """removal-028 (an unplug of 34.9 s with a yaw of 3.5 deg, no moved event; R4f: 27 messages of  after the link-up): from the link-up until the pod is
  calibrated again every message reads , range 0, progress below 100"""
  from openpilot.starpilot.sidepod.tests.podcal_mc import mc
  c = next(x for x in mc.cases("removal") if x["id"] == "removal-028")
  rem = ps.Removal(c["t0"], c["kind"], dur_s=c["rdur"], dev_deg=tuple(c["rdev"]))
  scn = mc.scenario(c, ps.Inject(removals=(rem,)))
  cal = mc.make_cal()
  res = ps.drive(scn, {"P0": cal}, limit_s=c["t0"] + 150.0)
  a0, a1 = ps._removal_window(rem)
  seg = []
  for t, out in res.steps:
    if t > a1 + 0.05:
      seg.append(out["P0"])
      if out["P0"].status == Status.calibrated:
        break
  pre = seg[:-1]
  assert len(pre) > 40 and seg[-1].status == Status.calibrated and cal.moved_log == []
  assert all(p.status == Status.recalibrating for p in pre), sorted({p.status.name for p in pre})            # red: 27 messages of uncalibrated
  assert all(max(c_.trustedRangeM for c_ in p.cameras) == 0.0 and p.progress < 100 for p in pre)


def test_TU2_a_pod_that_was_never_calibrated_reads_uncalibrated_until_its_first_evidence():
  cal = PodCalibrator("P0")
  cal.connect(0.0)
  p = cal.step(0.25)
  assert p.status == Status.uncalibrated


def test_TU3_an_unplugged_pod_reads_uncalibrated(bg_state):
  cal0, t = bg_state
  cal = copy.deepcopy(cal0)
  cal.disconnect(t)
  assert cal.step(t + 0.25).status == Status.uncalibrated
