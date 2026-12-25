"""Full simulated drives of a pod that differs from the calibrator's built-in assumptions (podcal_odd.py)."""
import functools

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests import podcal_sim as ps


def drive(scn, **kw):
  cal = PodCalibrator("P0", **kw)
  return ps.drive(scn, {"P0": cal}), cal


@functools.lru_cache(maxsize=None)
def without_record():
  return drive(odd.scenario("left"))


def test_without_its_record_the_odd_pod_never_calibrates():
  res, _ = without_record()
  pods = [out["P0"] for _, out in res.steps]
  assert len(pods) > 4 * odd.DRIVE_S - 8
  assert all(p.status.name != "calibrated" for p in pods)
  assert all(c.trustedRangeM == 0.0 for p in pods for c in p.cameras)
