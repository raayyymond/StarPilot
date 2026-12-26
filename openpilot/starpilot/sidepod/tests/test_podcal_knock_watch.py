"""The knock watches of the calibration (design "Problem 1": a knock noticed late, or never).  Simulated drives and made-up bins only.

The watches may only LOWER the trusted range: they never correct an angle, raise an event or change the status."""
import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import podcal_sim as ps

D = np.pi / 180.0


def one_pod(inject, duration_s=20.0, seed=1):
  return ps.Scenario(profile="town", duration_s=duration_s, seed=seed, pods=(ps.PodSpec("P0", "left"),), inject=inject)


@pytest.mark.parametrize("axis", [0, 1, 2], ids=["roll", "pitch", "yaw"])
def test_a_knock_pulse_carries_the_knock_angle_on_the_pod_gyro(axis):
  """the simulator: with `knock_pulse_s` the gyro of the knocked pod reads the turn; its sum over the pulse is the knock angle"""
  knock = [0.0, 0.0, 0.0]
  knock[axis] = 4.0
  streams = {}
  for name, inject in (("none", ps.Inject()), ("pulse", ps.Inject(knocks=((10.0, tuple(knock)),), knock_pulse_s=0.15))):
    scn = one_pod(inject)
    streams[name] = ps.World(scn).pod_stream(scn.pods[0])
  (t, _, plain), (_, _, knocked) = streams["none"], streams["pulse"]
  near = (t >= 9.9) & (t < 10.4)
  turned = np.sum(knocked[near] - plain[near], axis=0) * float(np.median(np.diff(t)))
  assert np.linalg.norm(turned) / D == pytest.approx(4.0, abs=0.2)


def test_without_a_pulse_a_knock_is_the_step_it_was():
  scn = one_pod(ps.Inject(knocks=((10.0, (4.0, 0.0, 0.0)),)))
  assert ps._dynamic_windows(scn.inject) == []
