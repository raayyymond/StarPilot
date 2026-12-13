"""The podcal simulator itself (no library): artefacts the Monte-Carlo review found in it."""
import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import podcal_sim as ps


@pytest.mark.parametrize("profile,seed", [("town", 3), ("stopgo", 4), ("straight", 5), ("unmarked", 6)])
def test_the_car_does_not_yaw_while_standing(profile, seed):
  w = ps.World(ps.Scenario(profile=profile, duration_s=300, seed=seed))
  still = np.abs(w.v) < 0.01
  assert still.sum() > 100
  assert np.abs(w.om[still]).max() < 0.02          # rad/s; the old sim turned corners at 0 m/s, up to 0.4 rad/s


@pytest.mark.parametrize("profile", ["straight", "unmarked", "town", "stopgo"])
@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5, 6])
def test_every_drive_starts_with_a_rest_period_before_the_first_pull_away(profile, seed):
  w = ps.World(ps.Scenario(profile=profile, duration_s=120, seed=seed))
  first = int(np.argmax(np.abs(w.v) > 0.5))
  assert first >= int(3.0 * ps.BASE_HZ), (profile, seed, first / ps.BASE_HZ)
