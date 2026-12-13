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


# ---- revision 4.2 simulator corrections (R4c SIM)
@pytest.mark.parametrize("kind,profile,seed", [("cable_in", "straight", 45), ("cable_in", "town", 12), ("cable_in", "motorway_like", 7)])
def test_the_car_really_stands_around_a_handling(kind, profile, seed):
  profile = "straight" if profile == "motorway_like" else profile
  rem = ps.Removal(300.0, kind, dev_deg=(0.0, 1.0, 2.0))
  w = ps.World(ps.Scenario(profile=profile, duration_s=330, seed=seed, inject=ps.Inject(removals=(rem,))))
  a0, a1 = rem.t, rem.t + rem.reseat_s
  k0, k1 = int((a0 - 3.0) * ps.BASE_HZ), int(a1 * ps.BASE_HZ)
  assert np.abs(w.v[k0:k1]).max() < 0.05, np.abs(w.v[k0:k1]).max()
  assert np.abs(w.v[int((a0 - ps.Inject().removal_stop_lead_s) * ps.BASE_HZ) + int(15 * ps.BASE_HZ)]) < 0.05


def test_a_removal_with_a_rolling_car_is_refused_by_the_world():
  rem = ps.Removal(40.0, "cable_in")
  with pytest.raises(ValueError):
    ps.World(ps.Scenario(profile="straight", duration_s=60, seed=3, inject=ps.Inject(removals=(rem,), removal_stop_lead_s=1.0)))


def test_removal_lift_and_reseat_duration_are_scenario_fields():
  fast = ps.Removal(100.0, "cable_in", dev_deg=(0, 0, 3.0))
  slow = ps.Removal(100.0, "cable_in", dev_deg=(0, 0, 3.0), lift_deg=0.0, reseat_s=20.0)
  assert ps._removal_window(fast) == (100.0, 103.0) and ps._removal_window(slow) == (100.0, 120.0)
  scn = ps.Scenario(profile="straight", duration_s=140, seed=3, inject=ps.Inject(removals=(slow,)))
  w = ps.World(scn)
  r_mid = w.r_vb(scn.pods[0], 110.0)
  r_end = w.r_vb(scn.pods[0], 125.0)
  assert abs(np.degrees(np.linalg.norm(ps._log(r_mid @ r_end.T))) - 1.5) < 0.2        # halfway through a smoothstep of 3 deg: 1.5 deg left


@pytest.mark.parametrize("profile", ["town", "stopgo", "straight"])
def test_a_standing_car_does_not_bounce(profile):
  w = ps.World(ps.Scenario(profile=profile, duration_s=240, seed=8))
  still = np.abs(w.v) < 0.01
  assert still.sum() > 200
  core = still & (np.abs(w.a) < 0.01)
  core[:10] = False                                          # (the gradient at the start of the array)                       # (the edges of a stop carry the stop jerk and the suspension of the braking)
  assert core.sum() > 100
  rms = float(np.sqrt((w.w[core][:, :2] ** 2).mean())) / ps.DEG
  assert rms < 0.25, rms                                     # deg/s; the old bounce read 1.5 deg/s rms in town (the grade drift is 0.1)


def test_the_drawn_position_errors_and_comma_roll_differ_by_seed_and_follow_their_sigmas():
  worlds = [ps.World(ps.Scenario(profile="straight", duration_s=20, seed=s)) for s in range(1, 201)]
  err = np.array([list(w.pos_err) + [w.comma_roll_true] for w in worlds])
  assert err[:, 0].std() > 0.2 and err[:, 1].std() > 0.04 and err[:, 2].std() > 0.07 and err[:, 3].std() > 0.7
  assert abs(err[:, 0].std() - 0.30) < 0.05 and abs(err[:, 2].std() - 0.10) < 0.02 and abs(err[:, 3].std() - 1.0) < 0.15
  fixed = ps.World(ps.Scenario(profile="straight", duration_s=20, seed=1, inject=ps.Inject(pos_x_err=0.3, pos_y_err=0.03, pos_height_err=0.1, comma_roll_deg=1.0)))
  assert fixed.pos_err == (0.3, 0.03, 0.1) and fixed.comma_roll_true == 1.0


def test_device_motion_rate_is_bias_small_and_valid_from_10_s_or_never():
  w = ps.World(ps.Scenario(profile="straight", duration_s=60, seed=4))
  t, rate, valid = w.device_motion_stream()
  assert not valid[t < 10.0].any() and valid[t > 10.5].all()
  rest = (np.abs(w.v[::ps.BASE_HZ // 20][:len(t)]) < 0.01) & (t > 10.0)
  if rest.sum() > 40:
    assert np.linalg.norm(rate[rest].mean(0)) < 0.08 * ps.DEG
  w2 = ps.World(ps.Scenario(profile="straight", duration_s=60, seed=4, inject=ps.Inject(device_motion=False)))
  assert not w2.device_motion_stream()[2].any()
