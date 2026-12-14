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


# ---- revision 4.3 simulator scenarios (package R4d, D0): none of them a default
def _angle_deg(ra, rb):
  return float(np.degrees(np.linalg.norm(ps._log(ra @ rb.T))))


def test_in_a_wash_the_car_speed_is_the_conveyors_and_it_does_not_yaw():
  for creep in (0.25, 0.0):
    wash = ps.Wash(200.0, dur_s=60.0, push_deg=2.5, creep_mps=creep)
    w = ps.World(ps.Scenario(profile="town", duration_s=300, seed=11, inject=ps.Inject(washes=(wash,))))
    k0, k1 = int(205.0 * ps.BASE_HZ), int(255.0 * ps.BASE_HZ)
    assert np.abs(w.v[k0:k1] - creep).max() < 0.03, (creep, w.v[k0:k1].min(), w.v[k0:k1].max())
    assert np.abs(w.om[int(190.0 * ps.BASE_HZ):int(266.0 * ps.BASE_HZ)]).max() < 1e-9
    assert np.abs(w.v[int(190.0 * ps.BASE_HZ):int(197.0 * ps.BASE_HZ)]).max() < 0.05      # the car stands before it


def test_a_wash_pushes_the_pod_every_1_2_to_2_s_by_at_most_the_push_and_leaves_it_where_stated():
  wash = ps.Wash(100.0, dur_s=60.0, push_deg=5.0, end_dev_deg=(0.3, 0.4, 3.5))
  w = ps.World(ps.Scenario(profile="town", duration_s=200, seed=12, inject=ps.Inject(washes=(wash,))))
  plan = w._wash_plan(0, wash)
  gaps = np.diff([tk for tk, _ in plan[1:-1]])
  assert gaps.min() >= 1.2 - 1e-9 and gaps.max() <= 2.0 + 1e-9 and len(plan) > 20
  yaw = [x[2] for _, x in plan[:-1]]
  assert np.abs(np.diff(yaw)).max() <= 5.0 + 1e-9 and np.abs(yaw).max() <= 5.0 + 1e-9
  spec = w.scn.pods[0]
  assert abs(_angle_deg(w.r_vb(spec, 190.0), w.r_vb(spec, 90.0)) - np.linalg.norm([0.3, 0.4, 3.5])) < 0.05


def test_with_people_getting_in_the_pods_rate_equals_the_bodys_and_peaks_near_6_deg_per_s():
  inj = ps.Inject(people=(ps.People(100.0),), gyro_bias_dps=0.0, pod_gyro_vib_dps=0.0, cross_axis=0.0, scale=0.0)
  w = ps.World(ps.Scenario(profile="town", duration_s=200, seed=13, inject=inj))
  spec = w.scn.pods[0]
  t, acc, gyro = w.pod_stream(spec)
  r = w.r_vb(spec, 150.0)
  body = w.w[1::2][:len(t)]
  pod_in_v = gyro @ r.T
  win = (t > 105.0) & (t < 160.0)
  assert np.abs(pod_in_v[win] - body[win]).max() < 0.2 * ps.DEG           # the pod is rigid on the body (noise of the sensor model only)
  peak = np.abs(body[win][:, :2]).max() / ps.DEG
  assert 3.0 < peak <= 6.5, peak
  assert np.abs(w.v[int(111.0 * ps.BASE_HZ):int(172.0 * ps.BASE_HZ)]).max() < 0.05      # at a stop (the car brakes into it first)


def test_a_creep_ends_at_its_stated_angle_and_the_pods_gyro_carries_it():
  inj = ps.Inject(creeps=(ps.Creep(100.0, 20.0, (0.8, 0.6, 2.5)),), gyro_bias_dps=0.0, pod_gyro_vib_dps=0.0, cross_axis=0.0, scale=0.0)
  w = ps.World(ps.Scenario(profile="straight", duration_s=160, seed=14, inject=inj))
  spec = w.scn.pods[0]
  assert abs(_angle_deg(w.r_vb(spec, 140.0), w.r_vb(spec, 90.0)) - np.linalg.norm([0.8, 0.6, 2.5])) < 0.02
  assert _angle_deg(w.r_vb(spec, 110.0), w.r_vb(spec, 90.0)) > 0.4 * np.linalg.norm([0.8, 0.6, 2.5])
  t, acc, gyro = w.pod_stream(spec)
  body = w.w[1::2][:len(t)]
  idx = np.nonzero((t > 109.5) & (t < 110.5))[0]
  extra = np.array([gyro[i] @ w.r_vb(spec, t[i]).T - body[i] for i in idx]).mean(0)       # the creep's own rate at its middle: 1.5 * 2.7 / 20 = 0.2 deg/s
  assert 0.17 < np.linalg.norm(extra) / ps.DEG < 0.23


# [4.4] E0: re-recorded once for H3 (the heading in lane now fades between 2 and 1 m/s: body rate, hence the gyro streams, differ in the pull-aways; no random draw changed)
@pytest.mark.parametrize("profile,seed,digest", [("town", 21, "e36c2357ccf8fcd5314a46ee"), ("stopgo", 22, "99900eadd60b704b47de28c9")])
def test_the_streams_of_an_existing_scenario_are_byte_identical_to_before_r4d(profile, seed, digest):
  import hashlib
  w = ps.World(ps.Scenario(profile=profile, duration_s=120, seed=seed, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, -0.5, 2.0)),),
                           inject=ps.Inject(knocks=((60.0, (0.5, 0.2, 1.0)),))))
  h = hashlib.sha256()
  for arr in (*w.comma_stream()[1:], *w.pod_stream(w.scn.pods[0])[1:], w.v, w.w):
    h.update(np.ascontiguousarray(arr).tobytes())
  assert h.hexdigest()[:24] == digest


# ---- revision 4.4, package R4e E0: H3, the heading in lane fades between 2 and 1 m/s (it stepped at 1.0 m/s and gave body-rate spikes)
def _mc_scenario(case_id, set_name):
  from openpilot.starpilot.sidepod.tests.podcal_mc import mc
  c = next(x for x in mc.cases(set_name) if x["id"] == case_id)
  inj = ps.Inject()
  if set_name == "imu":
    inj = ps.Inject(kerbs_per_min=3.0, bump_scale=3.0 if c["profile"] == "rough" else 1.0, stops=tuple(map(tuple, c["stops"])), slams=tuple(c["slams"]),
                    hard_brakes=tuple(c["brakes"]), link_outages=tuple(map(tuple, c["outages"])))
  return mc.scenario(c, inj)


@pytest.mark.parametrize("case_id,set_name", [("imu-049", "imu"), ("clean-000", "clean"), ("clean-110", "clean")])
def test_H3_the_body_rate_has_no_one_sample_spike_at_1_m_per_s(case_id, set_name):
  w = ps.World(_mc_scenario(case_id, set_name))
  n = int(ps.BASE_HZ)                                          # the first and the last second are left out: the array ends have their own gradient artefact
  d = np.degrees(np.abs(np.diff(w.w[n:-n], axis=0)))
  assert float(np.percentile(d, 99.99)) < 60.0, float(np.percentile(d, 99.99))


@pytest.mark.parametrize("case_id", ["imu-049", "imu-082"])
def test_H3b_the_handling_integral_of_the_two_spike_runs_is_under_2_5_deg(case_id):
  from openpilot.starpilot.sidepod.tests.podcal_mc import mc
  c = next(x for x in mc.cases("imu") if x["id"] == case_id)
  d = mc.run_imu(c)
  assert d["handling_max_deg"] < 2.5, d["handling_max_deg"]
