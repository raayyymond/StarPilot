"""podcal/height.py (design section 16, revision 4.11, package HF1): synthetic scenes with known truth, the own-speed line per stretch against
the creeping-queue scenario (red with the 4.10 mode rule), angle-space lens and speed scale, stretch gates and normal equations, sigma honesty
(Monte Carlo with counts), degenerate input, determinism.  Scenes: tests/podcal_height_sim.py."""
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import height as H
from openpilot.starpilot.sidepod.tests import podcal_height_sim as S

D = math.pi / 180


def run(cfg, truth, seed=1, seconds=600.0, n_obj=900, **kw):
  rec, info = S.make_scene(np.random.default_rng(seed), cfg, truth, seconds=seconds, n_obj=n_obj, **kw)
  return H.HeightEstimator(cfg).solve(rec), rec, info


@pytest.mark.parametrize("h", [0.9, 0.8, 0.64, 0.56])
def test_recovers_height(h):
  res, _, _ = run(S.make_cfg(), S.Truth(h=h))
  assert res.valid and abs(res.height - h) < 0.02, (h, res.height, res.reason)
  assert res.n_stretches >= 5 and res.accepted_share > 0.8


@pytest.mark.parametrize("h", [0.60, 1.25])
def test_real_high_and_low_mountings_are_followed_not_suspect(h):
  """T4: a pod truly at 0.60 m or 1.25 m (the prior is not a data group)"""
  res, _, _ = run(S.make_cfg(speed_std=0.003), S.Truth(h=h), seed=2)                # speed scale learned from the GNSS (16.3)
  assert abs(res.height - h) < 0.03 and not res.suspect and res.valid
  # with the raw-wheel-speed prior (2.5 %) the speed scale takes part of a 3.5-sigma-of-the-prior height: still followed, inside 3 published sigma
  res, _, _ = run(S.make_cfg(speed_std=0.025), S.Truth(h=h), seed=2)
  assert abs(res.height - h) < 3 * res.sigma_total and not res.suspect


def test_rotation_is_refined_jointly():
  cfg = S.make_cfg()
  truth = S.Truth(h=0.8, roll=1.0 * D, pitch=-0.6 * D, yaw=0.8 * D)
  res, _, _ = run(cfg, truth, seed=3)
  est = H.HeightEstimator(cfg)
  assert abs(res.height - 0.8) < 0.025
  assert abs(res.x[est.ix("roll")] - truth.roll) < 0.4 * D and abs(res.x[est.ix("pitch")] - truth.pitch) < 0.3 * D


def test_standing_plus_movers_up_to_half():
  for frac in (0.25, 0.5):
    res, _, _ = run(S.make_cfg(), S.Truth(h=0.8), seed=4, mover_frac=frac, mover_kind="mixed")
    assert abs(res.height - 0.8) < 0.04, (frac, res.height)


# ---------------------------------------------------------------- lens (angle space, by re-projection) and speed scale (a state with a prior)
def test_lens_error_in_angle_space_is_absorbed_by_its_states_when_the_prior_allows_it():
  lam = (0.0052, 0.0, 0.0052, 0.0, 0.0, 0.0, 0.0)               # 0.3 deg at 50 deg off axis, both cameras
  wide = S.make_cfg(lens_deg=0.3)
  res, _, _ = run(wide, S.Truth(h=0.9, lam=lam), seed=5)
  assert abs(res.height - 0.9) < 0.03 and abs(res.height - 0.9) < 2.5 * res.sigma_total
  # the lens is not a height error: with a record that says 0.05 deg the same 0.3 deg error moves the estimate by far less than a scale would
  tight = S.make_cfg(lens_deg=0.05)
  res2, _, _ = run(tight, S.Truth(h=0.9, lam=lam), seed=5)
  assert abs(res2.height - 0.9) < 0.05


def test_speed_scale_only_the_difference_with_height_is_in_the_data():
  """a speed 2 % too high reads as a pod 2 % (1.8 cm) off, whatever the other states do; the prior decides how much of it the height takes"""
  truth = S.Truth(h=0.9, sv=0.02)
  free, _, _ = run(S.make_cfg(speed_std=0.025), truth, seed=6)
  tight, _, _ = run(S.make_cfg(speed_std=0.0005), truth, seed=6)
  assert 0.004 < abs(tight.height - 0.9) < 0.026, tight.height            # almost nothing but the height (and a little the lens / pitch) can take it
  assert abs(free.height - 0.9) < abs(tight.height - 0.9) + 0.01          # a free speed scale lets the data say less about the height
  assert free.sigma_total > 0.9 * 0.025 * 0.7                            # the published sigma carries the speed-scale prior
  assert free.sigma_stat < 0.015
  good, _, _ = run(S.make_cfg(speed_std=0.002), S.Truth(h=0.9, sv=0.001), seed=6)
  assert abs(good.height - 0.9) < 0.012


# ---------------------------------------------------------------- queues (16.4): the line fit against the 4.10 mode rule
def stretch_heights(cfg, rec):
  est = H.HeightEstimator(cfg)
  return np.array([e.height for e in (est.fit_stretch(p) for p in est.split_stretches(rec)) if e.stored])


def test_creeping_queue_steady_speed_captures_the_mode_rule_and_the_line_rule_declines():
  """steady car speed, half the tracks a queue creeping at 0.7-1.2 m/s: a tight cluster below ratio 1.  4.10 (mode) reads the pod HIGH;
  4.11 sees no spread of the car's speed in the stretch and stores nothing (invalid, never a guess)"""
  mode_err, line_stored = [], 0
  for seed in range(4):
    cm = S.make_cfg(lens_deg=0.05, rule="mode")
    rec = S.make_scene(np.random.default_rng(seed), cm, S.Truth(), seconds=300, n_obj=500, mover_frac=0.5, mover_kind="creep", car_kind="steady")[0]
    mode_err += list(stretch_heights(cm, rec) - 0.9)
    r = H.HeightEstimator(S.make_cfg()).solve(rec)
    line_stored += r.n_stretches
    assert not r.valid and r.reason == "speed_not_spread", r.reason
  assert line_stored == 0
  assert np.max(mode_err) > 0.03, np.round(mode_err, 3)


@pytest.mark.parametrize("share", [0.5, 0.65])
def test_creeping_queue_with_the_cars_speed_changes_line_rule_is_on_the_safe_side(share):
  me, le = [], []
  for seed in range(5):
    rec = S.make_scene(np.random.default_rng(10 + seed), S.make_cfg(), S.Truth(), seconds=480, n_obj=900, mover_frac=share, mover_kind="creep")[0]
    me += list(stretch_heights(S.make_cfg(rule="mode"), rec) - 0.9)
    le += list(stretch_heights(S.make_cfg(), rec) - 0.9)
  me, le = np.array(me), np.array(le)
  print("queue share %.2f: mode rule up>4.5cm %.0f %% median %+.3f | line rule up>4.5cm %.0f %% median %+.3f (n %d / %d)"
        % (share, 100 * np.mean(me > 0.045), np.median(me), 100 * np.mean(le > 0.045), np.median(le), len(me), len(le)))
  assert np.median(le) <= 0.01                                   # the median is not on the dangerous side
  assert np.mean(le > 0.045) <= np.mean(me > 0.045) + 1e-9
  assert np.mean(me > 0.045) > 0.10                              # red: the 4.10 rule is pulled up by the queue


def test_a_ray_that_moves_while_the_car_stands_is_a_mover():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  g = cfg.pod

  def track(mover):
    t = np.arange(0, 4.0, 0.1)
    v = np.where(t < 1.2, 14.0, 0.0)
    pos = np.array([g.xy[0] + 9.0, g.xy[1] + 4.0])
    rows = []
    for k, tk in enumerate(t):
      p = pos.copy()
      rel = np.array([p[0] - g.xy[0], p[1] - g.xy[1], -0.9])
      rows.append((tk, 0, 0, 1, rel / np.linalg.norm(rel), v[k], 0.0))
      u = 0.9 if (mover and tk >= 1.2) else 0.0
      pos = pos - np.array([(0.5 * (v[k] + v[min(k + 1, len(v) - 1)]) - u) * 0.1, 0.0])
    return H.HRecords(*[np.array([r[i] for r in rows]) for i in range(7)])
  for mover, expect in ((False, 1), (True, 0)):
    d = est._prep(track(mover))
    c = est._select(est.mean, d)
    assert c.ntr == expect, (mover, c.ntr)


# ---------------------------------------------------------------- stretches and normal equations
def test_stretch_rule_and_gates():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(7), cfg, S.Truth(), seconds=400, n_obj=700)[0]
  parts = est.split_stretches(rec)
  assert len(parts) >= 3 and sum(len(p) for p in parts) == len(rec)
  for p in parts[:-1]:
    assert len(np.unique(p.track)) >= H.STRETCH_MIN_TRACKS and (p.t.max() - p.t.min()) >= H.STRETCH_DRIVE_S * 0.8
  # steady speed: no spread of 1 / v
  e = est.fit_stretch(S.make_scene(np.random.default_rng(7), cfg, S.Truth(), seconds=120, n_obj=250, car_kind="steady")[0])
  assert not e.stored and e.reason == "speed_not_spread" and e.spread < H.STRETCH_MIN_SPREAD
  # too few tracks
  e = est.fit_stretch(S.make_scene(np.random.default_rng(7), cfg, S.Truth(), seconds=120, n_obj=12)[0])
  assert not e.stored and e.reason in ("few_eligible_tracks", "few_tracks")


def test_stretch_equations_accumulate_serialise_and_do_not_depend_on_order():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(8), cfg, S.Truth(h=0.8), seconds=400, n_obj=700)[0]
  eqs = [est.fit_stretch(p) for p in est.split_stretches(rec)]
  r1 = est.result(eqs)
  r2 = est.result(list(reversed(eqs)))
  r3 = est.result([H.StretchEq.from_dict(e.to_dict()) for e in eqs])
  assert np.allclose(r1.x, r2.x) and np.allclose(r1.x, r3.x) and np.allclose(r1.cov, r3.cov)
  sig = [est.result(eqs[:k]).sigma_stat for k in range(1, len(eqs) + 1)]
  assert all(b <= a + 1e-12 for a, b in zip(sig, sig[1:])) and sig[-1] < 0.6 * sig[0]       # slow refinement: the sigma only shrinks
  assert abs(r1.height - 0.8) < 2 * r1.sigma_total                     # the speed-scale prior (2.5 %) is most of the sigma
  # the one-batch route and the accumulated route are the same estimator
  assert abs(est.solve(rec).height - r1.height) < 1e-9


def test_published_sigma_formula_of_16_5():
  assert H.published_sigma(0.0, 0.0, honesty=1.6, load=0.02) == pytest.approx(0.02)
  assert H.published_sigma(0.01, 0.0025, honesty=1.6, load=0.02) == pytest.approx(math.sqrt(0.016 ** 2 + 0.00225 ** 2 + 0.02 ** 2))


# ---------------------------------------------------------------- degenerate input: invalid, never an exception
def test_degenerate_inputs():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  z = np.zeros(0)
  r = est.solve(H.HRecords(z, z.astype(int), z.astype(int), z.astype(int), np.zeros((0, 3)), z, z))
  assert not r.valid and r.reason and r.height == pytest.approx(0.9)
  rec = S.make_scene(np.random.default_rng(9), cfg, S.Truth(), seconds=150, n_obj=300)[0]
  zero = H.HRecords(rec.t, rec.pod, rec.cam, rec.track, rec.ray, np.zeros(len(rec)), rec.yaw)
  assert not est.solve(zero).valid
  bad = H.HRecords(rec.t.copy(), rec.pod, rec.cam, rec.track, rec.ray.copy(), rec.speed.copy(), rec.yaw)
  bad.t[::3] = np.nan
  bad.ray[1::5] = np.nan
  bad.speed[2::7] = np.inf
  r = est.solve(bad)
  assert np.isfinite(r.height)
  up = H.HRecords(rec.t, rec.pod, rec.cam, rec.track, rec.ray * np.array([1, 1, -1.0]), rec.speed, rec.yaw)
  assert not est.solve(up).valid
  assert not est.solve(H.HRecords(rec.t, np.full(len(rec), 3), rec.cam, rec.track, rec.ray, rec.speed, rec.yaw)).valid
  allmov = S.make_scene(np.random.default_rng(9), cfg, S.Truth(), seconds=300, n_obj=400, mover_frac=1.0)[0]
  r = est.solve(allmov)
  assert not r.valid or abs(r.height - 0.9) < 0.1                 # movers at random speeds: nothing to believe
  with pytest.raises(ValueError):
    H.HRecords(rec.t, rec.pod[:5], rec.cam, rec.track, rec.ray, rec.speed, rec.yaw)


def test_deterministic_and_order_independent():
  cfg = S.make_cfg()
  rec = S.make_scene(np.random.default_rng(12), cfg, S.Truth(h=0.8), seconds=200, n_obj=300)[0]
  a = H.HeightEstimator(cfg).solve(rec)
  b = H.HeightEstimator(cfg).solve(rec)
  perm = np.random.default_rng(0).permutation(len(rec))
  c = H.HeightEstimator(cfg).solve(rec.take(perm))
  assert np.array_equal(a.x, b.x) and np.array_equal(a.cov, b.cov)
  assert np.allclose(a.x, c.x, atol=1e-9)


# ---------------------------------------------------------------- framework hooks
def test_disagreement_compares_data_groups_only():
  assert H.check_disagreement({"H": 0.60}, {"H": 0.90}, 0.04) == ()          # a pod really at 0.60 m: one data group, nothing to disagree with
  assert H.check_disagreement({"H": 0.80, "lanes": 0.81}, {"H": 0.81, "lanes": 0.80}, 0.04) == ()
  assert H.check_disagreement({"H": 0.80, "lanes": 0.95}, {"H": 0.95, "lanes": 0.80}, 0.04) == ("H", "lanes")


def test_framework_accepts_extra_states():
  cfg = S.make_cfg(extra_states=(("cm", 0.0, 0.08), ("df", 0.0, 0.035)))
  res, _, _ = run(cfg, S.Truth(h=0.8), seed=13, seconds=300, n_obj=450)
  assert res.names[-2:] == ("cm", "df") and abs(res.x[-2]) < 1e-6 and abs(res.x[-1]) < 1e-6
  assert abs(res.height - 0.8) < 0.03


# ---------------------------------------------------------------- sigma honesty (Monte Carlo, truth drawn from the priors)
def test_sigma_is_honest_on_synthetic_monte_carlo():
  """true height below the estimate minus k sigma (sigma_total: speed-scale prior included): at most 20 % for k=1, 4 % for k=2, none for 4 (T2 bars)"""
  rng = np.random.default_rng(2026)
  cfg = S.make_cfg(lens_deg=0.3)
  L = np.linalg.cholesky(cfg.pod.lens_cov)
  n, cnt, cntp, valid = 0, {1: 0, 2: 0, 4: 0}, {1: 0, 2: 0, 4: 0}, 0
  for _ in range(100):
    h = float(np.clip(0.9 + 0.1 * rng.standard_normal(), 0.55, 1.3))
    truth = S.Truth(h=h, roll=cfg.pod.rpy_std[0] * rng.standard_normal(), pitch=cfg.pod.rpy_std[1] * rng.standard_normal(),
                    yaw=cfg.pod.rpy_std[2] * rng.standard_normal(), lam=tuple(L @ rng.standard_normal(7)), sv=cfg.speed_std * rng.standard_normal())
    rec = S.make_scene(rng, cfg, truth, seconds=240, n_obj=400)[0]
    res = H.HeightEstimator(cfg).solve(rec)
    if res.n_stretches == 0:
      continue
    n += 1
    valid += res.valid
    pub = H.published_sigma(res.sigma_stat, cfg.speed_std, honesty=1.0, load=0.0)
    for k in cnt:
      cnt[k] += h < res.height - k * res.sigma_total
      cntp[k] += h < res.height - k * pub
  print("sigma honesty: %d drives with an estimate (%d valid); truth below estimate - k sigma at k=1/2/4: %s (sigma_total), %s (formula)" % (n, valid, cnt, cntp))
  assert n >= 90
  assert cnt[1] <= 0.20 * n and cnt[2] <= 0.04 * n and cnt[4] == 0, (n, cnt)
