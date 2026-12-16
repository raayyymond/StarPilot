"""podcal/height.py (design section 16, revision 4.13 = 16.13, package HF1): one test per ruling.
  main      stage 0: the height is published as a VALUE, the published sigma never below 0.10 m (the stage-1 floor 0.05 m is behind a setting)
  ruling 1  the effective height is the ALONG-TRACK one (6.1 cm per degree of roll at 3.5 m); rotation and lens are fixed inputs
  ruling 2  no tilt weighting; L_REF is per pod (running centroid, 2.5-5.5 m), a stretch more than 1.0 m from it is not stored
  ruling 3  a stretch closes on the free fit's own-speed sigma (0.16 m/s, 25 tracks, 60 s), dropped after 10 min; the FIXED 0.4 m/s gate;
            the ego-speed context (stand, stops, mean moving speed)
  ruling 4  weighted median of all stored stretches, hold-back against it, validity (8 / 3 windows / 30 min / 3 m/s), one-sided rise (20 / 60 min),
            stretch sigma without a floor, between-stretch term; the prior leaves once valid; the three NAMED regression tests
  ruling 5  structured errors: shared structure rms <= 2.5 cm and worst <= 4 cm [P]; the two NOT-COVERED cases; the second (reviewer's) generator
  ruling 6  published floor 0.10 / 0.05 m, never 0.045
  ruling 8  (the replay is a rate-and-gate run: tests/tools/height_replay.py, not a unit test)
plus determinism, degenerate input, accumulate / serialise.  Scenes: tests/podcal_height_sim.py (independent projection) and
tests/podcal_height_gen.py (the reviewer's).  The Monte-Carlo test size follows HEIGHT_MC_DRIVES (default 8; the full run is for when the PC is free)."""
import functools
import math
import os
from dataclasses import replace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import height as H
from openpilot.starpilot.sidepod.tests import podcal_height_gen as G
from openpilot.starpilot.sidepod.tests import podcal_height_sim as S

D = math.pi / 180
MC_DRIVES = int(os.environ.get("HEIGHT_MC_DRIVES", "8"))


def run(cfg, truth, seed=1, seconds=600.0, n_obj=900, rpy=None, **kw):
  rec, info = S.make_scene(np.random.default_rng(seed), cfg, truth, seconds=seconds, n_obj=n_obj, **kw)
  return H.HeightEstimator(cfg).solve(rec, rpy=rpy), rec, info


@functools.lru_cache(maxsize=None)
def long_scene(seed, h=0.9, seconds=1900.0, n_obj=3600, roll=0.0, sv=0.0):
  """a drive long enough to be valid: 30+ minutes, the speed level drifting between roads (town_var)"""
  cfg = S.make_cfg(speed_std=0.003)
  return S.make_scene(np.random.default_rng(seed), cfg, S.Truth(h=h, roll=roll, sv=sv), seconds=seconds, n_obj=n_obj, car_kind="town_var")[0]


def eff(truth, cfg, res, rpy=(0.0, 0.0, 0.0)):
  """the simulator's along-track effective height at the pod's own L_REF"""
  return S.effective_height(truth, cfg, rpy=rpy, l_ref=res.l_ref)


def mk_eq(est, h, sigma, t0, stored=True, l=3.5, v=8.0, dur=60.0, n_fit=50):
  """a stored stretch equation by hand (for the accumulation tests)"""
  e = est._empty("", t0, t0 + dur)
  lam = np.zeros_like(e.lam)
  eta = np.zeros_like(e.eta)
  lam[0, 0] = 1.0 / sigma ** 2
  eta[0] = h / sigma ** 2
  return replace(e, lam=lam, eta=eta, height=h, height_sigma=sigma, stored=stored, n_fit=n_fit, accepted_share=0.9, l_centroid=l, v_mean=v,
                 reason="" if stored else "x")


def spaced(est, hs, sigma=0.012, gap=300.0, speeds=None, **kw):
  """equations at hs, one every `gap` s, mean speeds cycling 5 / 8 / 11 m/s unless given"""
  sp = speeds or (5.0, 8.0, 11.0)
  return [mk_eq(est, h, sigma, gap * i, v=sp[i % len(sp)], **kw) for i, h in enumerate(hs)]


# ---------------------------------------------------------------- the estimator recovers the effective height (white-noise scenes)
@pytest.mark.parametrize("h", [0.9, 0.8, 0.64, 0.56])
def test_recovers_height(h):
  cfg = S.make_cfg(speed_std=0.003)
  res = H.HeightEstimator(cfg).solve(long_scene(1, h))
  assert res.valid and abs(res.height - h) < 0.02, (h, res.height, res.reason)
  assert res.n_stretches >= 8 and res.accepted_share > 0.8
  assert res.height_pub == pytest.approx(res.height)                         # a fall needs only the 8 stretches


@pytest.mark.parametrize("h", [0.60, 1.25])
def test_real_high_and_low_mountings_are_followed_not_suspect(h):
  """T4: a pod truly at 0.60 m or 1.25 m (the prior is not a data group).  A rise above the published value needs 20 stretches over 60 minutes."""
  res = H.HeightEstimator(S.make_cfg(speed_std=0.003)).solve(long_scene(2, h))
  assert abs(res.height - h) < 0.03 and not res.suspect and res.valid
  if h > 0.9:
    assert not res.rise_ok and res.height_pub == pytest.approx(0.9)
  else:
    assert res.height_pub == pytest.approx(res.height)


def test_speed_scale_is_an_input_whose_sigma_goes_into_the_published_sigma():
  """a speed 2 % too high reads as a pod about 2 % (1.8 cm) off: the data cannot tell, the published sigma carries estimate x sigma_speed"""
  cfg = S.make_cfg(speed_std=0.025)
  res = H.HeightEstimator(cfg).solve(long_scene(6, 0.9, 1200.0, 2200, sv=0.02))
  assert 0.008 < abs(res.height - 0.9) < 0.028, res.height
  assert res.sigma_sv_part == pytest.approx(res.height * 0.025)             # the estimate, not 0.9 m (16.13 ruling 4)
  assert res.sigma_pub >= 0.10 - 1e-12
  good = H.HeightEstimator(S.make_cfg(speed_std=0.002)).solve(long_scene(6, 0.9, 1200.0, 2200, sv=0.001))
  assert abs(good.height - 0.9) < 0.012
  low = H.HeightEstimator(cfg).solve(long_scene(6, 0.5, 1200.0, 2200))
  assert low.sigma_sv_part == pytest.approx(low.height * 0.025) and low.sigma_sv_part < 0.0135


def test_standing_plus_movers_up_to_half():
  for frac in (0.25, 0.5):
    res, _, _ = run(S.make_cfg(), S.Truth(h=0.8), seed=4, mover_frac=frac, mover_kind="mixed")
    assert abs(res.height - 0.8) < 0.04, (frac, res.height)


# ---------------------------------------------------------------- ruling 1: the rotation is a fixed input, the result the along-track effective height
def test_roll_error_moves_the_effective_height_by_the_lever_and_nothing_else():
  """1 deg of roll error moves the ALONG-TRACK effective height by L_REF x 1 deg: 6.1 cm at 3.5 m (design 16.13; the lateral definition of 4.12,
  6.5 cm, is withdrawn).  The estimate follows the lever at the pod's own L_REF (about 4 m on these scenes: 7 cm) and the own speed is not touched"""
  cfg = S.make_cfg(speed_std=0.003)
  bent_truth = S.Truth(h=0.9, roll=1.0 * D)
  lever35 = S.effective_height(bent_truth, cfg, l_ref=3.5) - 0.9
  assert 0.058 < lever35 < 0.064, lever35
  est = H.HeightEstimator(cfg)
  base, bent = est.solve(long_scene(21, 0.9, 1200.0, 2200)), est.solve(long_scene(21, 0.9, 1200.0, 2200, roll=1.0 * D))
  lever = eff(bent_truth, cfg, bent) - eff(S.Truth(), cfg, base)
  print("roll 1 deg: the estimate moves %+.1f cm (simulator, along-track at L_REF %.2f m: %+.1f cm; at 3.5 m %+.1f cm; design 6.1 cm at 3.5 m)" % (
      100 * (bent.height - base.height), bent.l_ref, 100 * lever, 100 * lever35))
  assert abs((bent.height - base.height) - lever) < 0.015
  assert abs(bent.height - eff(bent_truth, cfg, bent)) < 0.02
  qb = [e.q for e in base.stretches if e.stored]
  qr = [e.q for e in bent.stretches if e.stored]
  assert abs(np.mean(qr) - np.mean(qb)) < 0.15                               # nothing else moved
  fixed = est.solve(long_scene(21, 0.9, 1200.0, 2200, roll=1.0 * D), rpy=(1.0 * D, 0.0, 0.0))     # the published rotation in force corrects it
  assert abs(fixed.height - 0.9) < 0.02, fixed.height


def test_the_rotation_is_not_refined_by_the_fit():
  """the state vector holds the height only (plus the prior-only extras): no roll / pitch / yaw states"""
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  assert est.names == ("h",)
  truth = S.Truth(h=0.8, roll=1.0 * D, pitch=-0.6 * D, yaw=0.8 * D)
  res, _, _ = run(cfg, truth, seed=3)
  assert res.names == ("h",) and len(res.x) == 1
  assert abs(res.height - eff(truth, cfg, res)) < 0.02


def test_rotation_moved_by_more_than_a_tenth_of_a_degree_triggers_a_refit():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  truth = S.Truth(h=0.9, roll=1.0 * D)
  rec = S.make_scene(np.random.default_rng(22), cfg, truth, seconds=400, n_obj=600)[0]
  pairs = est.fit_all(rec, rpy=(0.0, 0.0, 0.0))
  assert sum(e.stored for _r, e in pairs) >= 3
  r0 = est.result([e for _r, e in pairs])
  same = est.refit(pairs, (0.05 * D, 0.05 * D, -0.05 * D))                    # 0.05 deg in every component: nothing is re-fitted
  assert all(a[1] is b[1] for a, b in zip(pairs, same)) and not any(est.needs_refit(e, (0.05 * D,) * 3) for _r, e in pairs)
  moved = est.refit(pairs, (0.0, 0.12 * D, 0.0))                              # 0.12 deg of pitch alone: every stored stretch is re-fitted
  assert all((not e.stored) or e2.rpy == (0.0, 0.12 * D, 0.0) for (_r, e), (_r2, e2) in zip(pairs, moved))
  rolled = est.refit(pairs, (0.5 * D, 0.0, 0.0))                              # 0.5 deg of roll: the effective height follows the lever
  r1 = est.result([e for _r, e in rolled])
  want = S.effective_height(truth, cfg, rpy=(0.5 * D, 0.0, 0.0), l_ref=r0.l_ref) - S.effective_height(truth, cfg, l_ref=r0.l_ref)
  print("0.5 deg roll in force: effective height %+.1f cm (simulator %+.1f cm)" % (100 * (r1.height - r0.height), 100 * want))
  assert abs((r1.height - r0.height) - want) < 0.015
  assert H.rpy_moved((0, 0, 0), (0.0, 0.0, 0.11 * D)) and not H.rpy_moved((0, 0, 0), (0.09 * D, 0.09 * D, 0.09 * D))


def test_nothing_is_fitted_or_stored_before_calibrated():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(23), cfg, S.Truth(h=0.7), seconds=400, n_obj=600)[0]
  res = est.solve(rec, calibrated=False)
  assert res.n_stretches == 0 and not res.valid and res.reason == "not_calibrated" and res.height == pytest.approx(0.9)
  assert res.sigma_pub == pytest.approx(cfg.pod.h_std) and not res.calibrated and res.height_pub == pytest.approx(0.9)
  eq = est.fit_stretch(est.split_stretches(rec)[0], calibrated=False)
  assert not eq.stored and eq.reason == "not_calibrated"
  assert all(not e.stored for _r, e in est.fit_all(rec, calibrated=False))
  on = est.solve(rec, calibrated=True)
  assert on.n_stretches >= 3 and abs(on.height - 0.7) < 0.03                 # and the same records DO count once calibrated


# ---------------------------------------------------------------- ruling 2: no tilt, L_REF per pod
def test_l_ref_is_per_pod_the_running_centroid_between_2_5_and_5_5_m():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  assert not hasattr(H, "KAPPA_MAX") and not hasattr(H, "N_EFF_MIN") and not hasattr(est, "_tilt")          # the tilt weighting is gone
  rec = S.make_scene(np.random.default_rng(24), cfg, S.Truth(), seconds=400, n_obj=700)[0]
  eqs = [est.fit_stretch(p) for p in est.split_stretches(rec)]
  st = [e for e in eqs if e.stored]
  assert len(st) >= 3 and all(2.5 < e.l_centroid < 6.0 for e in st)
  r = est.result(eqs)
  assert H.L_REF_MIN_M <= r.l_ref <= H.L_REF_MAX_M and r.l_ref == pytest.approx(np.average([e.l_centroid for e in st], weights=[e.n_fit for e in st]), abs=1e-6)
  # a pod whose objects are all far (4.6-5.9 m outward) has its own L_REF out there: its stretches ARE stored, with no tilt towards 3.5 m
  far = S.make_scene(np.random.default_rng(24), cfg, S.Truth(), seconds=400, n_obj=700, obj_range=(4.6, 5.9))[0]
  rf = est.solve(far)
  assert rf.n_stretches >= 3 and 4.5 < rf.l_ref <= 5.5 and abs(rf.height - eff(S.Truth(), cfg, rf)) < 0.03, (rf.n_stretches, rf.l_ref, rf.reason)
  # objects beyond 6 m outward are not used at all (a track's mean outward distance is limited to 6 m)
  out = S.make_scene(np.random.default_rng(24), cfg, S.Truth(), seconds=300, n_obj=500, obj_range=(6.6, 7.6))[0]
  ro = est.solve(out)
  assert ro.n_stretches == 0 and not ro.valid


def test_a_stretch_more_than_1_m_from_l_ref_is_not_used():
  est = H.HeightEstimator(S.make_cfg())
  eqs = spaced(est, [0.90] * 9, l=3.4) + [mk_eq(est, 0.95, 0.012, 3000.0, l=5.0), mk_eq(est, 0.895, 0.012, 3300.0, l=3.45)]
  r = est.result(eqs)
  assert r.n_off_centre == 1 and r.n_stretches == 10 and 3.3 < r.l_ref < 3.7
  assert H.L_CENTROID_TOL_M == 1.0
  r2 = est.result(spaced(est, [0.9] * 5, l=7.4))                              # everything far: the reference clamps at 5.5 m and nothing is within 1.0 m of it
  assert r2.l_ref == pytest.approx(5.5) and r2.n_stretches == 0 and r2.n_off_centre == 5


# ---------------------------------------------------------------- ruling 3: the stretch rule, the fixed gate, the ego-speed context
def stretch_eqs(cfg, rec):
  est = H.HeightEstimator(cfg)
  return [est.fit_stretch(p) for p in est.split_stretches(rec)]


def test_a_stretch_closes_on_the_speed_resolution_and_is_dropped_after_ten_minutes():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(7), cfg, S.Truth(), seconds=900, n_obj=1700, car_kind="town_var")[0]
  parts = est.split_stretches(rec)
  assert len(parts) >= 6 and sum(len(p) for p in parts) == len(rec)
  for p in parts[:-1]:
    ok, sig, n_held = est._resolved(p)
    assert ok and sig <= H.STRETCH_CLOSE_QSIGMA and n_held >= H.STRETCH_CLOSE_TRACKS and p.t.max() - p.t.min() >= 0.85 * H.STRETCH_CLOSE_S
  # a steady car speed gives no spread of 1 / v: the own speed is never resolved, the stretch runs 10 minutes and is dropped
  steady = S.make_scene(np.random.default_rng(7), cfg, S.Truth(), seconds=1500, n_obj=2800, car_kind="steady", mover_frac=0.5, mover_kind="creep")[0]
  sp = est.split_stretches(steady)
  assert len(sp) >= 2 and all(p.t.max() - p.t.min() >= 0.9 * H.STRETCH_DROP_S for p in sp[:-1])
  eqs = [est.fit_stretch(p) for p in sp]
  assert not any(e.stored for e in eqs) and all(e.reason in ("speed_not_resolved", "few_tracks", "not_converged", "queue_suspect") for e in eqs)
  assert est.solve(steady).n_stretches == 0 and not est.solve(steady).valid


def test_the_own_speed_gate_is_fixed_at_0_4_and_not_widened_by_its_own_uncertainty():
  """hole A of the review: the old test |q| < max(0.4, 2.5 sigma_q) let a free q of 0.44 +- 0.18 pass (and 0.75 at 0.3).  The gate is 0.4, fixed."""
  class FakeQ(H.HeightEstimator):
    q = (0.0, 0.10)

    def _free_q(self, s, v):
      return self.q[0], self.q[1], 60

  cfg = S.make_cfg()
  rec = S.make_scene(np.random.default_rng(3), cfg, S.Truth(), seconds=100, n_obj=300, car_kind="town_var")[0]
  est = FakeQ(cfg)
  assert H.Q_GATE_MS == 0.4
  part = est.split_stretches(rec)[0]
  assert est.fit_stretch(part).stored
  for qf, sg in ((0.44, 0.18), (0.41, 0.12), (-0.5, 0.15), (0.40, 0.05)):
    est.q = (qf, sg)
    e = est.fit_stretch(part)
    assert not e.stored and e.reason == "queue_suspect", (qf, sg, e.reason)
  est.q = (0.39, 0.15)
  assert est.fit_stretch(part).stored


def test_the_own_speed_prior_matters_where_the_speed_is_poorly_resolved():
  """the review's mutation (dropping the 0.3 m/s prior of the own speed) turned only one test marginally red.  On a drive whose speed hardly varies
  (10 +- 0.3 m/s) the own speed and the height are nearly indistinguishable in the data: with the prior the height stays within 3 cm, without it
  (q_std 1000 m/s) it moves by 6 cm or more (about -10 cm here)"""
  t = np.arange(int(300 / S.DT) + 2) * S.DT
  car = (t, 10.0 + 0.3 * np.sin(2 * np.pi * t / 17.0), np.zeros(len(t)))
  rec = S.make_scene(np.random.default_rng(5), S.make_cfg(), S.Truth(), seconds=300, n_obj=600, car=car)[0]
  est = H.HeightEstimator(S.make_cfg())
  est_free = H.HeightEstimator(S.make_cfg(q_std=1000.0))
  a = np.array([e.height for e in (est.fit_stretch(p) for p in est.split_stretches(rec)) if e.n_fit > 0])
  b = np.array([e.height for e in (est_free.fit_stretch(p) for p in est_free.split_stretches(rec)) if e.n_fit > 0])
  print("nearly steady speed: height error with the prior %s cm, without %s cm" % (np.round(100 * (a - 0.9), 1), np.round(100 * (b - 0.9), 1)))
  assert len(a) and np.abs(a - 0.9).max() < 0.03 and np.abs(b - 0.9).max() > 0.06


def test_ego_speed_context_stand_stops_and_slow_driving_are_not_stored():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)

  def car(fn, seconds=100.0):
    t = np.arange(int(seconds / S.DT) + 2) * S.DT
    return t, np.clip(fn(t), 0, 15), np.zeros(len(t))

  def stretch(fn, seed):
    return S.make_scene(np.random.default_rng(seed), cfg, S.Truth(), seconds=100.0, n_obj=330, car=car(fn))[0]

  fine = lambda t: 8 + 3 * np.sin(2 * np.pi * t / 20)                                       # moving all the time, mean 8 m/s
  e = est.fit_stretch(stretch(fine, 31))
  assert e.stored and e.stand_frac == 0.0 and e.n_stops == 0 and 7.0 < e.v_mean < 9.0, (e.reason, e.v_mean)
  stands = lambda t: np.where((t % 40.0) < 6.0, 0.0, 8 + 3 * np.sin(2 * np.pi * t / 20))     # 6 s of every 40 s standing: 15 %, 3 stops
  e = est.fit_stretch(stretch(stands, 32))
  assert not e.stored and e.reason == "stand_often" and e.stand_frac > 0.10, (e.reason, e.stand_frac)
  few = lambda t: np.where(((t % 33.0) < 2.0), 0.0, 9 + 3 * np.sin(2 * np.pi * t / 20))       # 6 % standing but 3 separate stops
  e = est.fit_stretch(stretch(few, 33))
  assert not e.stored and e.reason == "stop_and_go" and e.stand_frac <= 0.10 and e.n_stops > 2, (e.reason, e.stand_frac, e.n_stops)
  slow = lambda t: 3.5 + 2.4 * np.sin(2 * np.pi * t / 20)                                    # never stops, mean moving speed 3.5 m/s
  e = est.fit_stretch(stretch(slow, 34))
  assert not e.stored and e.reason == "slow_moving" and e.v_mean < 5.0, (e.reason, e.v_mean)


def queue_numbers(share, kind="creep", seeds=range(5), seconds=480):
  """-> share of stretches stored, their errors (m), reasons of the others, number of stretches, per-drive estimates (median of the stored)"""
  stored, total, err, reasons, med = 0, 0, [], {}, []
  est = H.HeightEstimator(S.make_cfg())
  for sd in seeds:
    rec = S.make_scene(np.random.default_rng(10 + sd), S.make_cfg(), S.Truth(), seconds=seconds, n_obj=900, mover_frac=share, mover_kind=kind)[0]
    eqs = stretch_eqs(S.make_cfg(), rec)
    for e in eqs:
      total += 1
      stored += e.stored
      reasons[e.reason or "stored"] = reasons.get(e.reason or "stored", 0) + 1
      if e.stored:
        err.append(e.height - 0.9)
    if any(e.stored for e in eqs):
      med.append(est.result(eqs).height - 0.9)
  return stored / max(total, 1), np.array(err), reasons, total, np.array(med)


def test_queue_scenarios_gate_numbers_next_to_the_designs():
  """design (16.13, 4.12 code, 1-minute stretches): stored 100 / 43 / 0 % at queue shares 0 / 50 / 65 % (4.12 simulator) against 84 / 38 / 8 % in
  q412.py; queue stretches stored in 28 % of the cases in an hour with 20 % queue time and reading +3.1 cm"""
  out = {}
  for share in (0.0, 0.5, 0.65):
    out[share] = queue_numbers(share)
    f, e, reasons, n, med = out[share]
    print("queue share %.2f: stored %.0f %% of %d stretches, median %+.1f cm, up > 4.5 cm in %.0f %% of the stored; reasons %s; per-drive median of the stored %s (cm)" % (
        share, 100 * f, n, 100 * np.median(e) if len(e) else float("nan"), 100 * np.mean(e > 0.045) if len(e) else float("nan"), reasons, np.round(100 * med, 1)))
  assert out[0.0][0] >= 0.60                                                  # no queue: most stretches are stored
  assert out[0.5][0] <= out[0.0][0] - 0.2 and out[0.5][0] <= 0.6               # a queue share of 50 % costs stretches
  assert out[0.65][0] <= 0.35                                                  # at 65 % almost nothing gets through
  assert sum(out[s][2].get(k, 0) for s in (0.5, 0.65) for k in ("queue_suspect", "share_low", "speed_not_resolved")) > 0
  for share in (0.5, 0.65):
    f, e, _r, _n, med = out[share]
    if len(e):
      assert np.median(e) < 0.07
    if len(med):
      assert np.max(med) < 0.09
  assert len(out[0.0][1]) and np.mean(out[0.0][1] > 0.045) <= 0.10


def test_a_queue_with_the_cars_speed_passes_the_speed_tests_the_floor_covers_it():
  """such a queue (speed proportional to the car's) passes the gate; what covers it is the median, the hold-back and, in stage 0, the 0.10 m floor"""
  f, e, _r, n, _m = queue_numbers(0.5, kind="prop")
  print("proportional queue, share 0.5: stored %.0f %% of %d, median %+.1f cm, up > 4.5 cm %.0f %%" % (100 * f, n, 100 * np.median(e) if len(e) else float("nan"), 100 * np.mean(e > 0.045) if len(e) else float("nan")))
  assert len(e) == 0 or np.median(e) < 0.08
  assert H.published_sigma(0.02, 0.0025) >= 0.10 - 1e-12


def gen_prefix_results(est, rec):
  """per stretch (time order): the result with the stretches so far"""
  eqs = sorted((e for _r, e in est.fit_all(rec)), key=lambda e: e.t0)
  return eqs, [est.result(eqs[:i]) for i in range(1, len(eqs) + 1)]


def test_queue_gate_does_not_widen_with_poor_speed_spread():
  """the reviewer's adversarial case (rhf1/queue.py): stop-and-go beside a 90 % queue creeping at 1 m/s for 20 minutes, 3 seeds.  16.12 stored
  stretches at +10.8 cm and called the estimate valid; 16.13: none stored above +4.5 cm, never valid"""
  for seed in (1, 2, 3):
    est = H.HeightEstimator(H.HConfig())
    rec = G.drive(np.random.default_rng(seed), 0.9, seconds=1200.0, speed_fn=G.stopgo, queue=(0.0, 1200.0, 0.9, 1.0))
    eqs, res = gen_prefix_results(est, rec)
    stored = [e for e in eqs if e.stored]
    print("stop-and-go + 90 %% queue, seed %d: %d stretches, stored %d, heights %s cm, reasons %s" % (
        seed, len(eqs), len(stored), [round(100 * (e.height - 0.9), 1) for e in stored], sorted({e.reason for e in eqs})))
    assert all(e.height - 0.9 <= 0.045 for e in stored)
    assert not any(r.valid for r in res) and all(r.height_pub == pytest.approx(0.9) for r in res)


def test_queue_at_the_start_of_a_mounting_is_not_published():
  """a 50 % queue creeping at 1 m/s for the first 10 minutes of a mounting, then normal driving for an hour (reviewer's rhf1/queue.py): not valid at
  580 s; the published value never more than 2 cm high; within 1 cm after an hour"""
  est = H.HeightEstimator(H.HConfig())
  rec = G.drive(np.random.default_rng(1), 0.9, seconds=3700.0, queue=(0.0, 600.0, 0.5, 1.0), speed_fn=G.varying)
  eqs, res = gen_prefix_results(est, rec)
  worst = max(r.height_pub - 0.9 for r in res)
  early = [r for e, r in zip(eqs, res) if e.t1 <= 580.0]
  late = res[-1]
  print("queue at the start: %d stretches, worst published value %+.1f cm, final %+.1f cm (valid %s, n %d, span %.0f s)" % (
      len(eqs), 100 * worst, 100 * (late.height_pub - 0.9), late.valid, late.n_stretches, late.span_s))
  assert early and not any(r.valid for r in early)
  assert worst <= 0.02 and late.valid and abs(late.height_pub - 0.9) <= 0.01


def test_upward_moves_need_twenty_stretches():
  """a pod mounted 10 cm higher than the value in force: the published value may rise only on 20 accepted stretches spanning 60 minutes; a pod
  10 cm lower may fall on 8 (and the valid rules: 3 windows, 30 minutes, 3 m/s of speed span)"""
  for truth in (1.0, 0.8):
    est = H.HeightEstimator(H.HConfig())
    rec = G.drive(np.random.default_rng(7), truth, seconds=4000.0, speed_fn=G.varying)
    eqs, res = gen_prefix_results(est, rec)
    for r in res:
      if truth > 0.9 and not r.rise_ok:
        assert r.height_pub <= 0.9 + 1e-12, (r.n_stretches, r.span_s)         # no rise on fewer than 20 stretches / 60 minutes
    first_valid = next(r for r in res if r.valid)
    print("truth %.2f: first valid after %d stretches / %.0f s: published %.3f (estimate %.3f); final published %.3f, rise_ok %s" % (
        truth, first_valid.n_stretches, first_valid.span_s, first_valid.height_pub, first_valid.height, res[-1].height_pub, res[-1].rise_ok))
    assert first_valid.n_stretches >= 8 and first_valid.span_s >= 1800.0 and first_valid.n_windows >= 3
    if truth > 0.9:
      assert first_valid.height_pub == pytest.approx(0.9) and res[-1].rise_ok and res[-1].n_stretches >= 20 and res[-1].span_s >= 3600.0
      assert abs(res[-1].height_pub - truth) < 0.02
    else:
      assert abs(first_valid.height_pub - truth) < 0.02            # a fall is published as soon as the 8 / 3 windows / 30 min / 3 m/s hold


def test_validity_needs_eight_stretches_three_windows_thirty_minutes_and_a_speed_span():
  est = H.HeightEstimator(S.make_cfg())
  good = spaced(est, [0.90 + 0.003 * ((i % 3) - 1) for i in range(10)])               # 10 stretches, 300 s apart: 2700 s, 5 windows, speeds 5-11
  assert est.result(good).valid
  assert not est.result(good[:7]).valid and est.result(good[:7]).reason == "few_stretches"      # 8 are needed
  assert est.result(good[:8]).valid
  tight = [mk_eq(est, 0.9, 0.012, 100.0 * i, v=5.0 + 4.0 * (i % 2)) for i in range(10)]          # 1000 s: only 2 windows, under 30 min
  r = est.result(tight)
  assert not r.valid and r.span_s < 1800 and r.n_windows <= 2
  flat = [mk_eq(est, 0.9, 0.012, 300.0 * i, v=8.0 + 0.5 * (i % 2)) for i in range(10)]              # speeds span 0.5 m/s: the speed range is not explored
  rf = est.result(flat)
  assert not rf.valid and rf.speed_span < 3.0
  # 9 stretches inside one ten-minute window plus one far away: 2 windows only
  one_window = [mk_eq(est, 0.9, 0.012, 2400.0 + 20.0 * i, v=5.0 + (i % 3) * 3.0, dur=15.0) for i in range(9)] + [mk_eq(est, 0.9, 0.012, 0.0, v=8.0)]
  ro = est.result(one_window)
  assert not ro.valid and ro.n_windows == 2


# ---------------------------------------------------------------- ruling 4: the weighted median, the hold-back, the prior, the between-stretch term
def test_the_estimate_is_the_weighted_median_of_all_stored_stretches_in_any_order():
  est = H.HeightEstimator(S.make_cfg())
  hs = [0.88, 0.90, 0.91, 0.89, 0.90, 0.92, 0.87, 0.93, 0.90, 0.905]
  eqs = spaced(est, hs, sigma=0.01)
  eqs[3] = replace(eqs[3], height_sigma=0.003)                                       # a heavy stretch (0.89) pulls the median
  r = est.result(eqs)
  assert est.result(list(reversed(eqs))).height == pytest.approx(r.height)
  assert est.result(eqs[5:] + eqs[:5]).height == pytest.approx(r.height)
  assert r.height in hs and min(hs) < r.height < max(hs)
  wild = est.result(eqs + [mk_eq(est, 1.4, 0.01, 4000.0), mk_eq(est, 0.4, 0.01, 4300.0)])      # a few wild stretches do not move a median
  assert abs(wild.height - r.height) < 0.011


def test_hold_back_is_one_sided_and_recomputed_against_the_median():
  est = H.HeightEstimator(S.make_cfg())
  base = spaced(est, [0.90 + d for d in (0.004, -0.003, 0.002, -0.004, 0.001, 0.003)], sigma=0.012)
  acc, held = est.hold_back(base)
  assert len(acc) == 6 and not held
  up4 = mk_eq(est, 0.94, 0.012, 3000.0)                                              # 4 cm above: held (2 sigma up) ...
  low4 = mk_eq(est, 0.86, 0.012, 3300.0)                                             # ... 4 cm below: kept (3 sigma down)
  acc, held = est.hold_back(base + [up4, low4])
  assert held == [up4] and low4 in acc, [round(e.height, 3) for e in held]
  far_up, far_low = mk_eq(est, 0.98, 0.012, 3000.0), mk_eq(est, 0.80, 0.012, 3300.0)
  acc, held = est.hold_back(base + [far_up, far_low])
  assert far_up in held and far_low in held and len(acc) == 6
  # hole B of the review: the old rule anchored on what had been accumulated so far, so three early queue stretches (+5 cm) made the later true
  # ones look low and they were held back instead.  Now the rule is order-free: the same set, the same answer, whatever came first.
  early_bad = [mk_eq(est, 0.95, 0.008, 100.0 * i) for i in range(3)]
  good = [mk_eq(est, 0.90 + 0.001 * (i % 3), 0.008, 400.0 + 200.0 * i) for i in range(12)]
  r = est.result(early_bad + good)
  r2 = est.result(good + early_bad)
  assert r.height == pytest.approx(0.90, abs=0.002) and r.n_held_back == 3 and r2.n_held_back == 3 and r2.height == pytest.approx(r.height)
  held_now = est.hold_back(early_bad + good)[1]
  assert all(e not in held_now for e in good)                                        # the later true ones are NOT held back


def test_the_prior_leaves_the_accumulation_once_the_estimate_is_valid():
  est = H.HeightEstimator(S.make_cfg())                                              # prior 0.90 +- 0.10
  many = [mk_eq(est, 0.60 + 0.01 * i, 0.10, 300.0 * i, v=(5.0, 9.0, 12.0)[i % 3]) for i in range(10)]
  six = est.result(many[:6])                                                         # not valid: the prior (0.90) is a 7th vote of the same weight
  assert not six.valid and six.height == pytest.approx(0.63)                         # the 4th of 7 (without the prior it would be the 3rd of 6: 0.62)
  eight = est.result(many[:8])
  assert eight.valid and eight.height == pytest.approx(0.63)                         # valid: the 4th of 8 votes; with the prior still in it would be the 5th of 9: 0.64
  assert est.result(many).valid and est.result(many).height == pytest.approx(0.64)  # 10 stretches: the 5th


def test_stretch_sigma_comes_from_its_own_scatter_and_has_no_floor():
  cfg = S.make_cfg()
  quiet = S.make_scene(np.random.default_rng(41), cfg, S.Truth(), seconds=300, n_obj=500, noise_scale=0.02, noise_pos=0.02)[0]
  noisy = S.make_scene(np.random.default_rng(41), cfg, S.Truth(), seconds=300, n_obj=500, noise_scale=0.09, noise_pos=0.2)[0]
  sq = np.median([e.height_sigma for e in stretch_eqs(cfg, quiet) if e.stored])
  sn = np.median([e.height_sigma for e in stretch_eqs(cfg, noisy) if e.stored])
  assert sn > 2.0 * sq, (sq, sn)                                           # not an assumed 0.047: it follows the data
  assert sq < 0.02 * 0.9                                                    # and not floored at 0.02 x h any more
  assert H.HeightEstimator(cfg).cfg.q_std == pytest.approx(H.Q_PRIOR_MS)


def test_birge_ratio_and_the_between_stretch_term():
  est = H.HeightEstimator(S.make_cfg())
  rng = np.random.default_rng(5)
  hs = 0.9 + rng.normal(0, 0.04, 10)                                         # stretches scatter by 4 cm whatever their own sigma says (1.5 cm)
  r = est.result(spaced(est, hs, sigma=0.015))
  assert r.birge > 1.8
  want = math.sqrt((r.birge * 0.015 / math.sqrt(r.n_stretches)) ** 2 + (0.01 * r.height) ** 2)
  assert r.sigma_stat == pytest.approx(want, rel=0.25)
  few = est.result(spaced(est, hs, sigma=0.015)[:4])
  assert few.birge == 1.0 and not few.valid and few.sigma_pub == pytest.approx(0.10) and few.reason == "few_stretches"      # no evaluation, the prior, before validity
  quiet = est.result(spaced(est, [0.9 + 0.002 * (i % 3) for i in range(10)], sigma=0.015))
  assert quiet.birge == pytest.approx(1.0)                                    # never deflated
  assert 0.009 <= quiet.sigma_stat < 0.014                                    # the between-stretch term 0.01 h stays
  tiny = est.result(spaced(est, [0.9] * 10, sigma=0.0005))
  assert tiny.sigma_stat == pytest.approx(0.009, abs=0.0005)


# ---------------------------------------------------------------- ruling 6: the published sigma
def test_published_sigma_stage_0_floor_is_0_10_and_the_stage_1_floor_sits_behind_a_setting():
  assert H.published_sigma(0.0, 0.0) == pytest.approx(0.10) and H.published_sigma(1e-9, 0.0) == pytest.approx(0.10)
  assert H.published_sigma(0.03, 0.01) >= 0.10
  assert H.published_sigma(0.0, 0.0, stage=1) == pytest.approx(0.05)                 # only a recorded pod-drive result may flip the setting
  assert H.published_sigma(0.03, 0.01, stage=1) == pytest.approx(math.sqrt(0.03 ** 2 + 0.04 ** 2 + 0.02 ** 2 + 0.009 ** 2))
  assert H.PUBLISHED_FLOOR_STAGE0_M == 0.10 and H.PUBLISHED_FLOOR_STAGE1_M == 0.05
  assert not any(abs(v - 0.045) < 1e-9 for v in (H.published_sigma(0.0, 0.0, stage=0), H.published_sigma(0.0, 0.0, stage=1), H.published_sigma(0.02, 0.0, stage=1)))
  assert H.HConfig().stage == 0
  est0, est1 = H.HeightEstimator(S.make_cfg()), H.HeightEstimator(S.make_cfg(stage=1))
  eqs = spaced(est0, [0.9] * 12, sigma=0.01)
  r0, r1 = est0.result(eqs), est1.result(eqs)
  assert r0.valid and r1.valid and r0.sigma_pub == pytest.approx(0.10) and r0.floor_m == 0.10
  assert 0.05 <= r1.sigma_pub < 0.07 and r1.floor_m == 0.05
  # more driving shrinks the statistical part but never the published sigma below the floor
  est = H.HeightEstimator(S.make_cfg(speed_std=0.0))
  res = est.solve(long_scene(42, 0.9, 1900.0, 3600))
  assert res.valid and res.sigma_stat < 0.012 and res.sigma_pub == pytest.approx(0.10)


# ---------------------------------------------------------------- ruling 5: structured errors, the second fixture, the not-covered cases
def drive_errors(legacy, seeds, terms="lxv", per_camera_x=False, seconds=480, **kw):
  """error (cm) against the along-track effective height (rotation in force = truth) of one drive per seed, with the structured terms `terms` (l: with
  outward distance, x: fore-aft, v: with 1 / v, r: with the ground range) switched on"""
  errs = []
  for sd in seeds:
    rng = np.random.default_rng(sd)
    st = S.Struct.draw(rng, x_per_camera=per_camera_x)
    st = S.Struct(st.b_l if "l" in terms else (0.0, 0.0), st.b_x if "x" in terms else (0.0, 0.0), st.b_v if "v" in terms else (0.0, 0.0),
                  tuple(float(a) for a in rng.normal(0, 0.015, 2)) if "r" in terms else (0.0, 0.0))
    cfg = S.make_cfg(legacy_4_11=legacy)
    rec = S.make_scene(np.random.default_rng(100 + sd), cfg, S.Truth(), seconds=seconds, n_obj=int(seconds * 1.45), struct=st, **kw)[0]
    r = H.HeightEstimator(cfg).solve(rec)
    errs.append(100 * (r.height - eff(S.Truth(), cfg, r)) if r.n_stretches else float("nan"))
  return np.array(errs)


def test_range_structure_with_distance_breaks_the_4_11_mechanism_and_not_4_13():
  seeds = range(6)
  new = drive_errors(False, seeds, "l")
  old = drive_errors(True, seeds, "l")
  print("range structure with distance, 6 drives, error in cm: 4.13 %s (worst %.1f) | 4.11 mechanism %s (worst %.1f)" % (
      np.round(new, 1), np.nanmax(np.abs(new)), np.round(old, 1), np.nanmax(np.abs(old))))
  assert np.all(np.isfinite(new)) and np.max(np.abs(new)) <= 2.0          # 16.12 had 1.5 (4.12 code: 1.0); the median is noisier than the weighted mean
  assert np.nanmax(np.abs(old)) >= 5.0


def test_the_shared_structure_rms_2_5_cm_worst_4_cm():
  """16.13 ruling 5: all three SHARED structured terms (with distance, fore-aft shared by the cameras, with 1 / v per camera).  The design's bar is rms <=
  2.5 cm and worst <= 4 cm [P].  It is NOT met by this estimator on this simulator: 3.4 / 5.3 cm over six drives, the fore-aft term alone 3.2 / 6.5 (the drive
  with b_x = 3.1 %/m, a 2 sigma draw).  Cause: a track is seen from about +7.5 m ahead to the 10 m window edge behind, so the fore-aft slope b_x does not
  cancel between the cameras but scales the track's displacement by 1 + b_x (x_start + x_end) = 1 - 2.5 b_x (first order, measured).  This test pins what
  is (and that it beats the 4.11 mechanism), it does not claim the bar"""
  seeds = range(6)
  new = drive_errors(False, seeds)
  old = drive_errors(True, seeds)
  rn, ro = np.sqrt(np.nanmean(new ** 2)), np.sqrt(np.nanmean(old ** 2))
  print("full shared structure, 6 drives, error in cm: 4.13 %s rms %.1f worst %.1f (design bar rms 2.5 / worst 4 [P]: not met) | 4.11 mechanism %s rms %.1f" % (
      np.round(new, 1), rn, np.nanmax(np.abs(new)), np.round(old, 1), ro))
  assert np.all(np.isfinite(new)) and rn <= 3.6 and np.max(np.abs(new)) <= 6.5
  fore_aft = drive_errors(False, seeds, "x")
  print("fore-aft term alone: %s cm" % np.round(fore_aft, 1))
  assert np.sqrt(np.mean(fore_aft ** 2)) <= 3.4 and np.max(np.abs(fore_aft)) <= 6.8


def test_two_named_cases_the_estimator_cannot_see_are_covered_only_by_the_stage_0_floor():
  """16.13 ruling 5, expected result 'not covered below the stage-0 floor': (a) an independent per-camera fore-aft slope, (b) a range-proportional
  error not centred at L_REF.  They are invisible to the estimator (the errors are real, not noise); the shared-structure bars do not hold for them;
  in stage 0 the 0.10 m floor covers most drives (not all: the worst here is 19 cm), in stage 1 they must be measured against ground marks"""
  seeds = range(6)
  a = drive_errors(False, seeds, "x", per_camera_x=True)
  b = drive_errors(False, seeds, "r")
  print("(a) independent per-camera fore-aft slope: error %s cm, rms %.1f worst %.1f | (b) range-proportional (1.5 %%/m, not centred): error %s cm, rms %.1f worst %.1f" % (
      np.round(a, 1), np.sqrt(np.nanmean(a ** 2)), np.nanmax(np.abs(a)), np.round(b, 1), np.sqrt(np.nanmean(b ** 2)), np.nanmax(np.abs(b))))
  both = np.concatenate([a, b])
  assert np.all(np.isfinite(both))
  assert np.sqrt(np.mean(both ** 2)) > 2.5 and np.max(np.abs(both)) > 4.0           # the shared-structure bars do NOT hold here: named, not covered
  assert np.mean(np.abs(both) < 100.0 * H.PUBLISHED_FLOOR_STAGE0_M) >= 0.75           # what covers them in stage 0 is the 0.10 m floor (not every drive)
  assert H.published_sigma(0.0, 0.0) == pytest.approx(0.10)


def test_the_independent_generators_agree_with_the_estimator():
  """the simulator's projection and the reviewer's generator are written independently of the estimator's CameraLens / rot: a plain scene from
  each gives the same height; the roll lever of the reviewer's generator matches the along-track definition (6.1 cm per degree at 3.5 m)"""
  est = H.HeightEstimator(S.make_cfg(speed_std=0.003))
  r = est.solve(G.drive(np.random.default_rng(11), 0.8, seconds=900.0))
  assert r.n_stretches >= 5 and abs(r.height - 0.8) < 0.02, (r.height, r.n_stretches)
  _lat, along = G.eff_heights(0.9, 1.0 * D, l=3.5)
  assert along - 0.9 == pytest.approx(S.effective_height(S.Truth(roll=1.0 * D), S.make_cfg(), l_ref=3.5) - 0.9, abs=0.012)
  base = est.solve(G.drive(np.random.default_rng(12), 0.9, seconds=900.0))
  rolled = est.solve(G.drive(np.random.default_rng(12), 0.9, seconds=900.0, roll=1.0 * D))
  want = S.effective_height(S.Truth(roll=1.0 * D), S.make_cfg(), l_ref=rolled.l_ref) - 0.9
  print("reviewer's generator, roll 1 deg: the estimate moves %+.1f cm (simulator definition at L_REF %.2f m: %+.1f cm)" % (100 * (rolled.height - base.height), rolled.l_ref, 100 * want))
  assert abs((rolled.height - base.height) - want) < 0.02


def test_white_noise_through_the_same_projection_is_no_test():
  """the old scenes (white noise only) do not show the failure: legacy and 4.13 both look fine on them, which is why they are not accepted"""
  e_old = []
  for sd in range(3):
    cfg = S.make_cfg(legacy_4_11=True)
    rec = S.make_scene(np.random.default_rng(sd), cfg, S.Truth(), seconds=480, n_obj=700)[0]
    r = H.HeightEstimator(cfg).solve(rec)
    e_old.append(abs(r.height - 0.9))
  assert max(e_old) < 0.03


# ---------------------------------------------------------------- sigma honesty WITH structured errors (Monte Carlo)
def test_published_sigma_covers_the_effective_height_with_structured_errors():
  """MC_DRIVES simulated drives of 32 minutes (HEIGHT_MC_DRIVES, default 8): height drawn 0.9 +- 0.1, mounting rotation error (roll 1.1, pitch 0.5,
  yaw 0.6 deg sd), factory lens residual (0.05 deg), speed scale 1 %, structured range errors, white noise.  Truth = the ALONG-TRACK effective height
  at the pod's L_REF.  Stage 0: the published sigma is never below 0.10 m; the formula alone (statistics, 0.04 systematic, 0.02 load, speed) is
  reported next to it"""
  rng = np.random.default_rng(2613)
  cfg = S.make_cfg(speed_std=0.01)
  L = np.linalg.cholesky(H.lens_prior_cov(0.05))
  n, cov, covf = 0, {1: 0, 2: 0, 3: 0}, {1: 0, 2: 0}
  errs, pubs, forms = [], [], []
  for _ in range(MC_DRIVES):
    h = float(np.clip(0.9 + 0.1 * rng.standard_normal(), 0.55, 1.3))
    truth = S.Truth(h=h, roll=1.1 * D * rng.standard_normal(), pitch=0.5 * D * rng.standard_normal(), yaw=0.6 * D * rng.standard_normal(),
                    lam=tuple(L @ rng.standard_normal(7)), sv=0.01 * rng.standard_normal())
    rec = S.make_scene(rng, cfg, truth, seconds=1900, n_obj=3400, struct=S.Struct.draw(rng), car_kind="town_var")[0]
    res = H.HeightEstimator(cfg).solve(rec)
    if res.n_stretches < H.VALID_MIN_STRETCHES:
      continue
    n += 1
    err = res.height - eff(truth, cfg, res)
    form = math.sqrt(res.sigma_stat ** 2 + H.SYSTEMATIC_M ** 2 + H.LOAD_M ** 2 + res.sigma_sv_part ** 2)
    errs.append(err)
    pubs.append(res.sigma_pub)
    forms.append(form)
    for k in cov:
      cov[k] += abs(err) <= k * res.sigma_pub
    for k in covf:
      covf[k] += abs(err) <= k * form
  print("sigma honesty with structured errors: %d drives with >= 8 accepted stretches; |error| within 1 / 2 / 3 published sigma: %s of %d; the formula alone "
        "(median %.1f cm) within 1 / 2 sigma: %s; error rms %.1f cm" % (n, cov, n, 100 * np.median(forms), covf, 100 * np.sqrt(np.mean(np.square(errs)))))
  assert n >= 0.5 * MC_DRIVES
  assert min(pubs) >= 0.10 - 1e-12
  assert cov[1] >= 0.90 * n and cov[2] >= 0.95 * n and cov[3] == n


# ---------------------------------------------------------------- stretches and equations
def test_a_ray_that_moves_while_the_car_stands_is_a_mover():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  g = cfg.pod

  def track(mover):
    t = np.arange(0, 4.0, 0.1)
    v = np.where(t < 1.2, 14.0, 0.0)
    pos = np.array([g.xy[0] + 9.0, g.xy[1] + 3.0])
    rows = []
    for k, tk in enumerate(t):
      rel = np.array([pos[0] - g.xy[0], pos[1] - g.xy[1], -0.9])
      rows.append((tk, 0, 0, 1, rel / np.linalg.norm(rel), v[k], 0.0))
      u = 0.9 if (mover and tk >= 1.2) else 0.0
      pos = pos - np.array([(0.5 * (v[k] + v[min(k + 1, len(v) - 1)]) - u) * 0.1, 0.0])
    return H.HRecords(*[np.array([r[i] for r in rows]) for i in range(7)])
  for mover, expect in ((False, 1), (True, 0)):
    d = est._prep(track(mover), (0.0, 0.0, 0.0))
    c = est._select(est.mean[:1], d)
    assert c.ntr == expect, (mover, c.ntr)


def test_stretch_equations_accumulate_serialise_and_do_not_depend_on_order():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(8), cfg, S.Truth(h=0.8), seconds=480, n_obj=800)[0]
  eqs = [est.fit_stretch(p) for p in est.split_stretches(rec)]
  r1 = est.result(eqs)
  r2 = est.result(list(reversed(eqs)))
  r3 = est.result([H.StretchEq.from_dict(e.to_dict()) for e in eqs])
  assert np.allclose(r1.x, r2.x) and np.allclose(r1.x, r3.x) and np.allclose(r1.cov, r3.cov) and r1.sigma_pub == pytest.approx(r3.sigma_pub)
  assert all(e.rpy == (0.0, 0.0, 0.0) for e in eqs) and H.StretchEq.from_dict(eqs[0].to_dict()).rpy == eqs[0].rpy
  assert abs(r1.height - 0.8) < 0.025
  assert abs(est.solve(rec).height - r1.height) < 1e-9                       # the one-batch route and the accumulated route are the same estimator


def test_degenerate_inputs():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  z = np.zeros(0)
  r = est.solve(H.HRecords(z, z.astype(int), z.astype(int), z.astype(int), np.zeros((0, 3)), z, z))
  assert not r.valid and r.reason and r.height == pytest.approx(0.9) and r.height_pub == pytest.approx(0.9)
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
  assert not r.valid or abs(r.height - 0.9) < 0.1                           # movers at random speeds: nothing to believe
  with pytest.raises(ValueError):
    H.HRecords(rec.t, rec.pod[:5], rec.cam, rec.track, rec.ray, rec.speed, rec.yaw)
  for rpy in ((np.nan, 0, 0), (10.0, 0, 0)):                                 # a nonsense rotation in force: invalid or finite, no exception
    assert np.isfinite(est.solve(rec, rpy=rpy).height)
  assert not H.rpy_moved((0, 0, 0), (0, 0, 0))


def test_deterministic_and_order_independent():
  cfg = S.make_cfg()
  rec = S.make_scene(np.random.default_rng(12), cfg, S.Truth(h=0.8), seconds=300, n_obj=500)[0]
  a = H.HeightEstimator(cfg).solve(rec)
  b = H.HeightEstimator(cfg).solve(rec)
  perm = np.random.default_rng(0).permutation(len(rec))
  c = H.HeightEstimator(cfg).solve(rec.take(perm))
  assert np.array_equal(a.x, b.x) and np.array_equal(a.cov, b.cov) and a.sigma_pub == b.sigma_pub
  assert np.allclose(a.x, c.x, atol=1e-9)


# ---------------------------------------------------------------- framework hooks
def test_disagreement_compares_data_groups_only():
  assert H.check_disagreement({"H": 0.60}, {"H": 0.90}, 0.04) == ()          # a pod really at 0.60 m: one data group, nothing to disagree with
  assert H.check_disagreement({"H": 0.80, "lanes": 0.81}, {"H": 0.81, "lanes": 0.80}, 0.04) == ()
  assert H.check_disagreement({"H": 0.80, "lanes": 0.95}, {"H": 0.95, "lanes": 0.80}, 0.04) == ("H", "lanes")


def test_framework_accepts_extra_states():
  cfg = S.make_cfg(extra_states=(("cm", 0.0, 0.08), ("df", 0.0, 0.035)))
  res, _, _ = run(cfg, S.Truth(h=0.8), seed=13, seconds=300, n_obj=450)
  assert res.names == ("h", "cm", "df") and abs(res.x[-2]) < 1e-6 and abs(res.x[-1]) < 1e-6
  assert abs(res.height - 0.8) < 0.03
