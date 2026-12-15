"""podcal/height.py (design section 16, revision 4.12 = 16.12, package HF1): one test per ruling.
  ruling 1  rotation is a fixed input, the result is the effective height at L_REF; nothing stored before `calibrated`; re-fit on > 0.1 deg
  ruling 2  own-speed prior, the gate (free-q test, 60 % held, converged), the one-sided hold-back, the queue scenarios
  ruling 3  noise: per-stretch own scatter, Birge ratio, the systematic term, the published sigma
  ruling 4  the simulator with STRUCTURED range errors: the 4.11 mechanism (legacy mode) fails on it, 4.12 does not
  ruling 6  (replay regression: tests/tools/height_replay.py, not a unit test)
plus determinism, degenerate input, accumulate / serialise.  Scenes: tests/podcal_height_sim.py.  The Monte-Carlo test size follows
HEIGHT_MC_DRIVES (default 16; the full run is for when the PC is free)."""
import math
import os

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import height as H
from openpilot.starpilot.sidepod.tests import podcal_height_sim as S

D = math.pi / 180
MC_DRIVES = int(os.environ.get("HEIGHT_MC_DRIVES", "16"))


def run(cfg, truth, seed=1, seconds=600.0, n_obj=900, rpy=None, **kw):
  rec, info = S.make_scene(np.random.default_rng(seed), cfg, truth, seconds=seconds, n_obj=n_obj, **kw)
  return H.HeightEstimator(cfg).solve(rec, rpy=rpy), rec, info


def mk_eq(est, h, sigma, t0, stored=True):
  """a stored stretch equation by hand (for the accumulation tests)"""
  e = est._empty("", t0, t0 + 60.0)
  lam = np.zeros_like(e.lam)
  eta = np.zeros_like(e.eta)
  lam[0, 0] = 1.0 / sigma ** 2
  eta[0] = h / sigma ** 2
  from dataclasses import replace
  return replace(e, lam=lam, eta=eta, height=h, height_sigma=sigma, stored=stored, n_fit=50, accepted_share=0.9)


# ---------------------------------------------------------------- the estimator recovers the effective height (white-noise scenes)
@pytest.mark.parametrize("h", [0.9, 0.8, 0.64, 0.56])
def test_recovers_height(h):
  res, _, _ = run(S.make_cfg(), S.Truth(h=h))
  assert res.valid and abs(res.height - h) < 0.02, (h, res.height, res.reason)
  assert res.n_stretches >= 5 and res.accepted_share > 0.8


@pytest.mark.parametrize("h", [0.60, 1.25])
def test_real_high_and_low_mountings_are_followed_not_suspect(h):
  """T4: a pod truly at 0.60 m or 1.25 m (the prior is not a data group)"""
  res, _, _ = run(S.make_cfg(speed_std=0.003), S.Truth(h=h), seed=2)
  assert abs(res.height - h) < 0.03 and not res.suspect and res.valid


def test_speed_scale_is_an_input_whose_sigma_goes_into_the_published_sigma():
  """a speed 2 % too high reads as a pod about 2 % (1.8 cm) off: the data cannot tell, the published sigma carries 0.9 m x sigma_speed"""
  res, _, _ = run(S.make_cfg(speed_std=0.025), S.Truth(h=0.9, sv=0.02), seed=6)
  assert 0.008 < abs(res.height - 0.9) < 0.028, res.height
  assert res.sigma_sv_part == pytest.approx(0.9 * 0.025) and res.sigma_pub >= math.sqrt(0.0225 ** 2 + 0.04 ** 2 + 0.02 ** 2) - 1e-9
  good, _, _ = run(S.make_cfg(speed_std=0.002), S.Truth(h=0.9, sv=0.001), seed=6)
  assert abs(good.height - 0.9) < 0.012


def test_standing_plus_movers_up_to_half():
  for frac in (0.25, 0.5):
    res, _, _ = run(S.make_cfg(), S.Truth(h=0.8), seed=4, mover_frac=frac, mover_kind="mixed")
    assert abs(res.height - 0.8) < 0.04, (frac, res.height)


# ---------------------------------------------------------------- ruling 1: the rotation is a fixed input, the result the effective height
def test_roll_error_moves_the_effective_height_by_the_lever_and_nothing_else():
  """1 deg of roll error: the effective height moves by the geometric lever (design: 8.3 cm per degree on the recorded track geometry; the
  centroid at L_REF = 3.5 m gives about 6.5 cm) and the fit returns exactly the simulator's effective height; the own speed is not touched"""
  cfg = S.make_cfg()
  base, _, _ = run(cfg, S.Truth(h=0.9), seed=21, seconds=480, n_obj=700)
  bent_truth = S.Truth(h=0.9, roll=1.0 * D)
  bent, _, _ = run(cfg, bent_truth, seed=21, seconds=480, n_obj=700)
  lever = S.effective_height(bent_truth, cfg) - 0.9
  print("roll 1 deg: effective height moves %+.1f cm (simulator: %+.1f cm; design lever 8.3 cm per degree)" % (100 * (bent.height - base.height), 100 * lever))
  assert 0.050 < abs(lever) < 0.095
  assert abs((bent.height - base.height) - lever) < 0.015
  assert abs(bent.height - S.effective_height(bent_truth, cfg)) < 0.02
  qb = [e.q for e in base.stretches if e.stored]
  qr = [e.q for e in bent.stretches if e.stored]
  assert abs(np.mean(qr) - np.mean(qb)) < 0.15                       # nothing else moved
  # the published rotation in force corrects it: with the true rotation as the input the tape height comes back
  rec = S.make_scene(np.random.default_rng(21), cfg, bent_truth, seconds=480, n_obj=700)[0]
  fixed = H.HeightEstimator(cfg).solve(rec, rpy=(1.0 * D, 0.0, 0.0))
  assert abs(fixed.height - 0.9) < 0.02, fixed.height


def test_the_rotation_is_not_refined_by_the_fit():
  """the state vector holds the height only (plus the prior-only extras): no roll / pitch / yaw states"""
  est = H.HeightEstimator(S.make_cfg())
  assert est.names == ("h",)
  res, _, _ = run(S.make_cfg(), S.Truth(h=0.8, roll=1.0 * D, pitch=-0.6 * D, yaw=0.8 * D), seed=3)
  assert res.names == ("h",) and len(res.x) == 1
  assert abs(res.height - S.effective_height(S.Truth(h=0.8, roll=1.0 * D, pitch=-0.6 * D, yaw=0.8 * D), S.make_cfg())) < 0.02


def test_rotation_moved_by_more_than_a_tenth_of_a_degree_triggers_a_refit():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  truth = S.Truth(h=0.9, roll=1.0 * D)
  rec = S.make_scene(np.random.default_rng(22), cfg, truth, seconds=400, n_obj=600)[0]
  pairs = est.fit_all(rec, rpy=(0.0, 0.0, 0.0))
  assert sum(e.stored for _r, e in pairs) >= 3
  h0 = est.result([e for _r, e in pairs]).height
  # 0.05 deg in every component: nothing is re-fitted, the very same objects come back
  same = est.refit(pairs, (0.05 * D, 0.05 * D, -0.05 * D))
  assert all(a[1] is b[1] for a, b in zip(pairs, same)) and not any(est.needs_refit(e, (0.05 * D,) * 3) for _r, e in pairs)
  # 0.12 deg of pitch alone: every stored stretch is re-fitted with the new rotation
  moved = est.refit(pairs, (0.0, 0.12 * D, 0.0))
  assert all((not e.stored) or e2.rpy == (0.0, 0.12 * D, 0.0) for (_r, e), (_r2, e2) in zip(pairs, moved))
  # 0.5 deg of roll: the effective height follows the lever
  rolled = est.refit(pairs, (0.5 * D, 0.0, 0.0))
  h1 = est.result([e for _r, e in rolled]).height
  want = S.effective_height(truth, cfg, rpy=(0.5 * D, 0.0, 0.0)) - S.effective_height(truth, cfg)
  print("0.5 deg roll in force: effective height %+.1f cm (simulator %+.1f cm)" % (100 * (h1 - h0), 100 * want))
  assert abs((h1 - h0) - want) < 0.015
  assert H.rpy_moved((0, 0, 0), (0.0, 0.0, 0.11 * D)) and not H.rpy_moved((0, 0, 0), (0.09 * D, 0.09 * D, 0.09 * D))


def test_nothing_is_fitted_or_stored_before_calibrated():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(23), cfg, S.Truth(h=0.7), seconds=400, n_obj=600)[0]
  res = est.solve(rec, calibrated=False)
  assert res.n_stretches == 0 and not res.valid and res.reason == "not_calibrated" and res.height == pytest.approx(0.9)
  assert res.sigma_pub == pytest.approx(cfg.pod.h_std) and not res.calibrated
  eq = est.fit_stretch(est.split_stretches(rec)[0], calibrated=False)
  assert not eq.stored and eq.reason == "not_calibrated"
  assert all(not e.stored for _r, e in est.fit_all(rec, calibrated=False))
  on = est.solve(rec, calibrated=True)
  assert on.n_stretches >= 3 and abs(on.height - 0.7) < 0.03                 # and the same records DO count once calibrated


def test_centroid_weighting_and_the_6_m_limit():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(24), cfg, S.Truth(), seconds=300, n_obj=500)[0]
  st = [e for e in (est.fit_stretch(p) for p in est.split_stretches(rec)) if e.stored]
  assert st and all(abs(e.l_centroid - H.L_REF_M) < 0.05 and e.n_eff >= H.N_EFF_MIN for e in st)
  # only objects 4.6-5.9 m outward: the centroid cannot reach 3.5 +- 0.5 m: not stored, never a guess
  far = S.make_scene(np.random.default_rng(24), cfg, S.Truth(), seconds=300, n_obj=500, obj_range=(4.6, 5.9))[0]
  r = est.solve(far)
  assert r.n_stretches == 0 and not r.valid and {e.reason for e in r.stretches} <= {"centroid_off", "few_tracks", "few_eligible_tracks"}, r.reason
  # objects beyond 6 m outward are not used at all
  out = S.make_scene(np.random.default_rng(24), cfg, S.Truth(), seconds=300, n_obj=500, obj_range=(6.6, 7.6))[0]
  r = est.solve(out)
  assert r.n_stretches == 0 and not r.valid


# ---------------------------------------------------------------- ruling 2: the gate, the hold-back, the queue scenarios
def stretch_eqs(cfg, rec):
  est = H.HeightEstimator(cfg)
  return [est.fit_stretch(p) for p in est.split_stretches(rec)]


def queue_numbers(share, kind="creep", seeds=range(5), seconds=480):
  """-> share of stretches stored, their errors (m), reasons of the others, number of stretches, per-drive accumulated errors (hold-back) and
  per-drive plain means of the stored stretches (what the accumulation would say without the hold-back)"""
  stored, total, err, reasons, acc, plain = 0, 0, [], {}, [], []
  est = H.HeightEstimator(S.make_cfg())
  for sd in seeds:
    rec = S.make_scene(np.random.default_rng(10 + sd), S.make_cfg(), S.Truth(), seconds=seconds, n_obj=900, mover_frac=share, mover_kind=kind)[0]
    eqs = stretch_eqs(S.make_cfg(), rec)
    for e in eqs:
      total += 1
      stored += e.stored
      reasons[e.reason] = reasons.get(e.reason, 0) + 1
      if e.stored:
        err.append(e.height - 0.9)
    if any(e.stored for e in eqs):
      r = est.result(eqs)
      acc.append(r.height - 0.9)
      plain.append(float(np.mean([e.height for e in eqs if e.stored])) - 0.9)
  return stored / max(total, 1), np.array(err), reasons, total, np.array(acc), np.array(plain)


def test_queue_scenarios_gate_numbers_next_to_the_designs():
  """design (q412.py, queue speed independent of the car's, 1-minute stretches): stored 84 / 66 / 38 / 8 % at queue shares 0 / 35 / 50 / 65 %, of
  those off upward by more than 4.5 cm: 1 / 19 / 29 / 35 %"""
  out = {}
  for share in (0.0, 0.5, 0.65):
    out[share] = queue_numbers(share)
    f, e, reasons, n, acc, plain = out[share]
    print("queue share %.2f: stored %.0f %% of %d stretches (design %s), median %+.1f cm, up > 4.5 cm in %.0f %% of the stored (design %s); reasons %s; "
          "per-drive accumulated error with hold-back %s, plain mean of the stored %s (cm)" % (
        share, 100 * f, n, {0.0: "84 %", 0.5: "38 %", 0.65: "8 %"}[share], 100 * np.median(e) if len(e) else float("nan"),
        100 * np.mean(e > 0.045) if len(e) else float("nan"), {0.0: "1 %", 0.5: "29 %", 0.65: "35 %"}[share], reasons, np.round(100 * acc, 1), np.round(100 * plain, 1)))
  assert out[0.0][0] >= 0.60                                                  # no queue: most stretches are stored
  assert out[0.5][0] <= out[0.0][0] - 0.2 and out[0.5][0] <= 0.6               # a queue share of 50 % costs stretches
  assert out[0.65][0] <= 0.35                                                  # at 65 % almost nothing gets through
  assert out[0.5][2].get("queue_suspect", 0) + out[0.65][2].get("queue_suspect", 0) + out[0.65][2].get("share_low", 0) + out[0.5][2].get("share_low", 0) > 0
  for share in (0.5, 0.65):
    f, e, _r, _n, acc, plain = out[share]
    if len(e):
      assert np.median(e) < 0.07                                               # a stored queue stretch reads high (design: about 3 cm; the 0.02 m allowance and hold-back cover it)
    if len(acc):
      # the hold-back needs a history (2-3 stored stretches per drive here) and does not make it worse; a drive with half its tracks in a queue reads
      # about +5 cm (design, whole-stretch statistics: +3.7 cm): inside 1.5 published sigma, which is what the 0.02 m allowance is for
      assert np.median(acc) <= np.median(plain) + 0.01 and np.max(acc) < 0.09
  assert len(out[0.0][1]) and np.mean(out[0.0][1] > 0.045) <= 0.10             # no queue: stretches off upward by more than 4.5 cm are rare (design 1 %)


def test_queue_at_steady_speed_is_not_stored():
  """a steady car speed gives no spread of 1 / v: the own speed and the scale cannot be told apart, nothing is stored (4.11 gate, kept)"""
  stored = 0
  for sd in range(3):
    cfg = S.make_cfg()
    rec = S.make_scene(np.random.default_rng(sd), cfg, S.Truth(), seconds=300, n_obj=500, mover_frac=0.5, mover_kind="creep", car_kind="steady")[0]
    r = H.HeightEstimator(cfg).solve(rec)
    stored += r.n_stretches
    assert not r.valid and r.reason in ("speed_not_spread", "no_records", "few_eligible_tracks"), r.reason
  assert stored == 0


def test_a_queue_with_the_cars_speed_passes_the_speed_tests_only_the_allowance_covers_it():
  """design: such a queue passes the gate (34 % of stretches off upward at a share of 50 %); (2) hold-back and (3) the 0.02 m allowance inside the
  0.04 m systematic term are what covers it: the stretch heights read high, the published sigma never drops below the floor"""
  f, e, _r, n, _a, _p = queue_numbers(0.5, kind="prop")
  print("proportional queue, share 0.5: stored %.0f %% of %d, median %+.1f cm, up > 4.5 cm %.0f %%" % (100 * f, n, 100 * np.median(e) if len(e) else float("nan"), 100 * np.mean(e > 0.045) if len(e) else float("nan")))
  rec = S.make_scene(np.random.default_rng(31), S.make_cfg(), S.Truth(), seconds=480, n_obj=900, mover_frac=0.5, mover_kind="prop")[0]
  r = H.HeightEstimator(S.make_cfg()).solve(rec)
  assert r.sigma_pub >= H.PUBLISHED_FLOOR_M - 1e-12
  assert len(e) == 0 or np.median(e) < 0.08


def test_hold_back_is_one_sided():
  est = H.HeightEstimator(S.make_cfg())
  base = [mk_eq(est, 0.90 + d, 0.012, 100.0 * i) for i, d in enumerate((0.004, -0.003, 0.002, -0.004, 0.001, 0.003))]
  acc, held = est.hold_back(base)
  assert len(acc) == 6 and not held
  up = mk_eq(est, 0.90 + 0.08, 0.012, 700.0)                                 # far above: queues only push UP
  low = mk_eq(est, 0.90 - 0.08, 0.012, 800.0)                                # far below
  mid_low = mk_eq(est, 0.90 - 0.04, 0.012, 900.0)                            # below by about 2 sigma: kept (3 sigma on this side)
  mid_up = mk_eq(est, 0.90 + 0.04, 0.012, 1000.0)                            # above by about 2 sigma: held
  acc, held = est.hold_back(base + [up, low, mid_low, mid_up])
  assert up in held and low in held and mid_up in held and mid_low in acc
  r = est.result(base + [up, low, mid_low, mid_up])
  assert r.n_held_back == 3 and r.n_stretches == 7 and abs(r.height - 0.90) < 0.012
  # the list order does not matter: stretches are taken in time order
  r2 = est.result(list(reversed(base + [up, low, mid_low, mid_up])))
  assert r2.height == pytest.approx(r.height) and r2.n_held_back == 3


# ---------------------------------------------------------------- ruling 3: noise model, Birge ratio, systematic term, published sigma
def test_stretch_sigma_comes_from_its_own_scatter():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  quiet = S.make_scene(np.random.default_rng(41), cfg, S.Truth(), seconds=300, n_obj=500, noise_scale=0.02, noise_pos=0.02)[0]
  noisy = S.make_scene(np.random.default_rng(41), cfg, S.Truth(), seconds=300, n_obj=500, noise_scale=0.09, noise_pos=0.2)[0]
  sq = np.median([e.height_sigma for e in stretch_eqs(cfg, quiet) if e.stored])
  sn = np.median([e.height_sigma for e in stretch_eqs(cfg, noisy) if e.stored])
  assert sn > 2.0 * sq, (sq, sn)                                           # not an assumed 0.047: it follows the data
  assert est.cfg.q_std == pytest.approx(H.Q_PRIOR_MS)


def test_birge_ratio_inflates_the_sigma_by_the_scatter_between_stretches():
  est = H.HeightEstimator(S.make_cfg())
  rng = np.random.default_rng(5)
  hs = 0.9 + rng.normal(0, 0.04, 8)                                         # stretches scatter by 4 cm whatever their own sigma says (1.5 cm)
  eqs = [mk_eq(est, h, 0.015, 100.0 * i) for i, h in enumerate(hs)]
  r = est.result(eqs)
  plain = 1.0 / math.sqrt(sum(1.0 / max(0.015, 0.02 * h) ** 2 for h in hs))
  assert r.birge > 1.8 and r.sigma_stat == pytest.approx(plain * r.birge, rel=0.15)
  few = est.result(eqs[:4])
  assert few.birge == 1.0 and not few.valid and few.sigma_pub == pytest.approx(0.10) and few.reason == "few_stretches"   # no evaluation, the prior, before 5
  quiet = est.result([mk_eq(est, 0.9 + 0.002 * (i % 3), 0.015, 100.0 * i) for i in range(8)])
  assert quiet.birge == pytest.approx(1.0) and 0.0 < quiet.sigma_stat < 0.01  # never deflated


def test_published_sigma_formula_and_the_systematic_floor():
  assert H.published_sigma(0.0, 0.0) == pytest.approx(0.045)                  # floor: sqrt(0.04^2 + 0.02^2) = 0.0447 -> 0.045
  assert H.published_sigma(0.03, 0.01) == pytest.approx(math.sqrt(0.03 ** 2 + 0.04 ** 2 + 0.02 ** 2 + 0.009 ** 2))
  assert H.published_sigma(1e-9, 0.0) >= H.PUBLISHED_FLOOR_M
  # more driving shrinks the statistical part but never the published sigma below the systematic floor
  cfg = S.make_cfg(speed_std=0.0)
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(42), cfg, S.Truth(), seconds=900, n_obj=1200)[0]
  eqs = [est.fit_stretch(p) for p in est.split_stretches(rec)]
  last = None
  for k in (5, len(eqs)):
    r = est.result(eqs[:k])
    assert r.sigma_pub >= 0.045 - 1e-12
    last = r
  assert last.sigma_stat < 0.012 and 0.045 <= last.sigma_pub <= 0.047, (last.sigma_stat, last.sigma_pub)


# ---------------------------------------------------------------- ruling 4: the simulator with structured errors
def drive_errors(legacy, seeds, terms="lxv", per_camera_x=False):
  """error (cm) against the tape height (rotation in force = truth) of one drive per seed, with the structured terms `terms` (l: with outward
  distance, x: fore-aft, v: with 1 / v) switched on"""
  errs = []
  for sd in seeds:
    rng = np.random.default_rng(sd)
    st = S.Struct.draw(rng, x_per_camera=per_camera_x)
    st = S.Struct(st.b_l if "l" in terms else (0.0, 0.0), st.b_x if "x" in terms else (0.0, 0.0), st.b_v if "v" in terms else (0.0, 0.0))
    cfg = S.make_cfg(legacy_4_11=legacy)
    rec = S.make_scene(np.random.default_rng(100 + sd), cfg, S.Truth(), seconds=480, n_obj=700, struct=st)[0]
    r = H.HeightEstimator(cfg).solve(rec)
    errs.append(100 * (r.height - 0.9) if r.n_stretches else float("nan"))
  return np.array(errs)


def test_range_structure_with_distance_breaks_the_4_11_mechanism_and_not_4_12():
  """ruling 4 acceptance: on scenes whose detections carry a range error that grows with outward distance (1.5 %/m per camera, held for the drive;
  the structure the debugger found) the 4.11 mechanism (free rotation, free own speed: legacy mode) fails by 5 cm or more in some drives and the 4.12
  estimator stays within 1.5 cm in all of them"""
  seeds = range(6)
  new = drive_errors(False, seeds, "l")
  old = drive_errors(True, seeds, "l")
  print("range structure with distance, 6 drives, error in cm: 4.12 %s (worst %.1f) | 4.11 mechanism %s (worst %.1f)" % (
      np.round(new, 1), np.nanmax(np.abs(new)), np.round(old, 1), np.nanmax(np.abs(old))))
  assert np.all(np.isfinite(new)) and np.max(np.abs(new)) <= 1.5 + 1e-9
  assert np.nanmax(np.abs(old)) >= 5.0


def test_the_full_structure_fore_aft_and_speed_terms_too():
  """all three structured terms of 16.12 ruling 3 (with distance, fore-aft shared by the cameras, with 1 / v per camera): the 4.12 estimator is
  better than the 4.11 mechanism in rms and in the worst case.  The design's 1.5 cm is NOT met with all three terms (the own-speed prior leaves
  part of the 1 / v term): this test pins what is, 4 cm, the size the 0.04 m systematic term has to cover"""
  seeds = range(6)
  new = drive_errors(False, seeds)
  old = drive_errors(True, seeds)
  rn, ro = np.sqrt(np.nanmean(new ** 2)), np.sqrt(np.nanmean(old ** 2))
  print("full structure, 6 drives, error in cm: 4.12 %s rms %.1f | 4.11 mechanism %s rms %.1f" % (np.round(new, 1), rn, np.round(old, 1), ro))
  assert np.all(np.isfinite(new)) and np.max(np.abs(new)) <= 4.0 and rn <= ro


def test_white_noise_through_the_same_projection_is_no_test():
  """the old scenes (white noise only) do not show the failure: legacy and 4.12 both look fine on them, which is why they are not accepted"""
  e_old = []
  for sd in range(3):
    cfg = S.make_cfg(legacy_4_11=True)
    rec = S.make_scene(np.random.default_rng(sd), cfg, S.Truth(), seconds=480, n_obj=700)[0]
    r = H.HeightEstimator(cfg).solve(rec)
    e_old.append(abs(r.height - 0.9))
  assert max(e_old) < 0.03


# ---------------------------------------------------------------- sigma honesty WITH structured errors (Monte Carlo)
def test_published_sigma_covers_the_effective_height_with_structured_errors():
  """MC_DRIVES simulated drives (HEIGHT_MC_DRIVES, default 16): height drawn 0.9 +- 0.1, mounting rotation error (roll 1.1, pitch 0.5, yaw 0.6 deg
  sd, the calibration's true errors), factory lens residual (0.05 deg), speed scale 1 %, structured range errors, white noise.  Truth = the
  EFFECTIVE height (16.12): the published sigma must cover the error at its stated levels"""
  rng = np.random.default_rng(2612)
  cfg = S.make_cfg(speed_std=0.01)
  L = np.linalg.cholesky(H.lens_prior_cov(0.05))
  n, cov = 0, {1: 0, 2: 0, 3: 0}
  skipped, errs, pubs = 0, [], []
  for _ in range(MC_DRIVES):
    h = float(np.clip(0.9 + 0.1 * rng.standard_normal(), 0.55, 1.3))
    truth = S.Truth(h=h, roll=1.1 * D * rng.standard_normal(), pitch=0.5 * D * rng.standard_normal(), yaw=0.6 * D * rng.standard_normal(),
                    lam=tuple(L @ rng.standard_normal(7)), sv=0.01 * rng.standard_normal())
    # the estimator's lens record is exact here: the truth lens error above is the residual the record leaves
    rec = S.make_scene(rng, cfg, truth, seconds=600, n_obj=800, struct=S.Struct.draw(rng))[0]
    res = H.HeightEstimator(cfg).solve(rec)
    if res.n_stretches < H.MIN_STRETCHES:
      skipped += 1
      continue
    n += 1
    err = res.height - S.effective_height(truth, cfg)
    errs.append(err)
    pubs.append(res.sigma_pub)
    for k in cov:
      cov[k] += abs(err) <= k * res.sigma_pub
  print("sigma honesty with structured errors: %d drives with >= 5 accumulated stretches (%d skipped); |error| within 1 / 2 / 3 published sigma: %s of %d; "
        "median published sigma %.1f cm, error rms %.1f cm" % (n, skipped, cov, n, 100 * np.median(pubs), 100 * np.sqrt(np.mean(np.square(errs)))))
  assert n >= 0.4 * MC_DRIVES                                              # the gate (free own speed under 0.4 m/s) costs stretches: the per-camera 1 / v term is large
  assert cov[1] >= 0.60 * n and cov[2] >= 0.90 * n and cov[3] >= 0.97 * n - 1e-9, (n, cov)


# ---------------------------------------------------------------- stretches and equations
def test_stretch_rule_and_gates():
  cfg = S.make_cfg()
  est = H.HeightEstimator(cfg)
  rec = S.make_scene(np.random.default_rng(7), cfg, S.Truth(), seconds=400, n_obj=700)[0]
  parts = est.split_stretches(rec)
  assert len(parts) >= 3 and sum(len(p) for p in parts) == len(rec)
  for p in parts[:-1]:
    assert len(np.unique(p.track)) >= H.STRETCH_MIN_TRACKS and (p.t.max() - p.t.min()) >= H.STRETCH_DRIVE_S * 0.8
  e = est.fit_stretch(S.make_scene(np.random.default_rng(7), cfg, S.Truth(), seconds=120, n_obj=250, car_kind="steady")[0])
  assert not e.stored and e.reason == "speed_not_spread" and e.spread < H.STRETCH_MIN_SPREAD
  e = est.fit_stretch(S.make_scene(np.random.default_rng(7), cfg, S.Truth(), seconds=120, n_obj=12)[0])
  assert not e.stored and e.reason in ("few_eligible_tracks", "few_tracks")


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
