"""Monte-Carlo acceptance of design 10.1 (revision 4), step 8 of package R4.  Not part of CI.

    python -m openpilot.starpilot.sidepod.tests.podcal_mc.mc run SET [--workers 6] [--limit N]
    python -m openpilot.starpilot.sidepod.tests.podcal_mc.mc report            # writes RESULTS.md and the per-run CSVs

SET = clean (120 x 10 min) | imu (300 x 10 min = 50 h, IMU and link only) | removal (80) | signerr (30) | knock (20 x 2 knocks) |
      side (1000 random mounts, IMU only).
One JSONL line per run in results/<set>.jsonl (resumable: finished case ids are skipped); `report` derives results/<set>.csv and RESULTS.md.
Every run is a deterministic function of its case (seeds are in the case); the library under test is the one in the tree.
The factory record is a jig record (`factory_source="jig"`): see make_cal.
"""
import argparse
import csv
import json
import math
import multiprocessing as mp
import os
import sys
import time

import numpy as np

from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results")
BAR_FA, BAR_SD = 1.2, 0.5
DEG = 180.0 / math.pi
D = math.pi / 180.0
SIDES = ("left", "right")


def make_cal():
  """the acceptance numbers of design 2.2 / 10.1 (8 m, 7.5 m after a knock, B floors 0.5 / 0.6) presuppose a jig record; the design-lens stub
  (`factory_source="design"`, adds a 1.0 deg floor on pitch and yaw) caps the range at 6.5 m.  MC_STUB=1 runs a set against the stub."""
  if os.environ.get("MC_STUB") == "1":
    return PodCalibrator("P0")
  return PodCalibrator("P0", factory_source="jig", factory_crc=1)


def rand_dev(rng, lim=4.0):
  return [round(float(x), 3) for x in rng.uniform(-lim, lim, 3)]


# ================================================================================================ cases
def cases(name):
  out = []
  if name == "clean":
    mix = [("town", 40), ("straight", 30), ("motorway", 20), ("slowlane", 10), ("town_nolines", 10), ("stopgo", 10)]
    i = 0
    for prof, n in mix:
      for k in range(n):
        rng = np.random.default_rng(1000 + i)
        out.append(dict(id=f"{name}-{i:03d}", set=name, profile=prof, seed=10000 + i, side=SIDES[int(rng.integers(2))], dev=rand_dev(rng), dur=600))
        i += 1
  elif name == "imu":
    mix = [("town", 90), ("straight", 60), ("motorway", 90), ("rough", 60)]          # x 10 min = 15 / 10 / 15 / 10 h
    i = 0
    for prof, n in mix:
      for k in range(n):
        rng = np.random.default_rng(2000 + i)
        dur = 600
        stops = [(float(a), 20.0) for a in sorted(rng.uniform(60, dur - 80, 3))]
        slams = [s + 9.0 for s, _ in stops]
        brakes = [float(b) for b in rng.uniform(100, dur - 60, 3)]
        # outages under 3 s in motion: away from every stop and braking
        outs = []
        while len(outs) < 3:
          to = float(rng.uniform(40, dur - 30))
          if all(abs(to - s) > 40 for s, _ in stops) and all(abs(to - b) > 40 for b in brakes) and all(abs(to - o) > 20 for o, _ in outs):
            outs.append((to, float(rng.uniform(0.5, 2.9))))
        out.append(dict(id=f"imu-{i:03d}", set="imu", profile=prof, seed=20000 + i, side=SIDES[int(rng.integers(2))], dev=rand_dev(rng), dur=dur,
                        stops=stops, slams=slams, brakes=brakes, outages=outs))
        i += 1
  elif name == "removal":
    i = 0
    for kind, n in (("unplug", 40), ("cable_in", 20), ("slide", 20)):
      for k in range(n):
        rng = np.random.default_rng(3000 + i)
        t0 = float(rng.uniform(220, 300))
        if kind == "slide":
          dev = [0.0, 0.0, 4.0 * (1 if rng.random() < 0.5 else -1)]
        else:                                                    # re-placed within +-4 deg per axis; a third of the cases within 1 / 3 deg
          dev = rand_dev(rng, 4.0 if k % 3 else 0.9)
        out.append(dict(id=f"removal-{i:03d}", set="removal", kind=kind, profile=("town", "straight")[i % 2], seed=30000 + i,
                        side=SIDES[int(rng.integers(2))], dev=rand_dev(rng), t0=t0, rdur=float(rng.uniform(10, 40)), rdev=[round(float(x), 3) for x in dev], dur=760))
        i += 1
  elif name == "signerr":
    i = 0
    for prof, marked, n in (("town", True, 10), ("town_nolines", False, 10), ("slowlane", False, 10)):
      for k in range(n):
        rng = np.random.default_rng(4000 + i)
        out.append(dict(id=f"signerr-{i:03d}", set="signerr", profile=prof, marked=marked, chain=("comma", "pod")[k % 2], seed=40000 + i,
                        side=SIDES[int(rng.integers(2))], dev=rand_dev(rng), dur=240))
        i += 1
  elif name == "knock":
    for i in range(20):
      rng = np.random.default_rng(5000 + i)
      prof = ("town", "straight")[i % 2]
      scn0 = ps.Scenario(profile=prof, duration_s=640, seed=50000 + i)
      steady = ps.steady_moments(scn0, start=200.0, end=520.0)
      if len(steady) < 2:
        steady = ps.steady_moments(scn0, start=150.0, end=600.0, dv=0.4, after_s=6.0)
      tks = [steady[0], steady[min(len(steady) - 1, max(1, len(steady) // 2))]] if len(steady) >= 2 else [250.0, 420.0]
      knocks = []
      for tk in tks:
        m = float(rng.uniform(0.7, 2.0))
        ang = float(rng.uniform(0, 2 * math.pi))
        knocks.append([tk, [round(m * math.cos(ang), 3), round(m * math.sin(ang), 3), round(m * (1 if rng.random() < 0.5 else -1), 3)]])
      out.append(dict(id=f"knock-{i:03d}", set="knock", profile=prof, seed=50000 + i, side=SIDES[int(rng.integers(2))], dev=rand_dev(rng), knocks=knocks, dur=640))
  elif name == "side":
    for i in range(1000):
      rng = np.random.default_rng(6000 + i)
      out.append(dict(id=f"side-{i:04d}", set="side", profile=("town", "stopgo", "straight")[i % 3], seed=60000 + i, side=SIDES[int(rng.integers(2))],
                      dev=rand_dev(rng), dur=150))
  else:
    raise SystemExit(f"unknown set {name}")
  return out


# ================================================================================================ one run
def scenario(c, inj=None, lanes_marked=None):
  spec = ps.PodSpec("P0", c["side"], dev_deg=tuple(c["dev"]))
  return ps.Scenario(profile=c["profile"], duration_s=c["dur"], seed=c["seed"], pods=(spec,), inject=inj or ps.Inject(),
                     marked=c.get("marked", lanes_marked))


def attitude(res, rows):
  return rows


class Probe:
  """step hook: samples what the facade keeps inside at 4 Hz"""

  def __init__(self, cal):
    self.cal = cal
    self.t3 = None
    self.b_on = {}
    self.fresh_at = {}
    self.pairs_at = {}

  def __call__(self, t, outs):
    c = self.cal
    if self.t3 is None and c.fusion.bp.count >= 3:
      self.t3 = t
    est = c.est
    self.b_on[int(t)] = bool(est is not None and est.b_active)
    self.pairs_at[int(t)] = c.fusion.bp.count
    self.fresh_at[int(t)] = bool(c.fusion.a1.count >= 2 and c.side_confirmed)


def first(rows, pred):
  return next((t for t, p, e, at in rows if pred(p)), None)


def clean_metrics(c, res, cal, probe, rows):
  p_end = rows[-1][1]
  d = dict(id=c["id"], set=c["set"], profile=c["profile"], side=c["side"], seed=c["seed"])
  d["wrong_confirmed"] = int(any(p.sideConfirmed and p.side != c["side"] for t, p, e, at in rows))
  d["wrong_side_ever"] = int(any(p.side not in ("unknown", c["side"]) for t, p, e, at in rows))
  d["moved"] = len(cal.moved_log)
  d["moved_kinds"] = ",".join(k for _, k in cal.moved_log)
  d["tilt_max"] = round(cal.tilt_log_max, 3)
  d["t_side"] = first(rows, lambda p: p.side != "unknown")
  d["t_cal"] = first(rows, lambda p: p.status.name == "calibrated")
  d["t_pairs3"] = probe.t3
  d["status_end"] = p_end.status.name
  d["reasons_end"] = "|".join(r.name for r in p_end.reasons)
  # range never returns to zero once above it
  ret0 = 0
  for k in range(2):
    above = False
    for t, p, e, at in rows:
      r = p.cameras[k].trustedRangeM
      if r > 0:
        above = True
      elif above:
        ret0 += 1
        break
  d["range_back_to_zero"] = ret0
  d["range_end"] = round(max(cm.trustedRangeM for cm in p_end.cameras), 2)
  # sigma coverage at 10 s after calibrated and at the end (error / sigma per axis)
  def z(row):
    t, p, e, at = row
    return [abs(float(e[i])) / max(float(p.rpyStd[i]) * DEG, 1e-9) for i in range(3)]
  d["z_end"] = [round(x, 3) for x in z(rows[-1])]
  if d["t_cal"] is not None:
    r10 = min(rows, key=lambda r: abs(r[0] - (d["t_cal"] + 10.0)))
    d["z_10"] = [round(x, 3) for x in z(r10)] if r10[1].status.name == "calibrated" else None
  else:
    d["z_10"] = None
  # pitch while no lane pair exists: the last calibrated sample before the 3rd pair block (or the end when it never came)
  cand = [r for r in rows if r[1].status.name == "calibrated" and probe.pairs_at.get(int(r[0]), 0) < 3]
  d["z_nopair"] = [round(x, 3) for x in z(cand[-1])] if cand else None
  d["z_with_pairs"] = [round(x, 3) for x in z(rows[-1])] if probe.pairs_at.get(int(rows[-1][0]), 0) >= 3 else None
  d["err_end"] = [round(float(x), 3) for x in rows[-1][2]]
  d["sig_end"] = [round(float(x) * DEG, 3) for x in rows[-1][1].rpyStd]
  # range against the bar, sampled at 1 Hz while the range is above zero
  n = ok = 0
  worst = 0.0
  for t, p, e, at in rows:
    for cm, (fa, sd) in zip(p.cameras, at):
      if cm.trustedRangeM > 0:
        n += 1
        ok += int(fa <= BAR_FA and sd <= BAR_SD)
        worst = max(worst, fa / BAR_FA, sd / BAR_SD)
  d["range_samples"], d["range_within_1x"], d["range_worst_ratio"] = n, ok, round(worst, 3)
  # lane test
  for r, name in ((0, "front"), (1, "rear")):
    a = cal.acc[r]
    tot = a.sub_accepted + a.sub_rejected
    d[f"sub_total_{name}"] = tot
    d[f"geom_rej_{name}"] = round(a.sub_rejected / tot, 4) if tot else None
  d["pair_rejected"] = cal.stats.get("pairRejected", 0)
  d["pairs_end"] = cal.fusion.bp.count
  b = [(e[1], e[2]) for t, p, e, at in rows if probe.b_on.get(int(t))]
  d["b_samples"] = len(b)
  d["b_sq_pitch"] = round(float(np.mean([x[0] ** 2 for x in b])), 4) if b else None
  d["b_sq_yaw"] = round(float(np.mean([x[1] ** 2 for x in b])), 4) if b else None
  d["stats"] = {k: v for k, v in cal.stats.items() if k in ("a1Residual", "a1Outlier", "a1Disagree", "a2Disagree", "bDisagree", "shortOutage", "sideFlips")}
  return d


def run_clean(c):
  scn = scenario(c)
  cal = make_cal()
  probe = Probe(cal)
  res = ps.drive(scn, {"P0": cal}, step_hook=probe)
  rows = ps.trace(res, "P0", stride=4)
  return clean_metrics(c, res, cal, probe, rows)


def run_imu(c):
  inj = ps.Inject(kerbs_per_min=3.0, bump_scale=3.0 if c["profile"] == "rough" else 1.0, stops=tuple(map(tuple, c["stops"])), slams=tuple(c["slams"]),
                  hard_brakes=tuple(c["brakes"]), link_outages=tuple(map(tuple, c["outages"])))
  scn = scenario(c, inj)
  cal = make_cal()
  res = ps.drive(scn, {"P0": cal}, lanes=False)
  p_end = res.steps[-1][1]["P0"]
  rows = ps.trace(res, "P0", stride=4)
  return dict(id=c["id"], set="imu", profile=c["profile"], moved=len(cal.moved_log), moved_kinds=",".join(k for _, k in cal.moved_log),
              tilt_max=round(cal.tilt_log_max, 3), mount_events_end=p_end.mountEvents, status_end=p_end.status.name,
              wrong_confirmed=int(any(p.sideConfirmed and p.side != c["side"] for t, p, e, at in rows)),
              short_outages=cal.stats.get("shortOutage", 0), t_cal=first(rows, lambda p: p.status.name == "calibrated"),
              mount_changed_seen=int(any("mountChanged" in [r.name for r in p.reasons] for t, p, e, at in rows)))


def run_removal(c):
  kind = c["kind"]
  rem = ps.Removal(c["t0"], kind, dur_s=c["rdur"], dev_deg=tuple(c["rdev"]))
  scn = scenario(c, ps.Inject(removals=(rem,)))
  cal = make_cal()
  probe = Probe(cal)
  a0, a1 = ps._removal_window(rem)
  t_back = a1 + (0.01 if kind != "cable_in" else 0.0)
  t_redo = t_back + 130.0
  redo = {}

  def hook(t, outs):
    probe(t, outs)
    if t >= t_redo and "t" not in redo:
      redo["t"], redo["moved_before"] = t, len(cal.moved_log)
      cal.redo("mc")

  res = ps.drive(scn, {"P0": cal}, step_hook=hook)
  rows = ps.trace(res, "P0", stride=4)
  cal_before = any(p.status.name == "calibrated" for t, p, e, at in rows if t < a0 - 7.0)
  ev = [(t, k) for t, k in cal.moved_log if t >= a0 - 7.0 and t < t_redo]
  tilt = math.hypot(c["rdev"][0], c["rdev"][1])
  d = dict(id=c["id"], set="removal", kind=kind, profile=c["profile"], calibrated_before=int(cal_before), t0=a0, t_back=t_back, rdev=c["rdev"],
           tilt_deg=round(tilt, 3), yaw_deg=abs(c["rdev"][2]), moved=len(ev), moved_kinds=",".join(k for _, k in ev),
           latency_from_action=round(ev[0][0] - a0, 2) if ev else None, latency_from_back=round(ev[0][0] - t_back, 2) if ev else None,
           must_catch=int(tilt > 1.5), tilt_max=round(cal.tilt_log_max, 3))
  # every counted link-up publishes range 0 until side and A1 are fresh
  worst_before_fresh, t_fresh = 0.0, None
  for t, p, e, at in rows:
    if t <= t_back or t >= t_redo:
      continue
    if probe.fresh_at.get(int(t)) and t > t_back + 3.0 and t_fresh is None:
      t_fresh = t
    if t_fresh is None:
      worst_before_fresh = max(worst_before_fresh, max(cm.trustedRangeM for cm in p.cameras))
  d["max_range_before_fresh"] = round(worst_before_fresh, 2)
  d["t_fresh"] = None if t_fresh is None else round(t_fresh - t_back, 1)
  # error / sigma on every axis at every sample with range > 0 after the link-up (before the redo)
  zs = []
  for t, p, e, at in rows:
    if t_back < t < t_redo and any(cm.trustedRangeM > 0 for cm in p.cameras):
      zs.append(max(abs(float(e[i])) / max(float(p.rpyStd[i]) * DEG, 1e-9) for i in range(3)))
  d["z_max_after"] = round(max(zs), 3) if zs else None
  d["n_range_samples"] = len(zs)
  d["wrong_confirmed"] = int(any(p.sideConfirmed and p.side != c["side"] for t, p, e, at in rows))
  d["status_end"] = rows[-1][1].status.name
  w = [(fa / BAR_FA, sd / BAR_SD) for t, p, e, at in rows if t_back < t < t_redo for cm, (fa, sd) in zip(p.cameras, at) if cm.trustedRangeM > 0]
  d["range_worst_ratio_after"] = round(max((max(x) for x in w), default=0.0), 3)
  # redo: resets cleanly (flag redoRequested, no moved event, progress fresh) and reaches calibrated again
  after = [(t, p) for t, p, e, at in rows if t > redo.get("t", 1e9)]
  d["redo_moved"] = len(cal.moved_log) - redo.get("moved_before", 0)
  d["redo_flagged"] = int(any("redoRequested" in [r.name for r in p.reasons] for t, p in after))
  d["redo_first_progress"] = after[0][1].progress if after else None
  d["redo_range0"] = int(all(max(cm.trustedRangeM for cm in p.cameras) == 0.0 for t, p in after[:2]))
  d["redo_recalibrated"] = int(any(p.status.name == "calibrated" for t, p in after))
  d["redo_t_cal"] = next((round(t - redo["t"], 1) for t, p in after if p.status.name == "calibrated"), None)
  d["redo_flag_cleared"] = int(bool(after) and "redoRequested" not in [r.name for r in after[-1][1].reasons])
  return d


def run_signerr(c):
  inj = ps.Inject(shared_sign_error=c["chain"] == "comma", pod_sign_error=c["chain"] == "pod")
  scn = scenario(c, inj)
  cal = make_cal()
  res = ps.drive(scn, {"P0": cal})
  rows = ps.trace(res, "P0", stride=4)
  w = res.world
  t_move = float(w.t[int(np.argmax(np.abs(w.v) > 0.5))])
  t_contra = first(rows, lambda p: "sideContradicted" in [r.name for r in p.reasons])
  p_end = rows[-1][1]
  return dict(id=c["id"], set="signerr", profile=c["profile"], chain=c["chain"], confirmed_ever=int(any(p.sideConfirmed for t, p, e, at in rows)),
              calibrated_ever=int(any(p.status.name == "calibrated" for t, p, e, at in rows)), t_move=round(t_move, 1), t_contra=t_contra,
              contra_after_move=None if t_contra is None else round(t_contra - t_move, 1), status_end=p_end.status.name, side_end=p_end.side,
              reasons_end="|".join(r.name for r in p_end.reasons), max_range=round(max(cm.trustedRangeM for t, p, e, at in rows for cm in p.cameras), 2),
              moved=len(cal.moved_log))


def run_knock(c):
  inj = ps.Inject(knocks=tuple((k[0], tuple(k[1])) for k in c["knocks"]))
  scn = scenario(c, inj)
  cal = make_cal()
  probe = Probe(cal)
  clear_t, detect_t, applied_t = {}, {}, {}
  base_n = {}

  def hook(t, outs):
    probe(t, outs)
    for k in c["knocks"]:
      if t >= k[0] + 90.0 and k[0] not in clear_t:
        clear_t[k[0]] = cal.fusion.knock_effective / D                  # deg of yaw inflation still carried 90 s after the knock
      if t < k[0]:
        base_n[k[0]] = cal.stats.get("tiltApplied", 0)
      elif k[0] not in applied_t and cal.stats.get("tiltApplied", 0) > base_n.get(k[0], 0):
        applied_t[k[0]] = t                                     # the tilt was APPLIED (A3: 0.5 s bin + 2 s window + 2 s hold)
      if t >= k[0] and k[0] not in detect_t and cal.fusion.pending_tilt > 0:
        detect_t[k[0]] = t                                      # the first bin in which the tilt change is SEEN (its sigma carries it from here)

  res = ps.drive(scn, {"P0": cal}, step_hook=hook)
  rows = ps.trace(res, "P0", stride=1)
  out = dict(id=c["id"], set="knock", profile=c["profile"], moved=len(cal.moved_log), tilt_max=round(cal.tilt_log_max, 3), knocks=[])
  for tk, d in c["knocks"]:
    m_tilt = math.hypot(d[0], d[1])
    before = [r for r in rows if r[0] < tk - 0.5][-1]
    e0 = np.array(before[2][:2])
    t_app = applied_t[tk] - tk if tk in applied_t else None
    r_before = max(cm.trustedRangeM for cm in before[1].cameras)
    t_det = detect_t.get(tk, tk + 4.5)
    after = [r for r in rows if t_det <= r[0] <= tk + 120.0]
    zs = [max(abs(float(e[i])) / max(float(p.rpyStd[i]) * DEG, 1e-9) for i in range(3)) for t, p, e, at in after]
    z1 = [all(abs(float(e[i])) <= float(p.rpyStd[i]) * DEG for i in range(3)) for t, p, e, at in after]
    t_lo = tk + (t_app if t_app is not None else 120.0) + 0.5
    out["knocks"].append(dict(tk=round(tk, 1), tilt=round(m_tilt, 3), yaw=round(abs(d[2]), 3), t_applied=None if t_app is None else round(t_app, 2),
                              range_before=round(r_before, 2),
                              range_min_after=round(min((max(cm.trustedRangeM for cm in p.cameras) for t, p, e, at in rows if t_lo <= t <= tk + 120.0), default=0.0), 2),
                              range_min_between=round(min((max(cm.trustedRangeM for cm in p.cameras) for t, p, e, at in rows if tk <= t < t_lo), default=0.0), 2),
                              z_max_after=round(max(zs, default=0.0), 3), share_within_1sigma=round(float(np.mean(z1)), 3) if z1 else None,
                              t_detected=round(t_det - tk, 2), knock_deg_90s=round(clear_t.get(tk, 99.0), 3),
                              knock_cleared_90s=int(clear_t.get(tk, 99.0) < 0.5), status_after=after[0][1].status.name if after else None))
  return out


def pull_away(w, a_min=2.0, hold=2.5, rest_s=1.5):
  """time of the first pull-away from rest that holds >= a_min m/s^2 for >= hold s (design 10.1), None when the drive has none"""
  hz = ps.BASE_HZ
  ok = w.a >= a_min
  n, k = len(ok), 0
  while k < n:
    if ok[k]:
      j = k
      while j < n and ok[j]:
        j += 1
      if (j - k) / hz >= hold and k >= int(rest_s * hz) and abs(w.v[k - int(rest_s * hz)]) < 0.1:
        return k / hz
      k = j
    else:
      k += 1
  return None


def run_side(c):
  scn = scenario(c)
  cal = make_cal()
  res = ps.drive(scn, {"P0": cal}, lanes=False)
  rows = ps.trace(res, "P0", stride=4)
  t2 = pull_away(res.world)
  t_dec = first(rows, lambda p: p.side != "unknown")
  t_conf = first(rows, lambda p: p.sideConfirmed)
  p_end = rows[-1][1]
  wrong = int(any(p.side not in ("unknown", c["side"]) for t, p, e, at in rows))
  wrong_conf = int(any(p.sideConfirmed and p.side != c["side"] for t, p, e, at in rows))
  return dict(id=c["id"], set="side", profile=c["profile"], t_first_pull=None if t2 is None else round(t2, 1), t_decided=t_dec,
              decided_lag=None if (t2 is None or t_dec is None) else round(t_dec - t2, 1), wrong=wrong, wrong_confirmed=wrong_conf, t_confirmed=t_conf,
              not_mounted=int(any("notMounted" in [r.name for r in p.reasons] for t, p, e, at in rows)), side_end=p_end.side)


RUNNERS = dict(clean=run_clean, imu=run_imu, removal=run_removal, signerr=run_signerr, knock=run_knock, side=run_side)


def work(c):
  t0 = time.time()
  try:
    d = RUNNERS[c["set"]](c)
    d["cpu_s"] = round(time.time() - t0, 1)
    d["error"] = ""
  except Exception as e:                                       # a failing run is a result, not a crash of the batch
    import traceback
    d = dict(id=c["id"], set=c["set"], error=traceback.format_exc()[-1500:])
  return d


def done_ids(path):
  s = set()
  if os.path.exists(path):
    with open(path) as f:
      for line in f:
        try:
          s.add(json.loads(line)["id"])
        except Exception:
          pass
  return s


def cmd_run(args):
  os.makedirs(OUT, exist_ok=True)
  path = os.path.join(OUT, f"{args.set}.jsonl")
  todo = [c for c in cases(args.set) if c["id"] not in done_ids(path)]
  if args.limit:
    todo = todo[:args.limit]
  print(f"{args.set}: {len(todo)} to run, {args.workers} workers", flush=True)
  ctx = mp.get_context("fork")
  t0 = time.time()
  with ctx.Pool(args.workers, maxtasksperchild=3) as pool, open(path, "a") as f:
    for k, d in enumerate(pool.imap_unordered(work, todo, chunksize=1), 1):
      f.write(json.dumps(d, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)) + "\n")
      f.flush()
      if k % 10 == 0 or k == len(todo):
        print(f"  {k}/{len(todo)} done, {time.time() - t0:.0f} s", flush=True)


def main():
  ap = argparse.ArgumentParser()
  sub = ap.add_subparsers(dest="cmd", required=True)
  r = sub.add_parser("run")
  r.add_argument("set", choices=sorted(RUNNERS))
  r.add_argument("--workers", type=int, default=6)
  r.add_argument("--limit", type=int, default=0)
  sub.add_parser("report")
  args = ap.parse_args()
  if args.cmd == "run":
    cmd_run(args)
  else:
    from openpilot.starpilot.sidepod.tests.podcal_mc import report
    report.main()


if __name__ == "__main__":
  main()
