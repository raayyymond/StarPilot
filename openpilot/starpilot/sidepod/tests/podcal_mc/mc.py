"""Monte-Carlo acceptance of design 10.1 (revision 4.4, package R4e E1; sets of R4d kept, rules revised).  Not part of CI.

    python -m openpilot.starpilot.sidepod.tests.podcal_mc.mc run SET [--workers 6] [--limit N]
    python -m openpilot.starpilot.sidepod.tests.podcal_mc.mc report            # writes RESULTS.md and the per-run CSVs

SET = clean (120 + 20 `nodm` x 10 min) | imu (300 x 10 min = 50 h, IMU and link only) | m1 (6 x 20, IMU and link only) | removal (80) |
      gentle (40) | creep (20) | wash (36) | people (20) | signerr (30 + 10 form-1-alone) | knock (20 x 2 knocks) | side (1000 random mounts, IMU only).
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

from openpilot.starpilot.sidepod.podcal import rot
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.tests import podcal_sim as ps

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.environ.get("MC_OUT") or os.path.join(HERE, "results")      # MC_OUT: another results directory (the baseline run)
BAR_FA, BAR_SD = 1.2, 0.5
DEG = 180.0 / math.pi
D = math.pi / 180.0
SIDES = ("left", "right")


def make_cal(**kw):
  """the acceptance numbers of design 2.2 / 10.1 (8 m, 7.5 m after a knock, B floors 0.5 / 0.6) presuppose a jig record; the design-lens stub
  (`factory_source="design"`, adds a 1.0 deg floor on pitch and yaw) caps the range at 6.5 m.  MC_STUB=1 runs a set against the stub."""
  if os.environ.get("MC_STUB") == "1":
    return PodCalibrator("P0", **kw)
  return PodCalibrator("P0", factory_source="jig", factory_crc=1, **kw)


def lib(cal):
  """what the library keeps for the R4d fields (design 8.2): the gravity change read at the last counted link-up (None: none / skipped), the turns
  applied by S2 or the direction step as [(t, yaw deg, kind)], S2's largest reading over its threshold.  A library before R4d has none of them"""
  tl = [(float(t), float(a), str(k)) for t, a, k in getattr(cal, "turn_log", [])]
  m1 = getattr(cal, "m1_reading_deg", None)
  return dict(m1_reading_deg=None if m1 is None or m1 != m1 else round(float(m1), 3), turns_applied=len(tl), turn_log=[(round(t, 2), round(a, 3), k) for t, a, k in tl],
              rest_turn_max=round(float(getattr(cal, "rest_turn_max", 0.0)), 3))


def disagree_s(res, serial="P0"):
  """seconds (4 Hz outputs) with the reason `sourcesDisagree` (the yellow "range reduced" state)"""
  return round(0.25 * sum(1 for t, out in res.steps if any(r.name == "sourcesDisagree" for r in out[serial].reasons)), 2)


def recal_s(res, serial="P0", t_end=None):
  """[4.4] seconds (4 Hz outputs) in which the status reads `calibrating` AFTER the first `calibrated` (6.4 a: once calibrated it is never `calibrating` again).
  [4.5] t_end: messages from this time on are left out (removal: the redo window that every removal run ends with)"""
  seen, n = False, 0
  for t, out in res.steps:
    if t_end is not None and t >= t_end:
      break
    st = out[serial].status.name
    if st == "calibrated":
      seen = True
    elif seen and st == "calibrating":
      n += 1
  return round(0.25 * n, 2)


LIMIT_DEG = 0.2                                              # [4.5] the slew of the published rotation, per message


def resid_deg(cal):
  """[4.5] the residual between the estimate and the published rotation (deg): 0 while there is none"""
  est = cal.est
  if est is None or est.r_vb is None or getattr(cal, "r_pub", None) is None:
    return 0.0
  return math.degrees(rot.angle(est.r_vb @ cal.r_pub.T))


class _ResidHook:
  """[4.5] wraps the step hook of a drive: records the residual of every message (aligned with `res.steps`)"""

  def __init__(self, cals, inner):
    self.cals, self.inner, self.resid, self.nr = cals, inner, [], []

  def __call__(self, t, outs):
    c = self.cals.get("P0")
    self.resid.append(resid_deg(c) if c is not None else 0.0)
    self.nr.append(dict(getattr(c, "range_noresid", {})) if c is not None else {})
    if self.inner:
      self.inner(t, outs)


def pub_rot(res, resid, nr=None, serial="P0"):
  """[4.5] the published rotation of one drive: the largest change between two consecutive messages that are both `calibrated` with equal `mountEvents`
  (cameras and rpy; deg), the largest change of the position, whether the first `calibrated` message after any other status carries a residual, and the
  seconds with a residual / the seconds of them in which the range is below the range of the last message before the residual began"""
  worst, pos, viol, first_resid, n_first = 0.0, 0.0, 0, 0.0, 0
  prev = None
  res_s, low_s, low_max = 0, 0, 0.0
  ref = None
  cost_n, cost_max, series = 0, 0.0, []
  for i, (t, out) in enumerate(res.steps):
    p = out[serial]
    cams = [np.array(c.vehicleFromCamera).reshape(3, 3) for c in p.cameras]
    rr = max((c.trustedRangeM for c in p.cameras), default=0.0)
    cur = (p.status.name, p.mountEvents, cams, rot.from_euler(*p.rpy), tuple(p.position), rr)
    if prev is not None and prev[0] == "calibrated" and cur[0] == "calibrated" and prev[1] == cur[1]:
      ch = max([math.degrees(rot.angle(a.T @ b)) for a, b in zip(prev[2], cur[2])] + [math.degrees(rot.angle(prev[3].T @ cur[3]))])
      worst = max(worst, ch)
      viol += int(ch > LIMIT_DEG + 0.01)
      pos = max(pos, max(abs(a - b) for a, b in zip(prev[4], cur[4])))
    if cur[0] == "calibrated" and (prev is None or prev[0] != "calibrated"):
      n_first += 1
      first_resid = max(first_resid, resid[i] if i < len(resid) else 0.0)
    r_i = resid[i] if i < len(resid) else 0.0
    if nr is not None and i < len(nr) and nr[i]:                 # [4.6 G3] the range cost of the slew alone: this message against the same message without the residual
      diff = max((nr[i].get(c.role, 0.0) - c.trustedRangeM for c in p.cameras), default=0.0)
      if diff > 1e-9:
        cost_n += 1
        cost_max = max(cost_max, diff)
    series.append(chr(48 + int(round(rr * 2))))
    if r_i > 1e-4:
      res_s += 1
      if ref is None:
        ref = prev[5] if prev is not None else rr
      if rr < ref - 1e-9:
        low_s += 1
        low_max = max(low_max, ref - rr)
    else:
      ref = None
    prev = cur
  return dict(pub_max_deg=round(worst, 4), pub_viol=viol, pub_pos_max=round(pos, 6), pub_first_resid_deg=round(first_resid, 4), pub_first_n=n_first,
              resid_s=round(0.25 * res_s, 2), resid_lower_s=round(0.25 * low_s, 2), resid_lower_max_m=round(low_max, 2),
              slew_cost_s=round(0.25 * cost_n, 2), slew_cost_max_m=round(cost_max, 2), rng_series="".join(series))


def yellow_split(res, t_a, t_b, serial="P0"):
  """[4.4] seconds with reason `sourcesDisagree` in [t_a, t_b], split by the true speed of the car: (moving, standing)"""
  mov = std = 0.0
  w = res.world
  for t, out in res.steps:
    if t_a <= t <= t_b and any(r.name == "sourcesDisagree" for r in out[serial].reasons):
      if abs(float(w.v[min(int(t * ps.BASE_HZ), w.n - 1)])) > 0.3:
        mov += 0.25
      else:
        std += 0.25
  return round(mov, 2), round(std, 2)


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
    base = list(out)                                         # the first 10 town and 10 straight cases a second time: no `deviceMotion` (the bias-learning fallback)
    for k, c0 in enumerate([c for c in base if c["profile"] == "town"][:10] + [c for c in base if c["profile"] == "straight"][:10]):
      out.append(dict(c0, id=f"{name}-{i:03d}", nodm=True, same_as=c0["id"]))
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
  elif name == "m1":                                         # (a) untouched, car standing at the link-up; (b) untouched, car already moving; [4.3] (c) 0.5-0.6 deg
    i = 0                                                    # (zero "moved"); (d) 2.4-2.5 deg (M1 in 20 / 20); (e) 1.1-1.2 and (f) 1.8-1.9 deg REPORTED (the R4c
    for var, lo, hi in (("a", 0.0, 0.0), ("b", 0.0, 0.0), ("e", 1.1, 1.2), ("f", 1.8, 1.9), ("c", 0.5, 0.6), ("d", 2.4, 2.5)):     # (c) / (d); same seeds as there)
      for k in range(20):
        rng = np.random.default_rng(7000 + i)
        tilt, ang = float(rng.uniform(lo, hi)), float(rng.uniform(0, 2 * math.pi))
        dev = [round(tilt * math.cos(ang), 3), round(tilt * math.sin(ang), 3), round(float(rng.uniform(-3, 3)), 3)] if tilt > 0 else [0.0, 0.0, 0.0]
        out.append(dict(id=f"m1-{var}-{i:03d}", set="m1", variant=var, profile=("town", "straight")[k % 2], seed=70000 + i, side=SIDES[int(rng.integers(2))],
                        dev=rand_dev(rng), t0=float(rng.uniform(130, 260)), rdur=float(rng.uniform(5, 30)), rdev=dev, tilt_true=round(tilt, 3), dur=420))
        i += 1
  elif name == "gentle":                                    # re-seat with the cable in, no lift, car standing; fast (3 s) and slow (20 s)
    i = 0
    fast_items = [("yaw", 1.5)] * 5 + [("yaw", 2.5)] * 5 + [("yaw", 4.0)] * 5 + [("mixed", (0.8, 0.6, 2.5))] * 5
    slow_items = [("yaw", v) for v in (1.5, 2.5, 3.5, 5.0) for _ in range(5)]
    for speed, items in (("fast", fast_items), ("slow", slow_items)):
      for k, (kind, v) in enumerate(items):
        rng = np.random.default_rng(8000 + i)
        sg = 1.0 if rng.random() < 0.5 else -1.0
        rdev = [0.0, 0.0, sg * v] if kind == "yaw" else [round(sg * v[0], 3), round(sg * v[1], 3), round(sg * v[2], 3)]
        out.append(dict(id=f"gentle-{speed}-{i:03d}", set="gentle", speed=speed, profile=("town", "straight")[k % 2], seed=80000 + i, side=SIDES[int(rng.integers(2))],
                        dev=rand_dev(rng), t0=float(rng.uniform(230, 290)), rdev=rdev, reseat_s=3.0 if speed == "fast" else 20.0,
                        angle_true=round(float(np.linalg.norm(rdev)), 3), dur=760 if speed == "slow" else 560))
        i += 1
  elif name == "removal":
    i = 0
    for kind, n in (("unplug", 40), ("cable_in", 20), ("slide", 20)):
      for k in range(n):
        rng = np.random.default_rng(3000 + i)
        t0 = float(rng.uniform(220, 300))
        side = SIDES[int(rng.integers(2))]
        if kind == "cable_in":                                   # re-placed within +-4 deg per axis; a third of the cases within 1 / 3 deg (as in R4c)
          dev = rand_dev(rng, 4.0 if k % 3 else 0.9)
          group = "handled"
        else:                                                    # [4.3] drawn by TILT, the yaw part +-4 deg in all (design 10.1); slide: 10 yaw-only, 10 with a tilt
          if kind == "unplug":
            lo, hi, group = (2.4, 4.0, "high") if k < 20 else ((0.0, 0.6, "low") if k < 30 else (0.7, 2.3, "mid"))
          else:
            lo, hi, group = (0.0, 0.0, "yawonly") if k < 10 else (2.4, 4.0, "high")
          tilt, ang = float(rng.uniform(lo, hi)), float(rng.uniform(0, 2 * math.pi))
          yaw = 4.0 * (1 if rng.random() < 0.5 else -1) if kind == "slide" else float(rng.uniform(-4.0, 4.0))
          dev = [tilt * math.cos(ang), tilt * math.sin(ang), yaw]
        out.append(dict(id=f"removal-{i:03d}", set="removal", kind=kind, group=group, profile=("town", "straight")[i % 2], seed=30000 + i,
                        side=side, dev=rand_dev(rng), t0=t0, rdur=float(rng.uniform(10, 40)), rdev=[round(float(x), 3) for x in dev], dur=760))
        i += 1
  elif name == "creep":                                     # [4.3] the pod turns about the vertical WHILE THE CAR DRIVES (design 10.1, `creep`)
    i = 0
    items = [("yaw", 2.0, 20.0)] * 4 + [("yaw", 3.0, 20.0)] * 4 + [("yaw", 4.0, 20.0)] * 4 + [("yaw", 3.0, 120.0)] * 4 \
        + [("mixed", (0.5, 0.0, 0.5), 20.0), ("mixed", (0.7, 0.7, 0.0), 20.0)] + [("nolines", 3.0, 20.0)] * 2
    for k, (kind, v, dur_s) in enumerate(items):
      rng = np.random.default_rng(9000 + i)
      sg = 1.0 if rng.random() < 0.5 else -1.0
      if kind == "mixed":                                    # 0.5 / 0.7 / 2.0 deg mixed: roll, pitch and yaw parts
        rdev = [round(sg * v[0], 3), round(v[1], 3), round(2.0 * sg, 3)]
      else:
        rdev = [0.0, 0.0, sg * v]
      prof = "town_nolines" if kind == "nolines" else ("town", "straight", "motorway")[k % 3]
      out.append(dict(id=f"creep-{i:03d}", set="creep", kind=kind, profile=prof, seed=90000 + i, side=SIDES[int(rng.integers(2))], dev=rand_dev(rng),
                      t0=float(rng.uniform(250, 300)), cdur=dur_s, rdev=rdev, angle_true=round(float(np.linalg.norm(rdev)), 3), dur=640 if dur_s < 100 else 720,
                      lines=(kind != "nolines")))
      i += 1
  elif name == "wash":                                       # [4.3] decision 11: 60 s, the car stands or creeps at 0.25 m/s, pushes of up to 1.0 / 2.5 / 5.0 deg
    i = 0
    ends = {"stays": (0.0, 0.0, 0.0), "yaw2": (0.0, 0.0, 2.0), "mixed": (0.3, 0.4, 3.5)}
    for push in (1.0, 2.5, 5.0):
      for en, edev in ends.items():
        for k in range(4):
          rng = np.random.default_rng(10000 + i)
          sg = 1.0 if rng.random() < 0.5 else -1.0
          out.append(dict(id=f"wash-{i:03d}", set="wash", push=push, end=en, end_dev=[round(sg * x, 3) for x in edev], creep=(0.0 if k % 2 == 0 else 0.25),
                          profile=("town", "straight")[(k // 2) % 2], seed=100000 + i, side=SIDES[int(rng.integers(2))], dev=rand_dev(rng),
                          t0=float(rng.uniform(250, 300)), dur=460))
          i += 1
  elif name == "people":                                     # [4.3] a stop of 75 s, three people get in; 10 untouched, 10 with the pod turned 2.5 deg in 3 s
    i = 0
    for variant, n in (("untouched", 10), ("turned", 10)):
      for k in range(n):
        rng = np.random.default_rng(11000 + i)
        sg = 1.0 if rng.random() < 0.5 else -1.0
        t0 = float(rng.uniform(230, 280))
        out.append(dict(id=f"people-{variant}-{i:03d}", set="people", variant=variant, profile=("town", "straight")[k % 2], seed=110000 + i, side=SIDES[int(rng.integers(2))],
                        dev=rand_dev(rng), t0=t0, t_turn=t0 + 12.0 + 15.0 + float(rng.uniform(0, 3.0)), rdev=[0.0, 0.0, 2.5 * sg], dur=640))
        i += 1
  elif name == "signerr":
    i = 0
    for prof, marked, n in (("town", True, 10), ("town_nolines", False, 10), ("slowlane", False, 10)):
      for k in range(n):
        rng = np.random.default_rng(4000 + i)
        out.append(dict(id=f"signerr-{i:03d}", set="signerr", profile=prof, marked=marked, chain=("comma", "pod")[k % 2], seed=40000 + i,
                        side=SIDES[int(rng.integers(2))], dev=rand_dev(rng), dur=240))
        i += 1
    for k in range(10):                                      # form 1 alone: 10 marked town and straight runs with form 2 switched off in the calibrator under test
      rng = np.random.default_rng(4500 + k)
      out.append(dict(id=f"signerr-form1-{k:03d}", set="signerr", profile=("town", "straight")[k % 2], marked=True, chain=("comma", "pod")[(k // 2) % 2],
                      seed=45000 + k, side=SIDES[int(rng.integers(2))], dev=rand_dev(rng), dur=300, form1=True))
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
  inj = inj or ps.Inject()
  if c.get("nodm"):
    inj.device_motion = False
  return ps.Scenario(profile=c["profile"], duration_s=c["dur"], seed=c["seed"], pods=(spec,), inject=inj,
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


def range_returns_to_zero(steps, serial="P0"):
  """number of cameras (0-2) whose trusted range, once above zero, is zero again in some later output step; `steps` = every output
  (res.steps, 4 Hz), not the 1 Hz trace"""
  n = 0
  for k in range(2):
    above = False
    for t, out in steps:
      if out[serial].cameras[k].trustedRangeM > 0:
        above = True
      elif above:
        n += 1
        break
  return n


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
  # range never returns to zero once above it: read at the 4 Hz output rate (the trace is 1 Hz and missed dips under 1 s)
  ret0 = range_returns_to_zero(res.steps)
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
  # design 2.2 / 10.1 [4.2]: q per run and camera = the median over the samples with range > 0 of max(fore-aft / 1.2 m, sideways / 0.5 m)
  q = []
  for k in range(2):
    v = [max(at[k][0] / BAR_FA, at[k][1] / BAR_SD) for t, p, e, at in rows if p.cameras[k].trustedRangeM > 0]
    q.append(round(float(np.median(v)), 3) if v else None)
  d["q_cam"] = q
  d["disturbances"] = len(getattr(cal, "disturbance_log", []))
  d["handling_max_deg"] = round(float(getattr(cal, "handling_max_deg", 0.0)), 3)
  d.update(lib(cal))
  d["disagree_s"] = disagree_s(res)
  d["recal_s"] = recal_s(res)
  d["height_true_m"] = round(0.90 + res.world.pos_err[2], 3)                # the drawn true height of the pod (prior 0.90 m): the q tail is explained by it (design 3.5)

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
  out = clean_metrics(c, res, cal, probe, rows)
  out["nodm"] = bool(c.get("nodm"))                       # the report separates the 20 `nodm` runs from the 120
  out["same_as"] = c.get("same_as")                       # [4.4] the twin with `deviceMotion` (the pair rule of 10.1)
  return out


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
              mount_changed_seen=int(any("mountChanged" in [r.name for r in p.reasons] for t, p, e, at in rows)),
              disturbances=len(getattr(cal, "disturbance_log", [])), s1_max_deg=round(float(getattr(cal, "s1_max_deg", 0.0)), 3),
              handling_max_deg=round(float(getattr(cal, "handling_max_deg", 0.0)), 3), recal_s=recal_s(res), **lib(cal))


def removal_metrics(c, rem, scn, d_extra=None, lanes=True, redo=True):
  """shared by removal and m1.  The reference time t_ref is the moment the pod is trusted to be new again: the M3 event of a handled pod
  (cable in: there is no link-up), else the link-up (design 7.3, 10.1 [4.2])"""
  kind = rem.kind
  cal = make_cal()
  probe = Probe(cal)
  a0, a1 = ps._removal_window(rem)
  t_back = a1 + (0.01 if kind != "cable_in" else 0.0)
  t_redo = t_back + 130.0
  rd = {}

  def hook(t, outs):
    probe(t, outs)
    if redo and t >= t_redo and "t" not in rd:
      rd["t"], rd["moved_before"] = t, len(cal.moved_log)
      cal.redo("mc")

  res = ps.drive(scn, {"P0": cal}, step_hook=hook, lanes=lanes)
  rows = ps.trace(res, "P0", stride=1)
  cal_before = any(p.status.name == "calibrated" for t, p, e, at in rows if t < a0 - 7.0)
  ev = [(t, k) for t, k in cal.moved_log if t >= a0 - 7.0 and (t < t_redo or not redo)]
  tilt = math.hypot(rem.dev_deg[0], rem.dev_deg[1])
  m3 = [t for t, k in ev if k == "M3" and a0 - 0.5 <= t <= a1 + 1.0]
  t_ref = m3[0] if (kind == "cable_in" and m3) else t_back
  d = dict(id=c["id"], set=c["set"], kind=kind, profile=c["profile"], calibrated_before=int(cal_before), t0=a0, t_back=t_back, rdev=list(rem.dev_deg),
           tilt_deg=round(tilt, 3), yaw_deg=abs(rem.dev_deg[2]), moved=len(ev), moved_kinds=",".join(k for _, k in ev),
           latency_from_action=round(ev[0][0] - a0, 2) if ev else None, latency_from_back=round(ev[0][0] - t_back, 2) if ev else None,
           group=c.get("group"), must_catch=int(tilt >= 2.35 and kind != "cable_in"), must_not_catch=int(tilt <= 0.65 and kind != "cable_in"),
           tilt_max=round(cal.tilt_log_max, 3), **lib(cal),
           m3_in_handling=int(bool(m3)), events_in_handling=len([1 for t, k in ev if a0 - 0.5 <= t <= a1 + 12.0]),
           handling_max_deg=round(float(getattr(cal, "handling_max_deg", 0.0)), 3))
  # a link-up that counts / a handling publishes range 0 until side and A1 are fresh
  worst_before_fresh, t_fresh = 0.0, None
  for t, p, e, at in rows:
    if t <= t_ref + 0.3 or (redo and t >= t_redo):
      continue
    if probe.fresh_at.get(int(t)) and t > t_ref + 3.0 and t_fresh is None:
      t_fresh = t
    if t_fresh is None:
      worst_before_fresh = max(worst_before_fresh, max(cm.trustedRangeM for cm in p.cameras))
  d["max_range_before_fresh"] = round(worst_before_fresh, 2)
  d["t_fresh"] = None if t_fresh is None else round(t_fresh - t_ref, 1)
  zs = []
  for t, p, e, at in rows:
    if t_ref < t and (not redo or t < t_redo) and any(cm.trustedRangeM > 0 for cm in p.cameras):
      zs.append(max(abs(float(e[i])) / max(float(p.rpyStd[i]) * DEG, 1e-9) for i in range(3)))
  d["z_max_after"] = round(max(zs), 3) if zs else None
  d["n_range_samples"] = len(zs)
  d["wrong_confirmed"] = int(any(p.sideConfirmed and p.side != c["side"] for t, p, e, at in rows))
  d["status_end"] = rows[-1][1].status.name
  w = [(fa / BAR_FA, sd / BAR_SD) for t, p, e, at in rows if t_ref < t and (not redo or t < t_redo) for cm, (fa, sd) in zip(p.cameras, at) if cm.trustedRangeM > 0]
  d["range_worst_ratio_after"] = round(max((max(x) for x in w), default=0.0), 3)
  d["mount_events_end"] = rows[-1][1].mountEvents
  d["recal_s"] = recal_s(res, t_end=t_redo if redo else None)      # [4.5] the redo window that every removal run ends with is left out
  # [4.5] a counted link-up without a moved event: `recalibrating` in every message from the link-up until `calibrated`, range 0, no mountChanged
  if kind != "cable_in" and not ev:
    seg = []
    for t, out in res.steps:
      if t > t_back + 0.05 and (not redo or t < t_redo):
        seg.append((t, out["P0"]))
        if out["P0"].status.name == "calibrated":
          break
    pre = [x for x in seg if x[1].status.name != "calibrated"]
    d["lu_msgs"] = len(pre)
    d["lu_not_recal"] = sum(1 for t, p in pre if p.status.name not in ("recalibrating", "invalid"))          # [4.6] `invalid` for the mount band is listed, not counted
    d["lu_status_other"] = sorted({p.status.name for t, p in pre if p.status.name not in ("recalibrating", "invalid")})
    inv = [p for t, p in pre if p.status.name == "invalid"]
    d["lu_invalid_msgs"] = len(inv)
    d["lu_invalid"] = [dict(band=int(inv[0].cameras[0].mountBand), rpy_deg=[round(math.degrees(x), 2) for x in inv[0].rpy], rpy_std_deg=[round(math.degrees(x), 2) for x in inv[0].rpyStd])] if inv else []
    d["lu_range_max"] = max((max(cm.trustedRangeM for cm in p.cameras) for t, p in pre), default=0.0)
    d["lu_mount_changed"] = sum(1 for t, p in pre if "mountChanged" in [r.name for r in p.reasons])
    d["lu_reached_calibrated"] = int(len(pre) < len(seg))
  if redo:
    after = [(t, p) for t, p, e, at in rows if t > rd.get("t", 1e9)]
    d["redo_moved"] = len(cal.moved_log) - rd.get("moved_before", 0)
    d["redo_flagged"] = int(any("redoRequested" in [r.name for r in p.reasons] for t, p in after))
    d["redo_first_progress"] = after[0][1].progress if after else None
    d["redo_range0"] = int(all(max(cm.trustedRangeM for cm in p.cameras) == 0.0 for t, p in after[:2]))
    d["redo_recalibrated"] = int(any(p.status.name == "calibrated" for t, p in after))
    d["redo_t_cal"] = next((round(t - rd["t"], 1) for t, p in after if p.status.name == "calibrated"), None)
    d["redo_flag_cleared"] = int(bool(after) and "redoRequested" not in [r.name for r in after[-1][1].reasons])
  if d_extra:
    d.update(d_extra)
  return d


def run_removal(c):
  kind = c["kind"]
  rem = ps.Removal(c["t0"], kind, dur_s=c["rdur"], dev_deg=tuple(c["rdev"]))
  return removal_metrics(c, rem, scenario(c, ps.Inject(removals=(rem,))))


def run_m1(c):
  """IMU and link only; one counted link-up per run, outage 5-30 s beginning at a real stop (the car stands 25 s before it)"""
  var = c["variant"]
  attempt = 0
  while True:                                                # [4.4] a case not `calibrated` 7 s before its outage has no stored reference for M1 to read: redrawn
    cc = dict(c, seed=c["seed"] + 1000 * attempt)            # (seed + 1000, up to 3 times, as `creep` does; the attempt is in the row)
    rem = ps.Removal(cc["t0"], "unplug", dur_s=cc["rdur"], dev_deg=tuple(cc["rdev"]), stand_after_s=(-3.0 if var == "b" else 6.0))
    d = removal_metrics(cc, rem, scenario(cc, ps.Inject(removals=(rem,))), d_extra=dict(variant=var, tilt_true=cc["tilt_true"], attempt=attempt),
                        lanes=False, redo=False)
    if d["calibrated_before"] or attempt >= 3:
      return d
    attempt += 1


def run_gentle(c):
  """a gentle re-seat with the cable in (no lift), the car standing: yaw only, or mixed; fast (3 s) or slow (20 s)"""
  rem = ps.Removal(c["t0"], "cable_in", dev_deg=tuple(c["rdev"]), lift_deg=0.0, reseat_s=c["reseat_s"])
  scn = scenario(c, ps.Inject(removals=(rem,)))
  cal = make_cal()
  probe = Probe(cal)
  res = ps.drive(scn, {"P0": cal}, step_hook=probe)
  rows = ps.trace(res, "P0", stride=1)
  a0, a1 = ps._removal_window(rem)
  ev = [(t, k) for t, k in cal.moved_log if t >= a0 - 7.0]
  before = [r for r in rows if a0 - 20.0 <= r[0] < a0 - 0.5]
  e_before = float(np.median([float(r[2][2]) for r in before])) if before else 0.0
  cal_before = bool(before) and all(r[1].status.name == "calibrated" for r in before[-4:])
  after = [r for r in rows if r[0] > a0]
  st_bad = sum(1 for t, p, e, at in after if p.status.name != "calibrated")
  r_max_seen, zero_after = 0.0, 0
  for t, p, e, at in after:
    r = max(cm.trustedRangeM for cm in p.cameras)
    r_max_seen = max(r_max_seen, r)
    zero_after += int(r == 0.0)
  log = [(t, phi) for t, phi in getattr(cal, "disturbance_log", []) if a0 - 1.0 <= t <= a1 + 8.0]
  zs = [(t, max(abs(float(e[i])) / max(float(p.rpyStd[i]) * DEG, 1e-9) for i in range(3))) for t, p, e, at in after]
  zbad = [t for t, z in zs if z > 3.0]
  yaw_after = [(t, float(e[2])) for t, p, e, at in after if t > a1]
  e_max = max((abs(y) for t, y in yaw_after), default=0.0)
  back = next((t - a1 for t, y in yaw_after if abs(y - e_before) <= 1.0), None)
  fa = max((max(a[0] for a in at) for t, p, e, at in after), default=0.0)
  sd = max((max(a[1] for a in at) for t, p, e, at in after), default=0.0)
  L = lib(cal)
  turns = [x for x in L["turn_log"] if a0 - 1.0 <= x[0] <= a1 + 60.0]
  applied_yaw = sum(abs(x[1]) for x in turns)
  late5 = [abs(y - e_before) for t, p, e, at in after if t > a1 + 5.0 for y in [float(e[2])]]
  sd_before = max((max(a[1] for a, cm in zip(at, p.cameras) if cm.trustedRangeM > 0) for t, p, e, at in before if any(cm.trustedRangeM > 0 for cm in p.cameras)), default=0.0)
  over_bar_s = 0.25 * sum(1 for t, p, e, at in after if any(a[1] > BAR_SD and cm.trustedRangeM > 0 for a, cm in zip(at, p.cameras)))
  return dict(id=c["id"], set="gentle", **L, s2_lag_s=None if not turns else round(turns[0][0] - a1, 2), s2_applied_yaw=round(applied_yaw, 3),
              s2_err_deg=round(abs(applied_yaw - abs(c["rdev"][2])), 3) if turns else None, yaw_dev_after5_max=round(max(late5, default=0.0), 3),
              sd_before_m=round(sd_before, 3), over_bar_s=round(over_bar_s, 2), disagree_s=disagree_s(res), speed=c["speed"], profile=c["profile"], rdev=c["rdev"], angle_true=c["angle_true"], moved=len(ev),
              moved_kinds=",".join(k for _, k in ev), calibrated_before=int(cal_before), status_bad_samples=st_bad, range_zero_samples=zero_after,
              s1_opened=int(bool(log)), s1_phi=round(max((phi for _, phi in log), default=0.0), 3), s1_n=len(log),
              z_max_after=round(max((z for _, z in zs), default=0.0), 3), z_over3_until=round(max(zbad) - a1, 1) if zbad else None,
              yaw_e_before=round(e_before, 3), yaw_e_max_after=round(e_max, 3), yaw_back_within_1deg_s=None if back is None else round(back, 1),
              fa_max_m=round(fa, 3), sd_max_m=round(sd, 3), worst_ratio=round(max(fa / BAR_FA, sd / BAR_SD), 3),
              disturbances_total=len(getattr(cal, "disturbance_log", [])), recal_s=recal_s(res), status_end=rows[-1][1].status.name)


def _calibrated_with_pairs(cal, need_pairs):
  return cal.status == cal.status.__class__.calibrated and (cal.fusion.bp.count >= need_pairs)


def _rows_after(rows, t):
  return [r for r in rows if r[0] > t]


def _yaw_back(rows, t_end, e_before, tol=1.0):
  return next((round(t - t_end, 1) for t, p, e, at in rows if t > t_end and abs(float(e[2]) - e_before) <= tol), None)


def run_creep(c):
  """[4.3] the pod turns about the vertical while the car drives (marked roads, town / straight / motorway).  A run that is not `calibrated` with 3 lane
  pairs before the shift (lines present) is redrawn (another seed offset, up to 4 tries; the attempt is in the row)"""
  attempt = 0
  while True:
    cc = dict(c, seed=c["seed"] + 1000 * attempt)
    cr = ps.Creep(cc["t0"], cc["cdur"], tuple(cc["rdev"]))
    scn = scenario(cc, ps.Inject(creeps=(cr,)), lanes_marked=bool(c["lines"]) if not c["profile"].endswith("nolines") else False)
    cal = make_cal()
    probe = Probe(cal)
    ok = {}

    def hook(t, outs, cal=cal, probe=probe, ok=ok, cc=cc):
      probe(t, outs)
      if "ok" not in ok and t >= cc["t0"] - 0.5:
        ok["ok"] = cal.status.name == "calibrated" and (cal.fusion.bp.count >= 3 or not cc["lines"])

    res = ps.drive(scn, {"P0": cal}, step_hook=hook)
    if ok.get("ok") or attempt >= 3:
      break
    attempt += 1
  rows = ps.trace(res, "P0", stride=1)
  a0, a1 = cc["t0"], cc["t0"] + cc["cdur"]
  before = [r for r in rows if a0 - 20.0 <= r[0] < a0 - 0.5]
  e_before = float(np.median([float(r[2][2]) for r in before])) if before else 0.0
  after = [r for r in rows if r[0] > a0]
  L = lib(cal)
  steps = [x for x in L["turn_log"] if x[0] >= a0 - 1.0]
  dsteps = [x for x in steps if x[2] == "dirstep"]
  yaw_true = abs(cc["rdev"][2])
  zs = [max(abs(float(e[i])) / max(float(p.rpyStd[i]) * DEG, 1e-9) for i in range(3)) for t, p, e, at in after]
  sd_before = max((max(a[1] for a, cm in zip(at, p.cameras) if cm.trustedRangeM > 0) for t, p, e, at in before if any(cm.trustedRangeM > 0 for cm in p.cameras)), default=0.0)
  over_bar_s = 0.25 * sum(1 for t, p, e, at in after if any(a[1] > BAR_SD and cm.trustedRangeM > 0 for a, cm in zip(at, p.cameras)))
  return dict(id=c["id"], set="creep", kind=c["kind"], profile=c["profile"], lines=bool(c["lines"]), rdev=cc["rdev"], cdur=cc["cdur"], attempt=attempt,
              angle_true=c["angle_true"], moved=len(cal.moved_log), moved_kinds=",".join(k for _, k in cal.moved_log), **L,
              status_bad_samples=sum(1 for t, p, e, at in after if p.status.name != "calibrated"), range_zero_samples=sum(1 for t, p, e, at in after if max(cm.trustedRangeM for cm in p.cameras) == 0.0),
              yaw_e_before=round(e_before, 3), yaw_back_within_1deg_s=_yaw_back(rows, a1, e_before), dirstep_err_deg=[round(abs(abs(x[1]) - yaw_true), 3) for x in dsteps],
              z_max_after=round(max(zs, default=0.0), 3), z_over3_s=round(0.25 * sum(1 for z in zs if z > 3.0), 2), sd_before_m=round(sd_before, 3),
              over_bar_s=round(over_bar_s, 2), disagree_s=disagree_s(res), disturbances=len(getattr(cal, "disturbance_log", [])), recal_s=recal_s(res),
              status_end=rows[-1][1].status.name)


def run_wash(c):
  """[4.3] decision 11: a 60 s wash; the car stands or creeps at 0.25 m/s; the pod is pushed about the vertical and ends where stated"""
  w = ps.Wash(c["t0"], 60.0, c["push"], tuple(c["end_dev"]), c["creep"])
  scn = scenario(c, ps.Inject(washes=(w,)))
  cal = make_cal()
  probe = Probe(cal)
  res = ps.drive(scn, {"P0": cal}, step_hook=probe)
  rows = ps.trace(res, "P0", stride=1)
  a0, a1 = c["t0"], c["t0"] + 60.0
  ev = [(t, k) for t, k in cal.moved_log if a0 - 1.0 <= t <= a1 + 20.0]
  t_ref = ev[0][0] if ev else None
  worst_before_fresh, t_fresh = 0.0, None
  if t_ref is not None:
    for t, p, e, at in rows:
      if t <= t_ref + 0.3:
        continue
      if probe.fresh_at.get(int(t)) and t > t_ref + 3.0 and t_fresh is None:
        t_fresh = t
      if t_fresh is None:
        worst_before_fresh = max(worst_before_fresh, max(cm.trustedRangeM for cm in p.cameras))
  zs = [max(abs(float(e[i])) / max(float(p.rpyStd[i]) * DEG, 1e-9) for i in range(3)) for t, p, e, at in rows if t >= a1 + 60.0 and any(cm.trustedRangeM > 0 for cm in p.cameras)]
  t_off = next((t for t, p, e, at in rows if t >= a1 + 5.0 and abs(float(res.world.v[min(int(t * ps.BASE_HZ), res.world.n - 1)])) > 1.0), None)
  t_cal2 = None if t_off is None else next((round(t - t_off, 1) for t, p, e, at in rows if t >= t_off and p.status.name == "calibrated" and max(cm.trustedRangeM for cm in p.cameras) > 0), None)
  L = lib(cal)
  return dict(id=c["id"], set="wash", push=c["push"], end=c["end"], creep=c["creep"], profile=c["profile"], moved=len(ev), moved_kinds=",".join(k for _, k in ev),
              m3=int(any(k == "M3" for _, k in ev)), mount_events_end=rows[-1][1].mountEvents, **L,
              max_range_before_fresh=round(worst_before_fresh, 2), t_fresh=None if (t_fresh is None or t_ref is None) else round(t_fresh - t_ref, 1),
              z_max_60_after=round(max(zs, default=0.0), 3), n_range_samples_after=len(zs), t_drive_off_to_calibrated=t_cal2,
              handling_max_deg=round(float(getattr(cal, "handling_max_deg", 0.0)), 3), recal_s=recal_s(res), status_end=rows[-1][1].status.name,
              wrong_confirmed=int(any(p.sideConfirmed and p.side != c["side"] for t, p, e, at in rows)))


def run_people(c):
  """[4.4] at a stop of 75 s three people get in (the body rolls and pitches, the pod rigid); `turned`: the pod turns 2.5 deg in 3 s meanwhile.
  Measured per run: whether S1 opened and its phi; the time from DRIVING OFF (the first output above 1 m/s after the stop) until the yaw error is back
  within 1.0 deg of its value before the turn; the largest error / sigma on any axis after the turn (and after S1 opened); the seconds beyond the
  sideways bar; yellow seconds"""
  inj = ps.Inject(people=(ps.People(c["t0"]),), creeps=(ps.Creep(c["t_turn"], 3.0, tuple(c["rdev"])),) if c["variant"] == "turned" else ())
  scn = scenario(c, inj)
  cal = make_cal()
  probe = Probe(cal)
  res = ps.drive(scn, {"P0": cal}, step_hook=probe)
  rows = ps.trace(res, "P0", stride=1)
  L = lib(cal)
  t_turn, t_end = c["t_turn"], c["t_turn"] + 3.0
  w = res.world
  vat = lambda t: abs(float(w.v[min(int(t * ps.BASE_HZ), w.n - 1)]))
  t_off = next((t for t, p, e, at in rows if t >= t_end and vat(t) > 1.0), None)           # driving off after the stop
  med = lambda sel: float(np.median(sel)) if sel else 0.0
  e_stop = med([float(e[2]) for t, p, e, at in rows if c["t0"] - 20.0 <= t < c["t0"] - 0.5])           # the yaw error before the stop
  e_turn = med([float(e[2]) for t, p, e, at in rows if t_turn - 10.0 <= t < t_turn - 0.5])           # ... and before the turn
  yaw_back_off = None if t_off is None else next((round(t - t_off, 1) for t, p, e, at in rows if t >= t_off and abs(float(e[2]) - e_turn) <= 1.0), None)
  yaw_back_turn = next((round(t - t_end, 1) for t, p, e, at in rows if t > t_end and abs(float(e[2]) - e_turn) <= 1.0), None)
  log = [(t, phi) for t, phi in getattr(cal, "disturbance_log", []) if t_turn - 1.0 <= t <= t_end + 8.0]
  t_s1 = log[0][0] if log else None
  zf = lambda p, e: max(abs(float(e[i])) / max(float(p.rpyStd[i]) * DEG, 1e-9) for i in range(3))
  z_turn = max((zf(p, e) for t, p, e, at in rows if t > t_turn), default=0.0)
  z_s1 = max((zf(p, e) for t, p, e, at in rows if t_s1 is not None and t >= t_s1), default=0.0) if t_s1 is not None else None
  over_bar_s = 0.25 * sum(1 for t, p, e, at in rows if t > t_turn and any(a[1] > BAR_SD and cm.trustedRangeM > 0 for a, cm in zip(at, p.cameras)))
  return dict(id=c["id"], set="people", variant=c["variant"], profile=c["profile"], moved=len(cal.moved_log), moved_kinds=",".join(k for _, k in cal.moved_log), **L,
              disturbances=len(getattr(cal, "disturbance_log", [])), s1_opened=int(bool(log)), s1_phi=round(max((phi for _, phi in log), default=0.0), 3),
              t_drive_off=None if t_off is None else round(t_off, 1), yaw_e_before_stop=round(e_stop, 3), yaw_e_before_turn=round(e_turn, 3),
              yaw_end_dev_deg=round(abs(float(rows[-1][2][2]) - e_stop), 3), yaw_back_after_drive_off_s=yaw_back_off, yaw_back_after_turn_s=yaw_back_turn,
              z_max_after_turn=round(z_turn, 3), z_max_after_s1=None if z_s1 is None else round(z_s1, 3), over_bar_s=round(over_bar_s, 2),
              disagree_s=disagree_s(res), recal_s=recal_s(res), status_end=rows[-1][1].status.name,
              calibrated_before=int(any(p.status.name == "calibrated" for t, p, e, at in rows if t < c["t0"])))


def signerr_lever(c):
  """[4.4] the TRUE lever arm x part (pod x minus comma x, m) of a signerr case: a function of the seed (the report uses it for rows of an older harness)"""
  scn = scenario(c, ps.Inject(shared_sign_error=c["chain"] == "comma", pod_sign_error=c["chain"] == "pod"))
  w = ps.World(scn)
  return float(w.pod_position(scn.pods[0])[0] - w.comma_pos[0])


def run_signerr(c):
  inj = ps.Inject(shared_sign_error=c["chain"] == "comma", pod_sign_error=c["chain"] == "pod")
  scn = scenario(c, inj)
  cal = make_cal(lever_enabled=False) if c.get("form1") else make_cal()
  res = ps.drive(scn, {"P0": cal})
  rows = ps.trace(res, "P0", stride=4)
  w = res.world
  lever_x = float(w.pod_position(scn.pods[0])[0] - w.comma_pos[0])         # [4.4] the TRUE lever arm's x part (the 120 s rule is judged where it is at least 0.6 m)
  t_move = float(w.t[int(np.argmax(np.abs(w.v) > 0.5))])
  t_contra = first(rows, lambda p: "sideContradicted" in [r.name for r in p.reasons])
  p_end = rows[-1][1]
  return dict(id=c["id"], set="signerr", form1=int(bool(c.get("form1"))), profile=c["profile"], chain=c["chain"], confirmed_ever=int(any(p.sideConfirmed for t, p, e, at in rows)),
              calibrated_ever=int(any(p.status.name == "calibrated" for t, p, e, at in rows)), t_move=round(t_move, 1), t_contra=t_contra,
              contra_after_move=None if t_contra is None else round(t_contra - t_move, 1), status_end=p_end.status.name, side_end=p_end.side,
              reasons_end="|".join(r.name for r in p_end.reasons), max_range=round(max(cm.trustedRangeM for t, p, e, at in rows for cm in p.cameras), 2),
              moved=len(cal.moved_log), lever_x_m=round(lever_x, 3))


def run_knock(c):
  """design 10.1 [4.4], rules (1)-(7) of the knock row: no event / calibrated / range never zero; tilt applied within 5.0 s; error / sigma <= 3 from 0.75 s
  after the knock, yellow or not; the range outside the pending 5 s (yellow: against rule (2) of 2.2 for the true yaw error + 0.5 deg; not yellow: against the
  range before); yellow seconds (split moving / standing); B keeps the pitch (the scatter term read from the library); the ring replacement closed by count"""
  from openpilot.starpilot.sidepod.podcal import budget
  inj = ps.Inject(knocks=tuple((k[0], tuple(k[1])) for k in c["knocks"]))
  scn = scenario(c, inj)
  cal = make_cal()
  probe = Probe(cal)
  detect_t, applied_t, base_n, closed_t, big_seen = {}, {}, {}, {}, {}
  pend, bscat, bpc, resid_k = {}, {}, {}, {}
  tks = [k[0] for k in c["knocks"]]

  def hook(t, outs):
    probe(t, outs)
    key = round(t * 4)
    pend[key] = float(cal.fusion.pending_tilt)
    resid_k[key] = resid_deg(cal)                               # [4.5] "pending" includes a slew residual above 0
    est = cal.est
    bscat[key] = float(est.b_scatter_deg) if est is not None else 0.0
    bpc[key] = int(cal.fusion.bp.count)
    big = bool(any(getattr(cal.fusion, "kn_big", {}).values()))
    for k in tks:
      if t < k:
        base_n[k] = cal.stats.get("tiltApplied", 0)
      elif k not in applied_t and cal.stats.get("tiltApplied", 0) > base_n.get(k, 0):
        applied_t[k] = t                                        # the tilt was APPLIED (A3: 0.5 s bin + 2 s window + 2 s hold + the 4 Hz step)
      if t >= k and k not in detect_t and cal.fusion.pending_tilt > 0:
        detect_t[k] = t                                         # the first bin in which the tilt change is SEEN (its sigma carries it from here)
      if k in applied_t and big:
        big_seen[k] = True
      if k in applied_t and k not in closed_t and big_seen.get(k) and not big:
        closed_t[k] = t                                         # the ring replacement of the knock is closed (by count)

  res = ps.drive(scn, {"P0": cal}, step_hook=hook)
  rows = ps.trace(res, "P0", stride=1)
  w = res.world
  out = dict(id=c["id"], set="knock", profile=c["profile"], moved=len(cal.moved_log), tilt_max=round(cal.tilt_log_max, 3), knocks=[], **lib(cal))
  t_first = c["knocks"][0][0]
  after_all = [r for r in rows if r[0] >= t_first - 5.0]
  out["status_bad_samples"] = sum(1 for t, p, e, at in after_all if p.status.name != "calibrated")           # rule (1)
  out["range_zero_samples"] = sum(1 for t, p, e, at in after_all if max(cm.trustedRangeM for cm in p.cameras) == 0.0)
  out["recal_s"] = recal_s(res)
  open_ = lambda p: any(r.name == "sourcesDisagree" for r in p.reasons)                    # yellow: a ring disagreement is open (a measured step)
  rng_of = lambda p: max(cm.trustedRangeM for cm in p.cameras)
  for n, (tk, d) in enumerate(c["knocks"]):
    t_end = c["knocks"][n + 1][0] - 1.0 if n + 1 < len(c["knocks"]) else tk + 240.0
    m_tilt = math.hypot(d[0], d[1])
    before = [r for r in rows if r[0] < tk - 0.5][-1]
    pb = before[1]
    r_before = rng_of(pb)
    sig_b = dict(roll=float(pb.rpyStd[0]), pitch=float(pb.rpyStd[1]), yaw=float(pb.rpyStd[2]), height=float(pb.positionStd[2]), x=float(pb.positionStd[0]),
                 y=float(pb.positionStd[1]))                                               # the sigmas BEFORE the knock (rule (4b))
    t_app = applied_t[tk] - tk if tk in applied_t else None
    t_det = detect_t.get(tk, tk + 5.0)
    win = [r for r in rows if tk <= r[0] <= min(tk + 240.0, t_end)]                        # the window of the range and yellow rules
    pend_s = lambda t: pend.get(round(t * 4), 0.0)
    pend_f = lambda t: pend_s(t) > 0.0 or resid_k.get(round(t * 4), 0.0) > 1e-4         # [4.5] pending: a tilt seen and not applied yet, or a slew residual
    # rule (3): error / sigma <= 3 on every axis at every sample from 0.75 s after the knock (yellow or not)
    zf = lambda p, e: max(abs(float(e[i])) / max(float(p.rpyStd[i]) * DEG, 1e-9) for i in range(3))
    z_all = max((zf(p, e) for t, p, e, at in rows if tk + 0.75 <= t <= min(tk + 120.0, t_end)), default=0.0)
    # rule (4): range
    clear = [(t, rng_of(p)) for t, p, e, at in win if not pend_f(t) and not open_(p) and t >= tk + 0.5]
    pend_win = [rng_of(p) for t, p, e, at in win if pend_f(t)]
    drop_clear = r_before - min((r for _, r in clear), default=r_before)                    # (c): outside yellow and pending
    ylw = []                                                                                # (b): yellow and not pending
    for t, p, e, at in win:
      if not pend_f(t) and open_(p) and t >= tk + 0.5:
        r2 = budget.trusted_range(sig_b, dict(roll=0.0, pitch=0.0, yaw=(abs(float(e[2])) + 0.5) * D))
        ylw.append((t, rng_of(p), min(r_before, r2) - 0.5))
    ylw_short = max((lo - r for _, r, lo in ylw), default=-99.0)                           # > 0: the range was below the allowed floor by this much
    ylw_s = round(0.25 * sum(1 for t, p, e, at in win if open_(p)), 2)                      # rule (5): yellow seconds after this knock
    mv, sd_ = yellow_split(res, tk, min(tk + 240.0, t_end))
    dis_last = max((t for t, p, e, at in win if open_(p)), default=None)
    # rule (6): B keeps the pitch: with 3 or more pairs in B's ring, at every sample after the application that is not yellow
    pit = []
    if applied_t.get(tk) is not None:
      for t, p, e, at in rows:
        if applied_t[tk] <= t <= min(tk + 120.0, t_end) and not open_(p) and bpc.get(round(t * 4), 0) >= 3:
          k4 = round(t * 4)
          nn = bpc[k4]
          s_ = max(bscat.get(k4, 0.0), 0.3)
          bound = math.hypot(math.hypot(math.hypot(0.5, s_ / math.sqrt(nn)), pend_s(t) / D), resid_k.get(k4, 0.0)) + 0.005       # [4.5] and the slew residual
          pit.append(float(p.rpyStd[1]) * DEG - bound)
    out["knocks"].append(dict(tk=round(tk, 1), tilt=round(m_tilt, 3), yaw=round(abs(d[2]), 3), t_applied=None if t_app is None else round(t_app, 2),
                              range_before=round(r_before, 2), drop_clear=round(drop_clear, 2), n_clear=len(clear), range_min_pending=round(min(pend_win, default=r_before), 2),
                              ylw_short_m=round(ylw_short, 2), n_ylw_nopend=len(ylw), z_all=round(z_all, 3), t_detected=round(t_det - tk, 2),
                              pairs_before=int(probe.pairs_at.get(int(before[0]), 0)), pitch_excess=round(max(pit), 3) if pit else None, n_pitch=len(pit),
                              t_closed=round(closed_t[tk] - tk, 1) if tk in closed_t else None, dis_s=ylw_s, dis_moving_s=mv, dis_standing_s=sd_,
                              dis_last=None if dis_last is None else round(dis_last - tk, 1)))
  return out


def pull_away(w, a_min=2.0, hold=3.0, rest_s=1.5):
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
  rows = ps.trace(res, "P0", stride=1)                          # the 4 Hz output itself (design 10.1: R4b sampled 1 Hz)
  t2 = pull_away(res.world)
  yaw_first2 = None
  if t2 is not None:                                           # deg/s, largest 0.5 s mean in the first 2 s (the gate of 6.2 is 10)
    seg = res.world.om[int(t2 * ps.BASE_HZ):int((t2 + 2.0) * ps.BASE_HZ)]
    yaw_first2 = round(float(max((abs(float(np.mean(x))) for x in np.array_split(seg, 4) if len(x)), default=0.0) * DEG), 2)
  t_dec = first(rows, lambda p: p.side != "unknown")
  t_conf = first(rows, lambda p: p.sideConfirmed)
  p_end = rows[-1][1]
  wrong = int(any(p.side not in ("unknown", c["side"]) for t, p, e, at in rows))
  wrong_conf = int(any(p.sideConfirmed and p.side != c["side"] for t, p, e, at in rows))
  return dict(id=c["id"], set="side", profile=c["profile"], t_first_pull=None if t2 is None else round(t2, 1), yaw_first2_dps=yaw_first2, t_decided=t_dec,
              decided_lag=None if (t2 is None or t_dec is None) else round(t_dec - t2, 1), wrong=wrong, wrong_confirmed=wrong_conf, t_confirmed=t_conf,
              not_mounted=int(any("notMounted" in [r.name for r in p.reasons] for t, p, e, at in rows)), side_end=p_end.side)


RUNNERS = dict(clean=run_clean, imu=run_imu, removal=run_removal, m1=run_m1, gentle=run_gentle, creep=run_creep, wash=run_wash, people=run_people,
               signerr=run_signerr, knock=run_knock, side=run_side)


def work(c):
  t0 = time.time()
  drives = []
  orig_drive = ps.drive

  def drive_probe(scn, calibrators, step_hook=None, **kw):
    hook = _ResidHook(calibrators, step_hook)
    res = orig_drive(scn, calibrators, step_hook=hook, **kw)
    drives.append((res, hook.resid, hook.nr))
    return res
  if os.environ.get("MC_NOSLEW") == "1":                        # [4.6] the paired runs: the same seeds without the slew
    from openpilot.starpilot.sidepod.podcal import facade as _facade
    _facade.SLEW_DEG = 1e3
  try:
    ps.drive = drive_probe
    try:
      d = RUNNERS[c["set"]](c)
    finally:
      ps.drive = orig_drive
    if drives:                                                  # [4.5] the published rotation of EVERY run of EVERY set (the worst of its drives)
      pr = [pub_rot(r, rs, nr) for r, rs, nr in drives]
      d.update(max(pr, key=lambda x: x["pub_max_deg"]))
      d["rng_series"] = "|".join(x["rng_series"] for x in pr)      # one piece per drive of the run (creep and m1 drive more than once), in order
      d["pub_viol"] = sum(x["pub_viol"] for x in pr)
      d["resid_s"] = round(sum(x["resid_s"] for x in pr), 2)
      d["resid_lower_s"] = round(sum(x["resid_lower_s"] for x in pr), 2)
      d["slew_cost_s"] = round(sum(x["slew_cost_s"] for x in pr), 2)
      d["slew_cost_max_m"] = max(x["slew_cost_max_m"] for x in pr)
      if os.environ.get("MC_SERIES") != "1" or c["set"] in ("side", "imu"):
        d.pop("rng_series", None)                              # the per-message range, kept only for the paired runs (design 10.1 [4.6])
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
