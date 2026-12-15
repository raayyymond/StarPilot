"""Replay of the recorded sequences against the pod-height estimator (podcal/height.py, section 16 revision 4.13).  Since 16.13 ruling 8 it is a
RATE-AND-GATE test, not a height test (every height bar of 16.12 is withdrawn: the estimator measures how far objects MOVE, and the recorded
detections are PandaSet roof-camera positions turned into pod rays by calculation, so their height information is not a pod's).  It reports, per pod:
the stored-stretch RATE per hour at the real track densities and speeds (bar: >= 10 per hour and pod on the recorded town set [P]); the gates on real
traffic (share of tracks held, the free own speed, the reasons stretches are not stored, the ego-speed context); the per-track ratio statistics at
the true height (median and robust sd of the ratio s: 1 at the right height); and T3 (re-association under a wrong calibration in force).
The rays are built with the SIMULATOR's independent projection (tests/podcal_height_sim.py), not the estimator's helpers.

    python3 height_replay.py base                       -> build the base observations (detections associated to the tracks of record), cache
    python3 height_replay.py run  [--draws N] [--nseq K] [--out DIR]   -> rate-and-gate table + CSV (K: first K sequences, the val sequences come first)
    python3 height_replay.py t3   [--draws N] [--out DIR]   -> T3 (association re-run under a wrong calibration in force), emulated

WHAT THIS IS, AND IS NOT.  The tracks and detections are the research twin's output on PandaSet (roof pinhole cameras, the dataset's own
speed), NOT a pod fisheye at 0.9 m.  The pod geometry (0.9 m, cameras 45 / 135 deg, 30 deg down) is applied by calculation: every associated
detection's footprint point (saved ground position of the detection) is turned into the ray a pod at the TRUE height (0.9 + dh) with the drawn
mounting rotation / position error (Monte-Carlo pool of rv_review_experiments/pcd44/zp_pool.pkl) and the drawn angle-space lens error would
have seen.  The saved data hold detection GROUND positions and tracker states, not per-detection rays: the rays are rebuilt from the detection
positions (read-only), and the association detection -> track is MY greedy nearest-neighbour (3.5 m, same class) because the tracker's own
association is not saved: package HF2 must record it.  PandaSet-derived only; no Argoverse.  The research code is only read."""
import argparse
import csv
import math
import os
import pickle
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, *[".."] * 5)))
from openpilot.starpilot.sidepod.podcal import height as H  # noqa: E402
from openpilot.starpilot.sidepod.tests import podcal_height_sim as S  # noqa: E402

RES = "/home/dudei/projects/rv_review_experiments/tke/twin/npu/results/bevtrack/"
POOL = "/home/dudei/projects/rv_review_experiments/pcd44/zp_pool.pkl"
OUT = "/home/dudei/projects/rv_review_experiments/hf1"
POD = (1.15, 1.0)
GATE = 3.5
D2R = math.pi / 180
DHS = (0.0, 0.10, -0.10, -0.26, -0.34)


def associate(rr, scale=1.0, rot_deg=0.0, source="dets"):
  """per frame: greedy nearest detection (same class, within GATE) for every vehicle track.  scale / rot_deg: the calibration in force of the
  (emulated) tracker, applied to both positions about the pod point before the gate (T3).  source "tracks": the tracker's own filtered
  position of every vehicle track (what the 4.9 prototype and the design's measured 0.047 per track used), no association."""
  out = []
  c, s = math.cos(rot_deg * D2R), math.sin(rot_deg * D2R)
  if source == "tracks":
    for k, rc in enumerate(rr):
      for o in rc["outs"]:
        if o["cls"] in (0, 1):
          p = o["rect"][:2] if (o.get("rect") is not None and not o.get("rect_withheld", False)) else o["x"][:2]
          out.append((k, o["id"], float(p[0]), float(p[1])))
    return out
  for k, rc in enumerate(rr):
    dets = [d for d in rc["dets"] if d[3] in (0, 1)]
    if not dets or not rc["outs"]:
      continue
    dp = np.array([[d[0], d[1]] for d in dets])
    pairs = []
    for o in rc["outs"]:
      if o["cls"] not in (0, 1):
        continue
      p = np.array(o["rect"][:2] if (o.get("rect") is not None and not o.get("rect_withheld", False)) else o["x"][:2], float)
      sd = 1.0 if p[1] > 0 else -1.0
      pod = np.array([POD[0], sd * POD[1]])
      a, b = (p - pod), (dp - pod)
      a, b = scale * a, scale * b
      if rot_deg:
        a, b = a @ np.array([[c, s], [-s, c]]), b @ np.array([[c, s], [-s, c]])
      dist = np.hypot(*(b - a).T)
      for j in range(len(dets)):
        if dist[j] < GATE and dets[j][3] == o["cls"]:
          pairs.append((dist[j], o["id"], j))
    pairs.sort()
    used_t, used_d = set(), set()
    for dist, tid, j in pairs:
      if tid in used_t or j in used_d:
        continue
      used_t.add(tid)
      used_d.add(j)
      out.append((k, tid, dets[j][0], dets[j][1]))
  return out


def build_base(scale=1.0, rot_deg=0.0, source="dets"):
  """-> dict of arrays over associated detections: seq, t (stitched timeline), track uid, side, gx, gy (V frame), speed, yaw, plus per-seq duration"""
  cols = {k: [] for k in ("seq", "t", "trk", "side", "gx", "gy", "v", "w")}
  dur = []
  off, nseq = 0.0, 0
  for name in ("val", "train93"):
    recs = pickle.load(open(RES + "sys2_%s_lv_r5.pkl" % name, "rb"))
    for seq in sorted(recs):
      rr = recs[seq]
      t = np.array([rc["t"] for rc in rr]) - rr[0]["t"] + off
      ass = associate(rr, scale, rot_deg, source)
      by = {}
      for k, tid, gx, gy in ass:
        by.setdefault(tid, []).append((k, gx, gy))
      for tid, lst in by.items():
        side = 1.0 if np.median([a[2] for a in lst]) > 0 else -1.0
        for k, gx, gy in lst:
          cols["seq"].append(nseq)
          cols["t"].append(t[k])
          cols["trk"].append(nseq * 100000 + tid)
          cols["side"].append(side)
          cols["gx"].append(gx)
          cols["gy"].append(gy)
          cols["v"].append(float(rr[k]["ego_v"][0]))
          cols["w"].append(float(rr[k]["yaw_rate"]))
      dur.append(float(t[-1] - t[0]))
      off = t[-1] + 1.0
      nseq += 1
  b = {k: np.array(v) for k, v in cols.items()}
  b["dur"] = np.array(dur)
  return b


def load_base(path, **kw):
  """cached base observations; `path` carries the source name when it is not the default"""
  if os.path.exists(path) and (not kw or set(kw) == {"source"}):
    z = np.load(path)
    return {k: z[k] for k in z.files}
  b = build_base(**kw)
  if not kw or set(kw) == {"source"}:
    np.savez(path, **b)
  return b


def base_path(source):
  return os.path.join(OUT, "base.npz" if source == "dets" else "base_%s.npz" % source)


def rays_for(base, mask, truth, cfgs):
  """HRecords per pod for the observations `mask`, seen by pods with the TRUE state `truth` (dict: dh, att deg, pe (x, y), lam (7), sv); the
  projection is the simulator's, written independently of the estimator"""
  recs = []
  a = np.array(truth["att"]) * D2R
  E = S._rvec(a)
  Rr = S._rvec(np.array(truth["lam"][4:7]))
  for pi, cfg in enumerate(cfgs):
    g = cfg.pod
    m = mask & (base["side"] == g.side)
    gx, gy = base["gx"][m], base["gy"][m] * g.side
    d = np.stack([gx - (g.xy[0] + truth["pe"][0]), gy - (g.xy[1] + truth["pe"][1]), np.full(len(gx), -(H.H_NOMINAL_M + truth["dh"]))], 1)
    d /= np.linalg.norm(d, axis=1)[:, None]
    d = d @ E @ g.R_pub
    cam = (d[:, 0] < 0).astype(int)
    ray = np.empty_like(d)
    for c in (0, 1):
      mm = cam == c
      if mm.any():
        dd = d[mm] @ Rr if c == 1 else d[mm]
        ray[mm] = S._distort(g.axes[c], dd, truth["lam"][2 * c], truth["lam"][2 * c + 1])
    recs.append(H.HRecords(base["t"][m], np.full(m.sum(), pi), cam, base["trk"][m], ray, base["v"][m] * (1 + truth["sv"]), base["w"][m]))
  return recs


def robust_sd(a):
  return 1.4826 * float(np.median(np.abs(a - np.median(a)))) if len(a) else float("nan")


def make_cfgs(speed_std):
  """one estimator per pod; the mounting rotation in force = the nominal one (0), the factory lens record = no correction"""
  return [H.HConfig(pod=H.PodGeom(side=s, xy=(POD[0], POD[1])), speed_std=speed_std, pod_index=i) for i, s in enumerate((1, -1))]


def subset(base, nseq):
  """the first nseq sequences (the 34 val sequences come first in the stitched timeline)"""
  if nseq is None or nseq >= int(base["seq"].max()) + 1:
    return base
  m = base["seq"] < nseq
  out = {k: v[m] for k, v in base.items() if k != "dur"}
  out["dur"] = base["dur"][:nseq]
  return out


def ratio_stats(est, rec):
  """per-track ratio s at the NOMINAL height (1 at the right height up to the own-speed term): n tracks, median, robust sd"""
  d = est._prep(rec, est.cfg.rpy)
  if d is None:
    return 0, float("nan"), float("nan")
  x = est.mean[:1].copy()
  c = est._select(x, d, 1.0)
  if c.ntr < 6:
    return int(c.ntr), float("nan"), float("nan")
  s, _g = est._sg(x, d, c)
  return int(c.ntr), float(np.median(s)), robust_sd(s)


def run(args):
  base = subset(load_base(base_path(args.source), source=args.source), args.nseq)
  pool = pickle.load(open(POOL, "rb"))["pools"]["end of drive (lane lines, no lines, stop-and-go)"]
  rng = np.random.default_rng(4412)
  nseq = int(base["seq"].max()) + 1
  total_min = base["dur"].sum() / 60
  sv_sig = 0.003
  cfgs = make_cfgs(sv_sig)
  ests = [H.HeightEstimator(c) for c in cfgs]
  Lc = np.linalg.cholesky(H.lens_prior_cov(args.lens))
  rows = []
  t0 = time.time()
  for dh in DHS:
    cases = [("clean", dict(dh=dh, att=[0.0, 0.0, 0.0], pe=(0.0, 0.0), lam=np.zeros(7), sv=0.0))]
    for di in range(args.draws):
      p = pool[int(rng.integers(0, len(pool)))]
      cases.append(("pool", dict(dh=dh, att=list(p["att"]), pe=(p["pos_err"][0], p["pos_err"][1]), lam=Lc @ rng.standard_normal(7), sv=sv_sig * float(rng.standard_normal()))))
    for kind, truth in cases:
      mask = np.ones(len(base["t"]), bool)
      for pi, rec in enumerate(rays_for(base, mask, truth, cfgs)):
        est = ests[pi]
        eqs = [est.fit_stretch(part) for part in est.split_stretches(rec)]
        r = est.result(eqs)
        reasons = {}
        for e in eqs:
          reasons[e.reason or "stored"] = reasons.get(e.reason or "stored", 0) + 1
        ntr, smed, ssd = ratio_stats(est, rec)
        st = [e for e in eqs if e.stored]
        rows.append(dict(kind=kind, dh=dh, pod=pi, minutes=total_min, stretches=len(eqs), stored=len(st), held_back=r.n_held_back,
                         rate_per_h=len(st) / (total_min / 60.0), tracks=ntr, ratio_median=smed, ratio_sd=ssd,
                         share_held=float(np.mean([e.accepted_share for e in eqs])) if eqs else float("nan"),
                         q_free_med=float(np.median([e.q_free for e in eqs])) if eqs else float("nan"),
                         q_free_absmax=float(np.max([abs(e.q_free) for e in eqs])) if eqs else float("nan"),
                         l_centroid=float(np.mean([e.l_centroid for e in eqs])) if eqs else float("nan"), v_mean=float(np.mean([e.v_mean for e in eqs])) if eqs else float("nan"),
                         valid=int(r.valid), reasons=";".join("%s:%d" % kv for kv in sorted(reasons.items()))))
    print("dh %+.2f (%.0f s)" % (dh, time.time() - t0), flush=True)
  os.makedirs(args.out, exist_ok=True)
  sfx = "" if args.source == "dets" else "_" + args.source
  with open(os.path.join(args.out, "regression%s.csv" % sfx), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
  write_tables(rows, args, total_min, nseq)


def write_tables(rows, args, total_min, nseq):
  lines = ["# Replay rate-and-gate, estimator revision 4.13 / HF1: first %d of the recorded sequences (%.1f min)" % (nseq, total_min), "",
           "PandaSet roof cameras (pinhole), the dataset's own speed; the pod geometry is applied by calculation (see height_replay.py header).",
           "NO height bar: the recorded detections carry no pod height information (16.13 ruling 8).  What is tested: the RATE of stored stretches per hour",
           "and pod, the gates on real traffic and the per-track ratio at the true height.  'clean': no injected error; 'pool': injected rotation / lens / speed error.", ""]
  lines += ["| case | dh (m) | pod | n | stretches | stored (median) | rate per hour (median) | held back | tracks | ratio median | ratio robust sd | share held | free q median | free q max abs | centroid l (m) | mean speed | reasons (first) |",
            "|" + "---|" * 17]
  keys = sorted({(r["kind"], r["dh"], r["pod"]) for r in rows}, key=lambda k: (k[0], -k[1], k[2]))
  for kind, dh, pod in keys:
    rr = [r for r in rows if (r["kind"], r["dh"], r["pod"]) == (kind, dh, pod)]
    med = lambda k: float(np.nanmedian([r[k] for r in rr]))
    lines.append("| %s | %+.2f | %d | %d | %d | %d | %.1f | %d | %d | %.3f | %.3f | %.2f | %+.2f | %.2f | %.2f | %.1f | %s |" % (
        kind, dh, pod, len(rr), med("stretches"), med("stored"), med("rate_per_h"), med("held_back"), med("tracks"), med("ratio_median"), med("ratio_sd"),
        med("share_held"), med("q_free_med"), med("q_free_absmax"), med("l_centroid"), med("v_mean"), rr[0]["reasons"]))
  worst = {pod: min(r["rate_per_h"] for r in rows if r["pod"] == pod) for pod in (0, 1)}
  clean = {pod: float(np.median([r["rate_per_h"] for r in rows if r["pod"] == pod and r["kind"] == "clean"])) for pod in (0, 1)}
  lines += ["", "Rate bar (16.13 ruling 8, [P]): at least 10 stored stretches per hour and pod on the recorded town set.  Median clean rate per pod: left %.1f, right %.1f"
            " per hour; the lowest case %.1f / %.1f -> %s." % (clean[0], clean[1], worst[0], worst[1],
                                                                "PASS" if min(clean.values()) >= 10 else "FAIL (see reasons)"),
            "The recorded set is %.1f minutes of 8-second clips stitched together: a stretch needs 60 s and 25 tracks, so the rate is an extrapolation." % total_min]
  sfx = "" if args.source == "dets" else "_" + args.source
  open(os.path.join(args.out, "regression%s.md" % sfx), "w").write("\n".join(lines) + "\n")
  print("\n".join(lines))


def t3(args):
  """T3 emulated: the same sequences, the same true mounting, the association re-run with the height in force wrong by -0.34 m (positions of
  tracks and detections scaled 0.56 / 0.90 about the pod) and with the rotation wrong by 2 deg: how far does the estimate move?"""
  pool = pickle.load(open(POOL, "rb"))["pools"]["end of drive (lane lines, no lines, stop-and-go)"]
  rng = np.random.default_rng(4412)
  cfgs = make_cfgs(0.003)
  est = [H.HeightEstimator(c) for c in cfgs]
  Lc = np.linalg.cholesky(H.lens_prior_cov(args.lens))
  variants = {"true calibration in force": dict(), "height in force -0.34 m": dict(scale=0.56 / 0.90), "rotation in force 2 deg": dict(rot_deg=2.0),
              "both": dict(scale=0.56 / 0.90, rot_deg=2.0)}
  bases = {k: build_base(source=args.source, **v) for k, v in variants.items()}
  nobs = {k: int(len(b["t"])) for k, b in bases.items()}
  diffs = {k: [] for k in variants if k != "true calibration in force"}
  for di in range(args.draws):
    p = pool[int(rng.integers(0, len(pool)))]
    truth = dict(dh=-0.10, att=list(p["att"]), pe=(p["pos_err"][0], p["pos_err"][1]), lam=Lc @ rng.standard_normal(7), sv=0.003 * float(rng.standard_normal()))
    h = {}
    for k, b in bases.items():
      mask = np.ones(len(b["t"]), bool)
      h[k] = [est[pi].solve(rec).height for pi, rec in enumerate(rays_for(b, mask, truth, cfgs))]
    for k in diffs:
      diffs[k] += [100 * (h[k][pi] - h["true calibration in force"][pi]) for pi in range(2)]
    print("draw", di, flush=True)
  lines = ["# T3 (emulated) re-association under a wrong calibration in force; full 13.6 min, %d draws, 2 pods" % args.draws, "",
           "The recorded tracker output cannot be re-run: the association detection -> track is redone with the positions scaled / rotated about the pod",
           "before the 3.5 m gate. The real T3 (tracker re-run, detection windows too) is package HF2's.", "",
           "| calibration in force | associated detections | change of the estimate, cm: median | robust sd | max |"
           , "|---|---|---|---|---|"]
  for k, d in diffs.items():
    d = np.array(d)
    lines.append("| %s | %d | %+.2f | %.2f | %.2f |" % (k, nobs[k], np.nanmedian(d), robust_sd(d[np.isfinite(d)]), np.nanmax(np.abs(d))))
  lines.append("| true calibration in force | %d | - | - | - |" % nobs["true calibration in force"])
  lines += ["", "Bar (design T3): under 1 cm."]
  sfx = "" if args.source == "dets" else "_" + args.source
  open(os.path.join(args.out, "t3_feedback%s.md" % sfx), "w").write("\n".join(lines) + "\n")
  print("\n".join(lines))


if __name__ == "__main__":
  ap = argparse.ArgumentParser()
  ap.add_argument("cmd", choices=["base", "run", "t3"])
  ap.add_argument("--draws", type=int, default=2, help="pool-drawn error cases per injected height (plus one clean case)")
  ap.add_argument("--nseq", type=int, default=None, help="first K sequences only (the 34 val sequences come first)")
  ap.add_argument("--halves", action="store_true", help="also fit each half of the sequences alone (T1b)")
  ap.add_argument("--lens", type=float, default=0.05, help="ray-angle sigma at 50 deg off axis, deg (factory record 0.05, none 0.3)")
  ap.add_argument("--out", default=OUT)
  ap.add_argument("--source", default="dets", choices=["dets", "tracks"], help="rays from the saved detections (design) or the tracker's filtered positions (4.9 prototype)")
  a = ap.parse_args()
  if a.cmd == "base":
    b = load_base(base_path(a.source), source=a.source)
    print("sequences", int(b["seq"].max()) + 1, "minutes %.1f" % (b["dur"].sum() / 60), "associated detections", len(b["t"]), "tracks", len(np.unique(b["trk"])))
  elif a.cmd == "run":
    run(a)
  else:
    t3(a)
