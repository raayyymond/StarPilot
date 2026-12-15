"""Design test T1 / T3 for the pod-height estimator (podcal/height.py, section 16 revision 4.11): replay of the 103 recorded sequences.

    python3 height_replay.py base                       -> build the base observations (detections associated to the tracks of record), cache
    python3 height_replay.py run  [--draws N] [--out DIR]   -> T1 table + CSV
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
from openpilot.starpilot.sidepod.podcal import rot  # noqa: E402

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
  """HRecords per pod for the observations `mask`, seen by pods with the TRUE state `truth` (dict: dh, att deg, pe (x, y), lam (7), sv)"""
  recs = []
  E = rot.from_rotvec(np.array(truth["att"]) * D2R)
  Rr = rot.from_rotvec(np.array(truth["lam"][4:7]))
  for pi, cfg in enumerate(cfgs):
    g = cfg.pod
    m = mask & (base["side"] == g.side)
    gx, gy = base["gx"][m], base["gy"][m] * g.side
    d = np.stack([gx - (g.xy[0] + truth["pe"][0]), gy - (g.xy[1] + truth["pe"][1]), np.full(len(gx), -(H.H_NOMINAL_M + truth["dh"]))], 1)
    d /= np.linalg.norm(d, axis=1)[:, None]
    d = d @ E @ g.R_pub
    cam = (d[:, 0] < 0).astype(int)
    ray = np.empty_like(d)
    cl = [H.CameraLens(A) for A in g.axes]
    for c in (0, 1):
      mm = cam == c
      if mm.any():
        dd = d[mm] @ Rr if c == 1 else d[mm]
        ray[mm] = cl[c].distort(dd, truth["lam"][2 * c], truth["lam"][2 * c + 1])
    recs.append(H.HRecords(base["t"][m], np.full(m.sum(), pi), cam, base["trk"][m], ray, base["v"][m] * (1 + truth["sv"]), base["w"][m]))
  return recs


def robust_sd(a):
  return 1.4826 * float(np.median(np.abs(a - np.median(a)))) if len(a) else float("nan")


def make_cfgs(lens_deg, speed_std):
  return [H.HConfig(pod=H.PodGeom(side=s, xy=(POD[0], POD[1]), lens_cov=H.lens_prior_cov(lens_deg)), speed_std=speed_std, pod_index=i)
          for i, s in enumerate((1, -1))]


def run(args):
  base = load_base(base_path(args.source), source=args.source)
  pool = pickle.load(open(POOL, "rb"))["pools"]["end of drive (lane lines, no lines, stop-and-go)"]
  rng = np.random.default_rng(4411)
  nseq = int(base["seq"].max()) + 1
  total_min = base["dur"].sum() / 60
  wins = ((8, 6, "1 min"), (37, 3, "5 min"), (nseq, 1, "13.6 min"))
  lens_deg = args.lens
  rows = []
  t0 = time.time()
  levels = [(0.003, DHS)] + [(0.01, (0.0, -0.34)), (0.025, (0.0, -0.34))]
  for sv_sig, dhs in levels:
    cfgs = make_cfgs(lens_deg, sv_sig)
    Lc = np.linalg.cholesky(H.lens_prior_cov(lens_deg))
    ests = [H.HeightEstimator(c) for c in cfgs]
    for dh in dhs:
      for di in range(args.draws):
        p = pool[int(rng.integers(0, len(pool)))]
        truth = dict(dh=dh, att=list(p["att"]), pe=(p["pos_err"][0], p["pos_err"][1]), lam=Lc @ rng.standard_normal(7), sv=sv_sig * float(rng.standard_normal()))
        for ns, reps, wname in wins:
          for _ in range(reps):
            sub = np.sort(rng.choice(nseq, ns, replace=False)) if ns < nseq else np.arange(nseq)
            mask = np.isin(base["seq"], sub)
            minutes = base["dur"][sub].sum() / 60
            for pi, rec in enumerate(rays_for(base, mask, truth, cfgs)):
              r = ests[pi].solve(rec)
              h_true = H.H_NOMINAL_M + dh
              pub = H.published_sigma(r.sigma_stat, sv_sig, honesty=1.6, load=0.02)
              rows.append(dict(sv_sigma=sv_sig, dh=dh, window=wname, minutes=round(minutes, 2), pod=pi, draw=di, estimate=r.height if r.n_stretches else float("nan"),
                               err_cm=100 * (r.height - h_true) if r.n_stretches else float("nan"), stored=r.n_stretches, tracks=r.n_tracks,
                               share=r.accepted_share, valid=int(r.valid), sigma_total_cm=100 * r.sigma_total, sigma_pub_cm=100 * pub,
                               below_2sig=int(r.n_stretches > 0 and h_true < r.height - 2 * pub), reason=r.reason))
        print("sv %.3f dh %+.2f draw %d  (%.0f s)" % (sv_sig, dh, di, time.time() - t0), flush=True)
  os.makedirs(args.out, exist_ok=True)
  sfx = "" if args.source == "dets" else "_" + args.source
  with open(os.path.join(args.out, "t1_replay%s.csv" % sfx), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
  write_tables(rows, args, total_min)


def write_tables(rows, args, total_min):
  lines = ["# T1 replay of the 103 recorded sequences (%.1f min), estimator revision 4.11 / HF1" % total_min, "",
           "PandaSet roof cameras (pinhole), the dataset's own speed; the pod geometry is applied by calculation (see height_replay.py header).",
           "Lens errors drawn in angle space from the factory-record covariance (%.2f deg at 50 deg off axis), mounting rotation / position errors from the" % args.lens,
           "Monte-Carlo pool, speed scale drawn from the prior sigma of its row.  Error = estimate - true height, cm (+ = pod read HIGH = dangerous).",
           "'got' = share of pod-stretches with at least one stored stretch.  sigma_pub = the 16.5 formula (honesty 1.6, load 2 cm).", ""]
  hdr = "| speed sigma | dh (m) | window | n | got | bias | robust sd | sd | 95 % |err| | valid | median sigma_total | median sigma_pub | truth < est - 2 sigma_pub |"
  lines += [hdr, "|" + "---|" * 13]
  keys = sorted({(r["sv_sigma"], r["dh"], r["window"]) for r in rows}, key=lambda k: (k[0], -k[1], ("1 min", "5 min", "13.6 min").index(k[2])))
  for sv, dh, wn in keys:
    rr = [r for r in rows if (r["sv_sigma"], r["dh"], r["window"]) == (sv, dh, wn)]
    e = np.array([r["err_cm"] for r in rr])
    ok = np.isfinite(e)
    ee = e[ok]
    if ok.sum() < 3:
      lines.append("| %.1f %% | %+.2f | %s | %d | %.0f %% | - | - | - | - | %.0f %% | - | - | - |" % (100 * sv, dh, wn, len(rr), 100 * ok.mean(), 100 * np.mean([r["valid"] for r in rr])))
      continue
    lines.append("| %.1f %% | %+.2f | %s | %d | %.0f %% | %+.2f | %.2f | %.2f | %.2f | %.0f %% | %.1f | %.1f | %d of %d |" % (
        100 * sv, dh, wn, len(rr), 100 * ok.mean(), ee.mean(), robust_sd(ee), ee.std(), np.percentile(np.abs(ee), 95), 100 * np.mean([r["valid"] for r in rr]),
        np.median([r["sigma_total_cm"] for r in rr if np.isfinite(r["err_cm"])]), np.median([r["sigma_pub_cm"] for r in rr if np.isfinite(r["err_cm"])]),
        sum(r["below_2sig"] for r in rr), ok.sum()))
  lines += ["", "Reference (design 16.1, estimate, one pod, factory lens 0.05 deg, speed 0.2 %, with the own-speed factor 2.4): about 8 / 4.5 / 2.5 cm robust sd at 1 / 5 / 20 min;",
            "T1 bars: bias within 1.0 cm; 5 min robust sd 3.0 cm, 13.6 min 2.0 cm; pods -0.26 / -0.34 m: 95 % within 6 cm at 13.6 min.",
            "Old 4.9 prototype (displaced tracker positions, no lens or speed states): about 9 cm heavy-tailed / 4-5.5 / 3-4 cm plus a 4.5 cm offset (the simulator's lens mismatch)."]
  sfx = "" if args.source == "dets" else "_" + args.source
  open(os.path.join(args.out, "t1_replay%s.md" % sfx), "w").write("\n".join(lines) + "\n")
  print("\n".join(lines))


def t3(args):
  """T3 emulated: the same sequences, the same true mounting, the association re-run with the height in force wrong by -0.34 m (positions of
  tracks and detections scaled 0.56 / 0.90 about the pod) and with the rotation wrong by 2 deg: how far does the estimate move?"""
  pool = pickle.load(open(POOL, "rb"))["pools"]["end of drive (lane lines, no lines, stop-and-go)"]
  rng = np.random.default_rng(4412)
  cfgs = make_cfgs(args.lens, 0.003)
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
  ap.add_argument("--draws", type=int, default=10)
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
