"""The inspector's commands as plain functions returning JSON-ready dicts. The CLI and the Galaxy endpoints both call
exactly these, so a page and an agent always see the same numbers."""
import csv
import io
import json
import os
from collections import OrderedDict, defaultdict

import numpy as np

from openpilot.starpilot.sidepod.podinspect.analyze import BIN_NS, CONVERTED, STAGES, SYNC_SENTINEL, Analysis, jitter, qstats
from openpilot.starpilot.sidepod.podinspect.store import (CAMS, KIND_NAMES, SCHEMA_VERSION, TIME_FLAG_NAMES, InspectError, _log_file, cam_name, cam_of,
                                                       LEGACY_NOTE, has_pod_data, list_routes, load_segment, log_root, pod_root, positions,
                                                       route_t0, select, uncalibrated_terms)

DEFAULT_LIMIT = 1000
FINDING_COMMANDS = ("summary", "streams", "sync", "usb")
STREAM_CODES = {"frame": ("frame_id_gap",), "det": ("missing_detections",), "lane": ("missing_lanes",),
                "video": ("au_seq_gap", "video_not_written", "video_never_written", "video_start_late", "video_end_late", "video_before_start_inside"), "imu": ("batch_seq_gap", "tick_discontinuity")}
def _zone_geometry():
  """the zone the tracker uses for the generic car (podcal.car.zone_config: ONE definition, vehicle frame, origin on the rear-axle centre)"""
  from openpilot.starpilot.sidepod.podcal import car as car_mod
  z = car_mod.zone_config(car_mod.priors(car_mod.load(), "", float("nan")))
  return {"ego_front": z.ego_front, "ego_rear": z.ego_rear, "ego_half_width": z.ego_half_width, "lat_min": z.lat_min, "lat_max": z.lat_max,
          "bsz_behind": z.bsz_behind, "note": "the generic car's zone of starpilot/sidepod/podcal/car.py zone_config (the recorded car's own may differ)"}


ZONE_GEOMETRY = _zone_geometry()


def _doc(command, **kw):
  return {"schema_version": SCHEMA_VERSION, "command": command, **kw}


def _bounded(items, limit):
  items = list(items)
  return items[:limit] if limit else items


_ACACHE = OrderedDict()


def analysis(sel):
  key = sel.signature()
  if key not in _ACACHE:
    _ACACHE[key] = Analysis(sel)
    while len(_ACACHE) > 4:
      _ACACHE.popitem(last=False)
  _ACACHE.move_to_end(key)
  return _ACACHE[key]


def _finding_view(a, f):
  out = dict(f)
  if out["cam"] is not None:
    side = a.pods[out["pod"]].side if out["pod"] in a.pods else "unassigned"
    out["camera"] = cam_name(side, out["cam"], a.positions)
  return out


def _pod_label(a, slot):
  p = a.pods.get(slot)
  return {"pod": slot, "side": p.side if p else "unassigned", "serial": (p.info.get("serial") if p else None)}


# ---- routes -----------------------------------------------------------------------------------------------------

_HEALTH = OrderedDict()    # route signature -> (per-segment health, finding count, duration): a route is analysed once
HEALTH_CACHE = 256


def _route_health(name, root):
  sel = select(name, root)
  key = sel.signature()
  if key not in _HEALTH:
    a = analysis(sel)
    t_first = min(i["t_first"] or 1 << 62 for i in a.seg_info.values())
    _HEALTH[key] = ({h["segment"]: h for h in a.segment_health()}, len(a.events),
                    round((max(i["t_last"] or 0 for i in a.seg_info.values()) - t_first) / 1e9, 3))
    while len(_HEALTH) > HEALTH_CACHE:
      _HEALTH.popitem(last=False)
  _HEALTH.move_to_end(key)
  return _HEALTH[key]


def cmd_routes(root=None, route=None, health=False, limit=20, all_routes=False, health_budget=None):
  """health_budget: at most this many routes that are not in the health cache are analysed in this call (None: all, the CLI).
  The others are listed with `health_pending: true` and fill in on a later call, so one request never analyses a whole disk."""
  root = log_root(root)
  routes = list_routes(root, pod_root())

  def newest(name):
    return max(os.stat(d).st_mtime for d in routes[name].values())
  out = []
  for name in sorted(routes, key=newest, reverse=True):
    if route and name != route:
      continue
    if limit and len(out) >= limit:
      break
    segs, cams = [], set()
    for s, d in sorted(routes[name].items()):
      log = _log_file(d)
      video = sorted(c for c in CAMS if any(os.path.isfile(os.path.join(d, f"pod_{c}.{e}")) for e in ("hevc", "h264")))
      cams.update(video)
      segs.append({"segment": s, "log": os.path.basename(log) if log else None, "video": video})
    first_log = next((_log_file(routes[name][s["segment"]]) for s in segs if s["log"]), None)
    podlog = routes[name].layout == "podlog"
    pod_data = podlog or bool(first_log and has_pod_data(first_log))
    if not pod_data and not (all_routes or route):
      continue
    entry = {"route": name, "segment_count": len(segs), "pod_data": pod_data, "cameras": sorted(cams), "segments": segs,
             "layout": "podlog" if podlog else "legacy" if pod_data else None}
    if entry["layout"] == "legacy":
      entry["notes"] = [LEGACY_NOTE]
    if health and pod_data:
      try:
        cached = select(name, root).signature() in _HEALTH
      except InspectError as e:    # e.g. a pod tree that is not this route's: listed with its reason, never a crash of the listing
        entry["error"] = {"code": e.code, "message": e.message}
        out.append(entry)
        continue
      if cached or health_budget is None or health_budget > 0:
        if not cached and health_budget is not None:
          health_budget -= 1
        by_seg, n_findings, duration = _route_health(name, root)
        for s in segs:
          h = by_seg.get(s["segment"])
          if h:
            s.update(health=h["health"], counts=h["counts"])
        entry["findings"], entry["duration_s"] = n_findings, duration
      else:
        entry["health_pending"] = True
    out.append(entry)
  return _doc("routes", root=root, routes=out, truncated=bool(limit and len(out) >= limit))


# ---- summary / streams ------------------------------------------------------------------------------------------

def _stream_doc(a, s, limit, full=False):
  dur = sum(t1 - t0 for t0, t1 in s.presence) / 1e9   # time the stream was present (gaps of silence excluded)
  d = {"pod": s.pod, "side": s.side, "kind": KIND_NAMES[s.kind], "cam": cam_name(s.side, s.cam, a.positions) if s.cam >= 0 else None,
       "cam_index": s.cam, "count": s.count, "rate_hz": round((s.count - len(s.presence)) / dur, 3) if dur else None,
       "lost": dict(s.lost), "unconverted": s.unconverted,
       "unconverted_before_first_lock": s.unconverted_prelock}   # information: no clock model yet, expected
  if s.kind == "video":           # not written before the camera's recording started (preStart): reported, not a loss
    d["before_start"] = s.before_start
    # the pre-start units by place (windows: analyze.VIDEO_START_WINDOW_S before the first written unit, VIDEO_END_WINDOW_S after the last):
    # written = units in a file; head / tail / inside = pre-start units before the first written / after the last / between; *_s = their span
    d["written"] = s.n_written
    d["before_start_head"], d["before_start_tail"], d["before_start_inside"] = s.pre_head, s.pre_tail, s.pre_mid
    d["before_start_head_s"], d["before_start_tail_s"] = round(s.pre_head_s, 3), round(s.pre_tail_s, 3)
  if s.kind in ("det", "lane"):   # outputs the pod dropped by design (a newer frame replaced the waiting input); `lost.missing` is what that does not explain
    seen = s.count + s.missing_raw
    d["replaced_by_design"] = {"count": s.replaced, "share": round(s.replaced / seen, 5) if seen else 0.0, "counter": s.counter}
  if not full:
    return d
  d.update(t_first=a.rel(s.t_first), t_last=a.rel(s.t_last), sync_states=dict(s.sync_counts),
           # timeFlags of every stamped message kind (frame, detections, lanes, video, imu): how many messages carry each bit
           time_flags={(TIME_FLAG_NAMES[i] if i < len(TIME_FLAG_NAMES) else f"bit{i}"): n for i, n in sorted(s.tflag_counts.items())},
           latency_ms={k: q for k in STAGES if (q := qstats(s.lat[k])) is not None} if s.lat else {},
           jitter={"sof_period" if s.kind != "imu" else "int_period": jitter(s.sof_d), "rx_period": jitter(s.rx_d)},
           presence=[[a.rel(t0), a.rel(t1)] for t0, t1 in _bounded(s.presence, limit)], presence_segments=len(s.presence))
  if s.kind == "video":
    d.update(bytes=s.bytes, keyframes=s.keyframes, bitrate_kbps=round(s.bytes * 8 / 1e3 / dur, 1) if dur else None)
  if s.kind == "frame":
    d["flagged_missing_before"] = s.flagged
  codes = STREAM_CODES[s.kind]
  d["loss_events"] = [{"code": e["code"], "t": None if e.get("untimed") else a.rel(e["t"]), "segment": e["seg"], "count": e["n"],
                       **({"note": f"{e['n']} of {e['of']} not separable in time"} if e.get("untimed") else {}),
                       **{k: v for k, v in e.items() if k in ("after", "first_frame_id", "frame_id", "ticks", "expected")}}
                      for e in a.events if e["pod"] == s.pod and e["code"] in codes and
                      (e["cam"] == (s.cam if s.cam >= 0 else -1) or (s.kind == "imu" and e["cam"] in (-1, None)))][:limit or None]
  return d


def cmd_summary(spec, root=None, limit=DEFAULT_LIMIT):
  sel = select(spec, root)
  a = analysis(sel)
  t_first = min((i["t_first"] for i in a.seg_info.values() if i["t_first"]), default=a.t0)
  pods = []
  for slot, p in sorted(a.pods.items()):
    total = sum(p.shares.values()) or 1
    streams = [_stream_doc(a, s, limit) for s in a.streams.values() if s.pod == slot]
    pods.append({**_pod_label(a, slot), "name": p.info.get("name"), "sw_version": p.info.get("swVersion"),
                 "proto_version": p.info.get("protoVersion"), "hw_rev": p.info.get("hwRev"), "boot_count": p.info.get("bootCount"),
                 "calibration_present": p.info.get("calibrationPresent"), "sessions": p.sessions, "link_ups": p.link_ups,
                 "cameras": p.cameras, "states": [{"state": s, "t0": a.rel(t0), "t1": a.rel(t1)} for s, t0, t1 in _bounded(p.states, limit)],
                 "state_share": {k: round(v / total, 4) for k, v in p.shares.items()},
                 "sync_max_bound_us": round(p.max_bound / 1e3, 1) if p.rows_connected > p.rows_unconverted else None,
                 "sync_rows_unconverted_share": round(p.rows_unconverted / p.rows_after_lock, 4) if p.rows_after_lock else None,   # link-state rows (not data messages) that are not locked / holdover after their pod session's first lock, share of the rows after it
                 "link_map_counters": dict(p.map_counts) or None,   # readings thrown out / conversions refused / receive times missing (newer recordings)
                 "first_lock_s": None if p.first_lock is None else a.rel(p.first_lock),
                 "unconverted_before_first_lock": sum(x.unconverted_prelock for x in a.streams.values() if x.pod == slot), "loss_online": dict(p.loss_total), "temperature": a.temperature(slot, limit), "streams": streams})
  findings = [_finding_view(a, f) for f in a.findings()]
  return _doc("summary", route=sel.route, layout=sel.layout, notes=sel.notes, segments=sel.segs, t0_ns=a.t0, duration_s=round((a.t_end - t_first) / 1e9, 3),
              segment_health=a.segment_health(), pods=pods, findings=_bounded(findings, limit), n_findings=len(findings),
              truncated=len(findings) > limit > 0)


def _series(a, s, nbins):
  """Latency (total, glass to comma) and arrival jitter binned over the stream's time span, for plots."""
  if not s.t_first or s.t_last <= s.t_first:
    return None
  width = (s.t_last - s.t_first) / nbins
  out = {"t0": a.rel(s.t_first), "bin_s": round(width / 1e9, 6), "total_p50_ms": [None] * nbins, "total_max_ms": [None] * nbins,
         "jitter_max_us": [None] * nbins}
  if len(s.tot_t):
    v = np.frombuffer(s.lat["total"], dtype=np.float64) / 1e6
    b = np.minimum(((np.frombuffer(s.tot_t) - s.t_first) // width).astype(int), nbins - 1)
    for i in np.unique(b):
      out["total_p50_ms"][i] = round(float(np.median(v[b == i])), 4)
      out["total_max_ms"][i] = round(float(v[b == i].max()), 4)
  if len(s.rx_d) > 2:
    d = np.frombuffer(s.rx_d, dtype=np.float64)
    nominal = float(np.median(d))
    keep = d < 1.5 * nominal
    dev = np.abs(d - nominal) / 1e3
    b = np.minimum(((np.frombuffer(s.jit_t) - s.t_first) // width).astype(int), nbins - 1)
    for i in np.unique(b[keep]):
      out["jitter_max_us"][i] = round(float(dev[keep & (b == i)].max()), 1)
  return out


def cmd_streams(spec, root=None, pod=None, cam=None, stream=None, limit=DEFAULT_LIMIT, series=0):
  sel = select(spec, root)
  a = analysis(sel)
  if cam is not None and cam not in CAMS:
    raise InspectError("bad_camera", f"camera must be one of {', '.join(CAMS)}")
  names = {v: k for k, v in KIND_NAMES.items()}
  if stream is not None and stream not in names:
    raise InspectError("bad_stream", f"stream must be one of {', '.join(names)}")
  out = []
  for s in a.streams.values():
    if pod is not None and s.pod != pod:
      continue
    if cam is not None and (s.cam < 0 or cam_name(s.side, s.cam, a.positions) != cam):
      continue
    if stream is not None and s.kind != names[stream]:
      continue
    d = _stream_doc(a, s, limit, full=True)
    if series:
      d["series"] = _series(a, s, series)
    out.append(d)
  findings = [_finding_view(a, f) for f in a.findings()
              if (pod is None or f["pod"] == pod)]
  return _doc("streams", route=sel.route, segments=sel.segs, t0_ns=a.t0, streams=out, findings=_bounded(findings, limit),
              n_findings=len(findings))


# ---- sync -------------------------------------------------------------------------------------------------------

def _fit(x, y):
  """Line through the per-bin upper envelope: least squares, then one-sided clipping of bins that are far below it
  (a bin whose every message was delayed). Returns (slope ns/s, value at mean x, mean x, rms, n) or None."""
  if len(x) < 4:
    return None
  xm, ym = x.mean(), y.mean()
  keep = np.ones(len(x), bool)
  for _ in range(2):
    k = np.polyfit(x[keep] - xm, y[keep] - ym, 1)
    res = (y - ym) - (k[0] * (x - xm) + k[1])
    s = max(1.4826 * np.median(np.abs(res[keep] - np.median(res[keep]))), 2_000.0)
    keep = res > -4 * s
    if keep.sum() < 4:
      return None
  return float(k[0]), float(k[1] + ym), float(xm), float(np.sqrt(np.mean(res[keep] ** 2))), int(keep.sum())


def cmd_sync(spec, root=None, window_s=10.0, limit=DEFAULT_LIMIT):
  sel = select(spec, root)
  a = analysis(sel)
  pods = []
  for slot, p in sorted(a.pods.items()):
    rows = [r for r in p.series if r[1] != "init"]   # init rows carry no model yet
    if not rows:
      continue
    # statistics of bound / sigma / drift over the rows that have a model: locked or holdover, and a bound that is not the sentinel
    good_rows = [r for r in rows if r[1] in CONVERTED and r[5] != SYNC_SENTINEL]
    unconverted_share = round(1 - len(good_rows) / len(rows), 4)
    st = defaultdict(float)
    for r0, r1 in zip(p.series, p.series[1:]):
      st[r0[1]] += min(r1[0] - r0[0], 2e9)
    tot = sum(st.values()) or 1
    bound = np.array([r[5] for r in good_rows], float)
    sigma = np.array([r[6] for r in good_rows], float)
    drift = np.array([r[3] for r in good_rows], float)
    # bins of raw up-samples -> refit
    # ONE clock: the live estimate runs on the comma's raw monotonic link clock, and so do the estimator's own recorded up-sample bins
    # (podLinkState.sync.bins), so the refit uses those when the recording has them. The receive stamps of the messages are CLOCK_BOOTTIME,
    # whose rate the system corrects (about 19 ppm against the link clock on the real comma): a refit on them disagrees with the live
    # estimate by that rate, which is no sync error. They are the fallback for a recording without bins.
    raw = bool(p.rbins)
    bins = p.rbins if raw else p.bins
    ks = sorted(bins)
    xs = np.array([(k * BIN_NS + BIN_NS // 2 - a.t0) / 1e9 for k in ks])
    ys = np.array([bins[k][0] for k in ks], float)
    ses = np.array([bins[k][2] for k in ks])
    good = np.array([bins[k][1] >= 2 for k in ks], bool) if ks else np.zeros(0, bool)
    sessions = []
    for si, sid in enumerate(p.sessions):
      m = (ses == si) & good
      f = _fit(xs[m], ys[m]) if m.any() else None
      srows = [r for r in rows if r[7] == si]
      if f and srows:
        slope, y_mid, xm, rms, n = f
        r0 = srows[0]
        online0 = r0[2] + r0[3] * 1e-9 * (a.t0 - r0[4])
        sessions.append({"session": sid, "bins": n, "drift_ppb": round(slope, 1), "offset_ns_at_route_t0": int(round(y_mid - slope * xm)),
                         "residual_rms_ns": round(rms, 1), "online_drift_ppb_mean": round(float(np.mean([r[3] for r in srows])), 1),
                         "online_offset_ns_at_route_t0": int(online0)})
    series, diffs, exts = [], [], []
    prev = None
    # a row's own time: in the link clock (its estimate's reference time) when the refit is in that clock, else the log time
    when = (lambda r: r[4] or r[0]) if raw else (lambda r: r[0])
    first_online = rows[0][2] + rows[0][3] * 1e-9 * (when(rows[0]) - rows[0][4])
    for r in rows:
      xt = (when(r) - a.t0) / 1e9
      online = r[2] + r[3] * 1e-9 * (when(r) - r[4])
      lo, hi = np.searchsorted(xs, xt - window_s), np.searchsorted(xs, xt + window_s)
      m = (ses[lo:hi] == r[7]) & good[lo:hi]
      f = _fit(xs[lo:hi][m], ys[lo:hi][m]) if m.sum() >= 6 else None
      diff = None
      if f:
        fv = f[1] + f[0] * (xt - f[2])
        diff = fv - online
        diffs.append((xt, diff, r[1]))
        # the live estimate as a reader of a stamp between two state rows sees it: the PREVIOUS row's line, extrapolated to this row's time
        if prev is not None and prev[7] == r[7] and prev[1] != "init" and when(r) != prev[4]:
          exts.append(fv - (prev[2] + prev[3] * 1e-9 * (when(r) - prev[4])))
      prev = r
      series.append({"t": round(xt, 3), "state": r[1], "offset_us": round((online - first_online) / 1e3, 2),
                     "bound_us": round(r[5] / 1e3, 1) if r[5] != SYNC_SENTINEL else None, "sigma_us": round(r[6] / 1e3, 1),
                     "refit_minus_online_us": None if diff is None else round(diff / 1e3, 2)})
    refit = {"window_s": window_s, "sessions": sessions, "bins": len(ks),
             "clock": "link clock (the estimator's recorded bins: the clock of the live estimate)" if raw else
             "receive stamps (CLOCK_BOOTTIME: its rate differs from the live estimate's clock by the system's correction; no bins recorded)"}
    if diffs:
      d = np.array([x[1] for x in diffs])
      c = d - np.median(d)
      refit["diff_vs_online"] = {
        "n": len(d), "median_us": round(float(np.median(d)) / 1e3, 2),
        "note": ("the median is the part the up-samples cannot see (half the minimum delay difference, asymmetry); the rest is the estimate's error"
                 if raw else "FALLBACK, not a sync error: these up-samples are receive stamps on CLOCK_BOOTTIME, the estimate runs on the link clock, so "
                 "the numbers include the rate difference between the comma's two clocks (about 19 ppm on the real comma); the median is the part the "
                 "up-samples cannot see (asymmetry)"),
        "limits": "this check compares the live estimate with the up-samples the estimator itself used: it cannot catch stamp errors, link asymmetry "
                  "or the map from the link clock to CLOCK_BOOTTIME (the clock the messages are published in)",
        "centred_rms_us": round(float(np.sqrt(np.mean(c ** 2))) / 1e3, 2), "centred_max_abs_us": round(float(np.abs(c).max()) / 1e3, 2),
        "centred_p95_abs_us": round(float(np.percentile(np.abs(c), 95)) / 1e3, 2)}
      if exts:   # at the reference time (above) the estimate is checked where it is exact; between rows it is extrapolated with its own drift
        e = np.array(exts) - np.median(d)
        refit["diff_vs_online"]["extrapolated"] = {"n": len(e), "centred_rms_us": round(float(np.sqrt(np.mean(e ** 2))) / 1e3, 2),
                                                  "centred_max_abs_us": round(float(np.abs(e).max()) / 1e3, 2),
                                                  "note": "previous state row's line extrapolated to the next row's time, minus the refit, centred on the same median"}
      by_state = defaultdict(list)
      for (_, dv, state) in diffs:
        by_state[state].append(abs(dv - float(np.median(d))))
      refit["diff_vs_online"]["centred_max_abs_us_by_state"] = {k: round(max(v) / 1e3, 2) for k, v in by_state.items()}
    step = max(1, len(series) // limit) if limit else 1
    def spread(x, scale=1e3, digits=1):
      return {"min": round(x.min() / scale, digits), "p50": round(float(np.median(x)) / scale, digits), "max": round(x.max() / scale, digits)} if len(x) else None
    pods.append({**_pod_label(a, slot), "online": {
      "state_share": {k: round(v / tot, 4) for k, v in st.items()}, "unconverted_share": unconverted_share,
      "bound_us": spread(bound), "sigma_us": spread(sigma),
      "drift_ppb": {"min": round(drift.min(), 1), "max": round(drift.max(), 1), "mean": round(float(drift.mean()), 1)} if len(drift) else None,
      "holdover_episodes": [{"t": a.rel(e["t"]), "duration_s": e.get("duration_s")} for e in a.events
                            if e["pod"] == slot and e["code"] == "sync_holdover"]},
      "refit": refit, "series": series[::step]})
  codes = ("sync_holdover", "sync_lost", "sync_step")
  findings = [_finding_view(a, f) for f in a.findings() if f["code"] in codes]
  return _doc("sync", route=sel.route, segments=sel.segs, t0_ns=a.t0, pods=pods, findings=findings, n_findings=len(findings))


# ---- tracks -----------------------------------------------------------------------------------------------------

def _zone(z, rel):
  z = z or {}
  return {"state": z.get("state", "unknown"), "probability": round(z.get("probability", 0.0), 4), "reason": z.get("reason", "none"),
          "verdict_t": rel(z["verdictTimeNs"]) if z.get("verdictTimeNs") else None,
          "occupying_ids": z.get("occupyingIds", []), "since": rel(z["sinceNs"]) if z.get("sinceNs") else None}


def _track_row(tr):
  """one published track.  With delay compensation x, y, heading are predicted to validTimeNs; `comp` (dx, dy, dpsi) is what the prediction added, so
  x_meas, y_meas, heading_meas = published minus comp is where the filter held the car at measTimeNs (what a camera frame of that time shows)."""
  comp = [float(v) for v in tr.get("comp", [])]
  has = len(comp) == 3
  return {"id": tr.get("id", 0), "comp": [round(v, 4) for v in comp],
          "x_meas": round(tr.get("x", 0.0) - (comp[0] if has else 0.0), 3), "y_meas": round(tr.get("y", 0.0) - (comp[1] if has else 0.0), 3),
          "heading_meas": round(tr.get("heading", 0.0) - (comp[2] if has else 0.0), 4), "x": round(tr.get("x", 0.0), 3), "y": round(tr.get("y", 0.0), 3),
          "heading": round(tr.get("heading", 0.0), 4), "length": round(tr.get("length", 0.0), 3),
          "width": round(tr.get("width", 0.0), 3), "speed": round(tr.get("speed", 0.0), 3),
          "existence": round(tr.get("existence", 0.0), 3), "flags": tr.get("flags", 0), "seen_by_mask": tr.get("seenByMask", 0),
          "nearest": [round(tr.get("nearestX", 0.0), 3), round(tr.get("nearestY", 0.0), 3)],
          "class_probs": [round(p, 3) for p in tr.get("classProbs", [])]}


def _timing(h):
  """the tracker's window rule as podTracks reports it (POD_TRACKER_TIMING.md A.6): budget in use, frame parts refused late (all,
  and detection parts per camera, index side*2+cam), cameras flagged late over the last 2 s, cycles / frames dropped for overload."""
  return {"budget_ms": round(h.get("reorderDelayMs", 0.0), 1), "refused_late": h.get("refusedLate", 0),
          "refused_late_by_camera": list(h.get("refusedLateByCamera", [])), "late_camera_mask": h.get("lateCameraMask", 0),
          "dropped_cycles": h.get("droppedCycles", 0), "dropped_frames": h.get("droppedFrames", 0)}


def iter_tracks(sel, t0=None, t1=None, side=None, lanes=False):
  base = route_t0(sel)
  lo = base + int(t0 * 1e9) if t0 is not None else 0
  hi = base + int(t1 * 1e9) if t1 is not None else 1 << 63
  rel = lambda ns: round((ns - base) / 1e9, 6)   # noqa: E731
  for seg in sel.segs:
    d = load_segment(sel, seg)
    if d.t_first is None or d.t_last < lo or d.t_first > hi + 2_000_000_000:
      continue
    for r in d.rows:
      if r["k"] != "tracks":
        continue
      t_valid = r.get("validTimeNs") or r["t"]
      t = r.get("measTimeNs") or t_valid           # the time of the measurements (what frames are compared with); old messages: the valid time
      if t < lo or t > hi:
        continue
      trs = [tr for tr in r.get("tracks", []) if side is None or (tr.get("y", 0) > 0) == (side == "left")]
      rec = {"t": rel(t), "valid_t": rel(t_valid), "compensated": bool(r.get("measTimeNs")), "zones": {s: _zone(r.get(s), rel) for s in ("left", "right") if side in (None, s)},
             "tracks": [_track_row(tr) for tr in trs], "health": r.get("health", {}), "timing": _timing(r.get("health", {}))}
      if lanes:
        rec["lanes"] = {"stations_m": [round(x, 2) for x in r.get("laneStationsM", [])],
                        "boundaries": [{"id": b.get("id", 0), "kind": b.get("kind", "lane"), "existence": round(b.get("existence", 0), 3),
                                        "y": [None if v != v else round(v, 3) for v in b.get("y", [])]}
                                       for b in r.get("laneBoundaries", [])]}
      yield rec


def cmd_tracks(spec, root=None, t0=None, t1=None, side=None, limit=DEFAULT_LIMIT, lanes=False):
  if side not in (None, "left", "right"):
    raise InspectError("bad_side", "side must be left or right")
  sel = select(spec, root)
  recs = []
  for rec in iter_tracks(sel, t0, t1, side, lanes):
    recs.append(rec)
    if limit and len(recs) >= limit:
      break
  return _doc("tracks", route=sel.route, segments=sel.segs, t0_ns=route_t0(sel), records=recs, zone_geometry=ZONE_GEOMETRY,
              truncated=bool(limit and len(recs) >= limit))


def tracks_csv(doc):
  buf = io.StringIO()
  w = csv.writer(buf)
  w.writerow(["t", "left_zone", "right_zone", "id", "x", "y", "heading", "length", "width", "speed", "existence", "flags"])
  for r in doc["records"]:
    zl, zr = r["zones"].get("left", {}).get("state", ""), r["zones"].get("right", {}).get("state", "")
    for tr in r["tracks"] or [None]:
      w.writerow([r["t"], zl, zr] + ([tr["id"], tr["x"], tr["y"], tr["heading"], tr["length"], tr["width"], tr["speed"],
                                      tr["existence"], tr["flags"]] if tr else [""] * 9))
  return buf.getvalue()


# ---- export -----------------------------------------------------------------------------------------------------

EXPORT_COLUMNS = ["segment", "pod", "side", "cam", "frame_id", "epoch", "frame_flags", "exposure_us", "times_converted", "sync_state",
                  "sync_bound_ns", "stamp_bound_ns", "time_flags", "not_calibrated", "det_time_flags", "lane_time_flags", "video_time_flags", "sof_pod_ns", "isp_pod_ns", "frame_tx_pod_ns", "sof_ns", "isp_ns", "mid_exposure_ns", "frame_rx_ns",
                  "frame_pub_ns", "det_n", "det_done_pod_ns", "det_tx_pod_ns", "det_done_ns", "det_rx_ns", "det_pub_ns", "lane_n",
                  "lane_done_pod_ns", "lane_tx_pod_ns", "lane_done_ns", "lane_rx_ns", "lane_pub_ns", "au_seq", "video_written",
                  "video_segment", "video_offset", "video_length", "enc_pod_ns", "video_tx_pod_ns", "enc_ns", "video_rx_ns",
                  "written_ns", "video_pub_ns", "capture_ms", "ml_det_ms", "ml_lane_ms", "encode_ms", "total_frame_ms",
                  "total_det_ms", "total_lane_ms", "total_video_ms"]


def _ms(a, b):
  return round((a - b) / 1e6, 4) if a and b else ""


def _merge(row, r, positions_=None):
  k = r["k"]
  if k == "frame":
    row.update(segment=r["seg"], pod=r["pod"], side=r["side"], cam=cam_name(r["side"], r["cam"], positions_), frame_id=r["fid"],
               frame_flags=r["flags"], exposure_us=r["exp_us"], times_converted=int(r["conv"]), sync_state=r["sync"],
               sync_bound_ns=r["bound"], stamp_bound_ns=r.get("sbound", 0), time_flags=r.get("tflags", 0),
               not_calibrated=" ".join(uncalibrated_terms(r.get("tflags", 0))), sof_pod_ns=r["sof_p"], isp_pod_ns=r["isp_p"], frame_tx_pod_ns=r["tx_p"],
               sof_ns=r["sof"], isp_ns=r["isp"], mid_exposure_ns=r["mid"], frame_rx_ns=r["rx"], frame_pub_ns=r["pub"],
               capture_ms=_ms(r["isp"], r["mid"]) if r["conv"] else "", total_frame_ms=_ms(r["pub"], r["mid"]) if r["conv"] else "")
  elif k in ("det", "lane"):
    row.update({f"{k}_n": r["n"], f"{k}_done_pod_ns": r["done_p"], f"{k}_tx_pod_ns": r["tx_p"], f"{k}_done_ns": r["done"],
                f"{k}_rx_ns": r["rx"], f"{k}_pub_ns": r["pub"], f"{k}_time_flags": r.get("tflags", 0)})
    if r["conv"]:
      row[f"ml_{k}_ms"] = _ms(r["done"], row.get("isp_ns", 0)) if row.get("isp_ns") else ""
      row[f"total_{k}_ms"] = _ms(r["pub"], r["mid"]) if r["mid_ok"] else ""
  else:
    row.update(au_seq=r["au"], video_written=int(r["written"]), video_segment=r["segnum"], video_offset=r["offset"],
               video_length=r["length"], enc_pod_ns=r["enc_p"], video_tx_pod_ns=r["tx_p"], enc_ns=r["enc"], video_rx_ns=r["rx"],
               written_ns=r["written_ns"], video_pub_ns=r["pub"], video_time_flags=r.get("tflags", 0))
    if r["conv"]:
      row["encode_ms"] = _ms(r["enc"], row.get("isp_ns", 0)) if row.get("isp_ns") else ""
      row["total_video_ms"] = _ms(r["pub"], r["mid"]) if r["mid_ok"] else ""


def iter_export(sel):
  """Per-frame rows, joined across the frame / detection / lane / video messages of one frame, in frame order."""
  pending = OrderedDict()
  where = positions(sel)
  epochs, last = defaultdict(int), {}
  for seg in sel.segs:
    d = load_segment(sel, seg)
    for r in d.rows:
      if r["k"] not in ("frame", "det", "lane", "video"):
        continue
      key = (r["pod"], r["cam"])
      if r["k"] == "frame":
        if key in last and r["fid"] <= last[key]:
          epochs[key] += 1
        last[key] = r["fid"]
      pk = (*key, epochs[key], r["fid"])
      row = pending.get(pk)
      if row is None:
        row = pending[pk] = {"epoch": epochs[key], "_t": r["t"], "pod": r["pod"], "side": r["side"], "cam": cam_name(r["side"], r["cam"], where),
                             "frame_id": r["fid"], "segment": seg}
      r = {**r, "seg": seg}
      _merge(row, r, where)
      while pending:   # flush rows that can no longer gain a message
        k0, v0 = next(iter(pending.items()))
        if r["t"] - v0["_t"] <= 1_500_000_000:
          break
        pending.popitem(last=False)
        yield v0
  yield from pending.values()


def cmd_export(spec, root=None, limit=DEFAULT_LIMIT, out=None):
  """Rows as JSON (bounded by limit), or the whole table as CSV into `out` (a path) when given."""
  sel = select(spec, root)
  n = 0
  if out:
    with open(out, "w", newline="") as f:
      w = csv.DictWriter(f, fieldnames=EXPORT_COLUMNS, extrasaction="ignore", restval="")
      w.writeheader()
      for row in iter_export(sel):
        if limit and n >= limit:
          break
        w.writerow(row)
        n += 1
    return _doc("export", route=sel.route, segments=sel.segs, rows_written=n, file=out, columns=EXPORT_COLUMNS)
  rows = []
  for row in iter_export(sel):
    rows.append({k: row.get(k, "") for k in EXPORT_COLUMNS})
    if limit and len(rows) >= limit:
      break
  return _doc("export", route=sel.route, segments=sel.segs, columns=EXPORT_COLUMNS, rows=rows, truncated=bool(limit and len(rows) >= limit))


def export_csv_text(sel, limit=0):
  buf = io.StringIO()
  w = csv.DictWriter(buf, fieldnames=EXPORT_COLUMNS, extrasaction="ignore", restval="")
  w.writeheader()
  for n, row in enumerate(iter_export(sel)):
    if limit and n >= limit:
      break
    w.writerow(row)
  return buf.getvalue()


# ---- frame ------------------------------------------------------------------------------------------------------

def cmd_frame(spec, cam, t, root=None, overlay=("dets", "lanes"), out=None, width=None, calib=None, fmt="png"):
  """Decode the picture of camera `cam` at route time t (s). Returns the metadata doc; the image goes to `out`
  (a path), or comes back under the private key "_image" (bytes) when out is None."""
  from openpilot.starpilot.sidepod.podinspect.render import encode, render_frame
  sel = select(spec, root)
  tracks = None
  if "tracks" in overlay:
    # a frame shows the world at its own time: the tracks go in as the filter held them at measTimeNs (published minus comp), not as predicted to validTimeNs
    tracks = next(([dict(tr, x=tr["x_meas"], y=tr["y_meas"], heading=tr["heading_meas"]) for tr in r["tracks"]] for r in iter_tracks(sel, t - 0.1, t + 0.1)), None)
  img, meta = render_frame(sel, cam, t, tuple(overlay), width=width, calib_path=calib, tracks=tracks)
  data = encode(img, fmt)
  if out:
    with open(out, "wb") as f:
      f.write(data)
    meta["file"] = out
  doc = _doc("frame", route=sel.route, requested_t=t, **meta)
  doc["_image"] = None if out else data
  return doc


def cmd_frame_info(spec, cam, t, root=None):
  """Which frame is nearest t, and the times of its neighbours; nothing is decoded."""
  from openpilot.starpilot.sidepod.podinspect.render import frame_info
  sel = select(spec, root)
  return _doc("frame_info", route=sel.route, requested_t=t, **frame_info(sel, cam, t))


# ---- ledcheck ---------------------------------------------------------------------------------------------------

def cmd_ledcheck(spec, root=None, cam="lf", edges=None, min_step=100.0, limit=DEFAULT_LIMIT):
  """Section 5.6 step 2: find, in each decoded frame of one camera, the row where the picture brightness steps (the LED
  switching during the rolling-shutter read-out). With --edges (JSON list of LED edge times on the pod clock, ns, from
  the pod's GPIO log) the step row is turned into a predicted edge time and compared with the nearest real edge."""
  import json
  from openpilot.starpilot.sidepod.podinspect.render import open_video
  from openpilot.starpilot.sidepod.podinspect.store import video_path
  sel = select(spec, root)
  if cam not in CAMS:
    raise InspectError("bad_camera", f"camera must be one of {', '.join(CAMS)}")
  a = analysis(sel)
  side, c = cam_of(cam, a.positions)
  frames = {}
  for seg in sel.segs:
    for r in load_segment(sel, seg).rows:
      if r["k"] == "frame" and r["side"] == side and r["cam"] == c:
        frames[(r["pod"], r["fid"])] = r
  vids = [r for seg in sel.segs for r in load_segment(sel, seg).rows if r["k"] == "video" and r["side"] == side and r["cam"] == c and r["written"]]
  if not vids:
    raise InspectError("no_video", f"no recorded video index for {cam}")
  pod = a.pods.get(vids[0]["pod"])
  cp = next((x for x in (pod.cameras if pod else []) if x.get("cam", 0) == c), {})
  line_ns, row0_ns, rpo = cp.get("lineTimeNs", 0), cp.get("sofToRow0Ns", 0), cp.get("rowsPerOutputRowQ8", 256) / 256
  edge_list = sorted(json.load(open(edges))) if edges else None
  res, diffs = [], []
  by_file = defaultdict(list)
  for v in vids:
    by_file[v["segnum"]].append(v)
  for segnum, rows in sorted(by_file.items()):
    rows.sort(key=lambda r: r["offset"])
    path = video_path(sel, segnum, side, c, rows[0]["codec"])
    if not path or not os.path.isfile(path):
      continue
    vid = open_video(path)
    for rank, v in enumerate(rows):
      idx = vid.index_for(v["offset"], v["length"], rank)
      if idx is None:
        continue
      luma = vid.get(idx).astype(np.float32).mean(axis=(1, 2))
      step = np.diff(luma)
      r = int(np.argmax(np.abs(step)))
      has = float(abs(step[r])) >= min_step
      item = {"frame_id": v["fid"], "step_row": r + 1 if has else None, "step": round(float(step[r]), 1) if has else None}
      fr = frames.get((v["pod"], v["fid"]))
      if has and fr and edge_list is not None and line_ns:
        pred = fr["sof_p"] + row0_ns + (r + 1) * line_ns * rpo
        j = int(np.argmin([abs(e - pred) for e in edge_list]))
        item["edge_diff_us"] = round((pred - edge_list[j]) / 1e3, 2)
        diffs.append(abs(pred - edge_list[j]))
      res.append(item)
  summ = {"frames": len(res), "frames_with_step": sum(1 for x in res if x["step_row"] is not None)}
  findings = []
  if diffs:
    row_time = line_ns * rpo
    summ.update(median_abs_us=round(float(np.median(diffs)) / 1e3, 2), p99_abs_us=round(float(np.percentile(diffs, 99)) / 1e3, 2),
                row_time_us=round(row_time / 1e3, 2), pass_median_within_2_rows=bool(np.median(diffs) <= 2 * row_time))
    if not summ["pass_median_within_2_rows"]:
      findings.append({"code": "led_mismatch", "severity": "error", "count": len(diffs)})
  return _doc("ledcheck", route=sel.route, camera=cam, summary=summ, frames=_bounded([x for x in res if x["step_row"] is not None], limit),
              findings=findings)


def height_records(pod_root_=None, path=None):
  """every `podheight` record of the pod's own text log (`<pod root>/log/podlog.txt.1` then `podlog.txt`), or of `path`: the height estimator's
  shadow output (podcal/shadow.py: one JSON line per closed stretch, per state change, per clear and every 300 s the counters).  Damaged lines are
  skipped and counted.  -> (records in file order, number of damaged lines)"""
  from openpilot.starpilot.sidepod.podcal.shadow import LOG_PREFIX
  base = str(pod_root_) if pod_root_ else pod_root()
  paths = [path] if path else [os.path.join(base, "log", "podlog.txt.1"), os.path.join(base, "log", "podlog.txt")]
  out, bad = [], 0
  for p in paths:
    try:
      f = open(p, "rb")
    except OSError:
      continue
    with f:
      for raw in f:
        if LOG_PREFIX.encode() not in raw:
          continue
        try:
          msg = json.loads(raw)["msg"]
          if not msg.startswith(LOG_PREFIX):
            continue
          out.append(json.loads(msg[len(LOG_PREFIX):]))
        except Exception:   # noqa: BLE001 - a torn or foreign line
          bad += 1
  return out, bad


def cmd_usb(spec, root=None, limit=DEFAULT_LIMIT):
  """the USB timeline of the pod recording (podlog/usbevents.py): events of the link program and the kernel / sysfs view of the pods' devices in time
  order, per-pod counter summaries, findings (link lost, kernel disconnect, re-enumeration, error bursts, stalled endpoint, recorder loss ...)"""
  from openpilot.starpilot.sidepod.podinspect import usbview
  sel = select(spec, root)
  recs, bad, nfiles = usbview.read_files({s: sel.dirs[s] for s in sel.segs})
  doc = usbview.analyze(recs, limit, bad, nfiles)
  notes = [] if nfiles else ["no usb.*.jsonl in the selected segments: recorded before the USB record existed, or podlogd had no USB log"]
  return _doc("usb", route=sel.route, segments=sel.segs, notes=notes, **doc)


def cmd_height(pod_root_=None, limit=DEFAULT_LIMIT, path=None, pod=None):
  """the height-from-driving estimator's SHADOW records (it publishes nothing): per stored / dropped stretch the free and fixed fits, sigma, the queue-gate
  values, track counts, speed span, the accumulated median with its valid / may-rise flags, the state changes and the counters; `versions` lists the
  record versions seen (the open choices of 16.13 are named there)"""
  recs, bad = height_records(pod_root_, path)
  recs = [r for r in recs if pod is None or r.get("pod") == pod]
  by = defaultdict(list)
  for r in recs:
    by[r.get("k")].append(r)
  last = {}
  for r in by["counters"] + by["stretch"]:
    last[r["pod"]] = r
  doc = _doc("height", records=len(recs), damaged_lines=bad, versions=sorted({r.get("v") for r in recs if r.get("v")}), stretches=_bounded(by["stretch"], limit),
             states=_bounded(by["state"], limit), clears=by["clear"], dead=by["dead"],
             latest={s: {"t": r.get("t"), "counters": r.get("c"), "acc": r.get("acc")} for s, r in last.items()})
  doc["truncated"] = bool(limit and len(by["stretch"]) > limit)
  return doc
