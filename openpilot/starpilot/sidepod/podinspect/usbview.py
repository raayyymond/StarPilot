"""The USB timeline of the pod recording (`podinspect usb ROUTE`): read the `usb.<k>.jsonl` files of the selected segments (written by podlog/usbevents.py),
build one time-ordered event list, per-pod counter summaries and findings. Pure functions on parsed records: `analyze(records)` is what the tests
feed; `read_files` does the I/O and counts damaged lines."""
import json
from collections import defaultdict

from openpilot.starpilot.sidepod.podlog.usbevents import usb_files

COUNTER_EVENTS = ("ctr", "clk")
STALL_LINES = 3                  # an input endpoint whose message total does not move over this many consecutive counter lines (6 s) while the link is up
BURST_N, BURST_S = 5, 10.0       # this many error events within this many seconds are a burst
EP_NAMES = ("rtIn", "rtOut", "bulkIn", "bulkOut")


def read_files(seg_dirs):
  """seg_dirs: {segment: directory} -> (records with `seg` and `file`, damaged line count, files read)"""
  recs, bad, nfiles = [], 0, 0
  for seg, d in sorted(seg_dirs.items()):
    for path in usb_files(d):
      nfiles += 1
      try:
        f = open(path, "rb")
      except OSError:
        continue
      with f:
        for raw in f:
          try:
            r = json.loads(raw)
            if not isinstance(r, dict) or "src" not in r:
              raise ValueError
          except ValueError:
            bad += 1
            continue
          r["seg"] = seg
          recs.append(r)
  return recs, bad, nfiles


def _finding(out, code, severity, pod, t, n=1, **kw):
  key = (code, pod)
  f = out.setdefault(key, {"code": code, "severity": severity, "pod": pod, "count": 0, "first_t": t, "times": []})
  f["count"] += n
  if len(f["times"]) < 10:
    f["times"].append(t)
  f.update(kw)


def analyze(recs, limit=1000, damaged=0, files=0):
  for r in recs:
    r.setdefault("seg", 0)
  live = [r["bt"] for r in recs if isinstance(r.get("bt"), int) and not r.get("hist")]
  t0 = min(live) if live else 0

  def rel(r):
    return round((r["bt"] - t0) / 1e9, 3) if isinstance(r.get("bt"), int) else None
  recs = sorted(recs, key=lambda r: (r["bt"] if isinstance(r.get("bt"), int) else -1, r["seg"]))
  timeline, finds, per_pod = [], {}, defaultdict(lambda: {"ctr": [], "link_ups": 0, "closes": 0})
  err_times = defaultdict(list)
  for r in recs:
    ev, src, t, slot = r.get("ev"), r.get("src"), rel(r), r.get("slot")
    pod = slot if isinstance(slot, int) and slot >= 0 else None
    if ev == "ctr":
      per_pod[pod]["ctr"].append((t, r))
      continue
    if ev == "clk":
      continue
    row = {k: v for k, v in r.items() if k not in ("seg", "bt", "src", "ev")}
    timeline.append({"t": t, "src": src, "ev": ev, "pod": pod, "seg": r["seg"], **row})
    if src == "link":
      if ev == "open":
        per_pod[pod]["link_ups"] += 1
      elif ev == "close":
        per_pod[pod]["closes"] += 1
        if row.get("reason") in ("link_lost", "ladder_exhausted"):
          _finding(finds, "usb_link_lost", "error", pod, t, reason=row["reason"])
      elif ev == "open_failed":
        _finding(finds, "usb_open_failed", "warn", pod, t)
      elif ev == "recovery" and row.get("step") not in ("none", None):
        _finding(finds, "usb_recovery_step", "warn", pod, t, step=row["step"])
      elif ev == "usb_reset":
        _finding(finds, "usb_port_reset", "warn", pod, t, ok=bool(row.get("ok")))
      elif ev == "clock_violation":
        _finding(finds, "usb_clock_violation", "warn", pod, t)
      elif ev in ("xfer_err", "crc_err", "rx_queue_drop", "resync_skip"):
        _finding(finds, "usb_transfer_errors", "warn", pod, t, n=int(row.get("n", 1)), endpoints=sorted({row.get("ep")} | set(finds.get(("usb_transfer_errors", pod), {}).get("endpoints", []))))
        err_times[pod].append(t)
      elif ev == "enum" and row.get("state") == "gone":
        _finding(finds, "usb_device_gone", "error", None, t)
      elif ev == "suppressed":
        _finding(finds, "usb_record_incomplete", "warn", pod, t, what="suppressed", n=int(row.get("n", 0)))
    elif src == "kern":
      if ev == "disconnect":
        _finding(finds, "usb_kernel_disconnect", "error", None, t, port=row.get("port"), dev=row.get("dev"))
      elif ev == "enum_start":
        _finding(finds, "usb_kernel_enumeration", "info", None, t)
      elif ev == "reset":
        _finding(finds, "usb_kernel_reset", "warn", None, t)
      elif ev == "error":
        _finding(finds, "usb_kernel_error", "error", None, t)
      elif ev == "overcurrent":
        _finding(finds, "usb_overcurrent", "error", None, t)
    elif src == "usbev" and ev in ("lost", "suppressed", "trunc"):
      _finding(finds, "usb_record_incomplete", "warn", None, t, what=ev)
    elif src == "sysfs" and ev == "dev_gone":
      _finding(finds, "usb_device_gone", "error", None, t)
  # error bursts: BURST_N error events within BURST_S
  for pod, ts in err_times.items():
    ts = [x for x in ts if x is not None]
    for i in range(len(ts) - BURST_N + 1):
      if ts[i + BURST_N - 1] - ts[i] <= BURST_S:
        _finding(finds, "usb_error_burst", "error", pod, ts[i], n=1)
        break
  # re-enumeration: more enumerations on one port than the first
  enums = defaultdict(int)
  for r in timeline:
    if r["src"] == "kern" and r["ev"] == "enum_start" and r.get("port"):
      enums[r["port"]] += 1
  for port, n in enums.items():
    if n > 1:
      _finding(finds, "usb_reenumeration", "warn", None, 0.0, n=n - 1, port=port)
  # counters per pod: totals, rates, queue and drops, stalled endpoints
  pods = []
  for pod, d in sorted(per_pod.items(), key=lambda kv: (kv[0] is None, kv[0] or 0)):
    ctr = d["ctr"]
    entry = {"pod": pod, "link_ups": d["link_ups"], "closes": d["closes"], "counter_lines": len(ctr)}
    if ctr:
      first, last = ctr[0][1], ctr[-1][1]
      entry["span_s"] = round(ctr[-1][0] - ctr[0][0], 1)
      entry["endpoints"] = {}
      for name in EP_NAMES:
        a, b = first["ep"].get(name, [0, 0, 0]), last["ep"].get(name, [0, 0, 0])
        kb = [c[1]["ep"].get(name, [0, 0, 0])[2] for c in ctr]
        span = max(entry["span_s"], 1e-9)
        entry["endpoints"][name] = {"msgs": b[0] - a[0], "bytes": b[1] - a[1], "mean_kbps": round((b[1] - a[1]) * 8 / 1000 / span, 1), "max_kbps": max(kb)}
      entry["rec_queue_peak"] = max(c[1]["rec"][1] for c in ctr)
      entry["rec_dropped"] = last["rec"][2] - first["rec"][2]
      entry["rec_disk_errors"] = last["rec"][3] - first["rec"][3]
      entry["sync_violations"] = last["sync"][2] - first["sync"][2]
      entry["events_failed_to_send"] = last.get("evFail", 0)
      if entry["rec_dropped"] > 0 or entry["rec_disk_errors"] > 0:
        _finding(finds, "usb_recorder_loss", "error", pod, ctr[0][0], n=entry["rec_dropped"] + entry["rec_disk_errors"])
      for name in ("rtIn",):   # the real-time input carries SYNC at 1 Hz even in standby; bulk is legitimately silent then
        run = 0
        for i in range(1, len(ctr)):
          prev, cur = ctr[i - 1][1], ctr[i][1]
          up = cur.get("sync", [0])[0] in (1, 2)   # locked or holdover: the pod talks
          if up and cur["ep"][name][0] == prev["ep"][name][0]:
            run += 1
            if run == STALL_LINES:
              _finding(finds, "usb_endpoint_stalled", "error", pod, ctr[i][0], endpoint=name)
          else:
            run = 0
    pods.append(entry)
  findings = sorted(finds.values(), key=lambda f: (f["first_t"] if f["first_t"] is not None else 0))
  doc = {"t0_boottime_ns": t0, "files": files, "damaged_lines": damaged, "events": len(timeline), "pods": pods, "findings": findings,
         "timeline": timeline[:limit] if limit else timeline, "truncated": bool(limit and len(timeline) > limit)}
  return doc
