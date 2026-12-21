import argparse
import json
import sys

from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.podinspect.store import POD_ROOT, SCHEMA_VERSION, InspectError

CAM_HELP = "camera: lf (left forward), lr, rf, rr"


def _parser():
  from openpilot.starpilot.sidepod import podinspect as pkg
  p = argparse.ArgumentParser(prog="podinspect", description=pkg.__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                              epilog="Exit codes: 0 ok, 1 findings (summary / streams / sync / ledcheck), 2 error. "
                                     "Details: python -m openpilot.starpilot.sidepod.podinspect --help")
  sub = p.add_subparsers(dest="command", required=True)

  def add(name, help_, route=True, limit=None):
    s = sub.add_parser(name, help=help_)
    if route:
      s.add_argument("route", help="route name, route/SEG, route/A:B (B excluded), or a segment directory")
    s.add_argument("--root", help="log root (default: LOG_ROOT or the device log root)")
    s.add_argument("--pod-root", help="pod log tree (default: POD_LOG_ROOT or the device's /data/media/0/podlog); a tree of other routes is refused")
    s.add_argument("--json", action="store_true", help="JSON on stdout; errors as JSON on stderr")
    s.add_argument("--limit", type=int, default=limit, help="bound on list lengths / rows (0 = unbounded)")
    return s

  s = add("routes", "routes and segments that hold pod data", route=False, limit=20)
  s.add_argument("--route", help="only this route"), s.add_argument("--health", action="store_true", help="analyse each segment (slower)")
  s.add_argument("--all", action="store_true", help="also routes without pod data")
  add("summary", "per pod: versions, states, faults, per-stream counts and losses, sync share")
  s = add("streams", "per stream: rate, loss by cause, latency per stage, jitter")
  s.add_argument("--pod", type=int), s.add_argument("--cam", help=CAM_HELP)
  s.add_argument("--stream", help="frameMeta | detections | lanes | video | imu")
  s.add_argument("--series", type=int, default=0, metavar="BINS", help="also latency / jitter binned over time (for plots)")
  s = add("sync", "clock model over time, offline centred refit and its difference to the online estimate")
  s.add_argument("--window", type=float, default=10.0, help="half width of the centred refit window, s")
  s = add("frame", "decoded picture with overlays")
  s.add_argument("--cam", required=True, help=CAM_HELP), s.add_argument("--t", type=float, required=True, help="route time, s")
  s.add_argument("--overlay", default="dets,lanes", help="comma list of dets, lanes, tracks (tracks need --calib)")
  s.add_argument("-o", "--out", default="frame.png", help="output PNG"), s.add_argument("--width", type=int, help="scale to this width")
  s.add_argument("--calib", help="camera calibration JSON for projecting tracks")
  s = add("tracks", "tracks and zone states over time")
  s.add_argument("--t0", type=float), s.add_argument("--t1", type=float), s.add_argument("--side", choices=("left", "right"))
  s.add_argument("--lanes", action="store_true", help="include lane boundaries"), s.add_argument("--csv", action="store_true")
  s = add("ledcheck", "LED edge check of section 5.6 step 2 on the recorded video")
  s.add_argument("--cam", default="lf", help=CAM_HELP), s.add_argument("--edges", help="JSON list of LED edge times, pod clock ns")
  s.add_argument("--min-step", type=float, default=100.0, help="brightness step that counts as an edge (grey levels)")
  s = add("height", "the height estimator's shadow records of the pod log (stretches, accumulated median, flags, counters)", route=False)
  s.add_argument("--pod", help="only this pod serial"), s.add_argument("--file", help="read this text log instead of <pod root>/log/podlog.txt")
  add("usb", "USB timeline: link events, kernel / sysfs events of the pod devices, per-endpoint counters, findings")
  s = add("export", "flat per-frame table of all timestamps")
  s.add_argument("--csv", action="store_true"), s.add_argument("-o", "--out", help="write the table to this file (no row limit unless --limit)")
  return p


def _temp_line(t):
  ch = [(c["t"], c["from"], c["to"]) for c in t["level_changes"]]
  return (f"  temperature C: min={t['min_c']} median={t['median_c']} max={t['max_c']} ({t['readings']} readings, no reading {t['no_reading_s']} s)"
          f" seconds at or above {t['time_at_or_above_s']}; max protection level {t['max_level']}; level changes (t, from, to) {ch}")


def _temp_find(f):
  if f["code"] == "pod_overtemp_protection":
    return f" level={f['level']} at t={f['times']}"
  return f" temp={f['temp_c']} C" if f["code"] == "pod_temp_near_limit" else ""


def _text(doc):
  c = doc["command"]
  out = []
  if c == "routes":
    for r in doc["routes"]:
      worst = "".join(sorted({s.get("health", "?")[0] for s in r["segments"]}))
      tag = "  [legacy recording: pod messages in the stock log]" if r.get("layout") == "legacy" else ""
      err = f"  ERROR {r['error']['code']}: {r['error']['message']}" if r.get("error") else ""
      out.append(f"{r['route']}  segments={r['segment_count']}  cams={','.join(r['cameras']) or '-'}  pod_data={r['pod_data']}  health={worst}{tag}{err}")
  elif c == "summary":
    out += [f"NOTE {n}" for n in doc.get("notes", [])]
    out.append(f"route {doc['route']} segments {doc['segments'][0]}..{doc['segments'][-1]} duration {doc['duration_s']} s")
    for p in doc["pods"]:
      out.append(f"pod {p['pod']} {p['side']} serial={p['serial']} sw={p['sw_version']} sessions={p['sessions']} share={p['state_share']}")
      out.append(_temp_line(p["temperature"]))
      for s in p["streams"]:
        out.append(f"  {s['kind']:<11} {s['cam'] or '-':<3} n={s['count']:<6} {s['rate_hz']} Hz lost={s['lost']}"
                   + (f" before_start={s['before_start']}" if s.get("before_start") else ""))
        if s.get("replaced_by_design", {}).get("count"):
          r = s["replaced_by_design"]
          out.append(f"    replaced: {r['count']} ({100 * r['share']:.2f} % of the frames; by design, the pod's mlReplaced counter says {r['counter']})")
    out += [f"  segment {h['segment']}: {h['health']} {h['counts']}" for h in doc["segment_health"]]
    out += [f"FINDING {f['severity']} {f['code']} pod={f['pod']} cam={f.get('camera')} count={f['count']} first t={f['first_t']}s{' (' + f['note'] + ')' if f.get('note') else ''}{_temp_find(f)}" for f in doc["findings"]]
  elif c == "streams":
    for s in doc["streams"]:
      tot = s["latency_ms"].get("total", {})
      out.append(f"pod{s['pod']} {s['kind']:<11} {s['cam'] or '-':<3} n={s['count']:<6} lost={s['lost']} total p50={tot.get('p50')} p99={tot.get('p99')} ms")
    out += [f"FINDING {f['code']} pod={f['pod']} cam={f.get('camera')} count={f['count']}" for f in doc["findings"]]
  elif c == "sync":
    for p in doc["pods"]:
      o, d = p["online"], p["refit"].get("diff_vs_online", {})
      out.append(f"pod {p['pod']} {p['side']} share={o['state_share']} bound_us={o['bound_us']} drift_ppb={o['drift_ppb']}")
      out += [f"  session {s['session']}: refit drift {s['drift_ppb']} ppb (online mean {s['online_drift_ppb_mean']}), rms {s['residual_rms_ns']} ns" for s in p["refit"]["sessions"]]
      out.append(f"  refit - online: centred rms {d.get('centred_rms_us')} us, max {d.get('centred_max_abs_us')} us, median {d.get('median_us')} us"
                 f" (at the estimate's reference time; clock: {p['refit'].get('clock')})")
      if d.get("extrapolated"):
        out.append(f"  refit - online extrapolated between state rows: centred rms {d['extrapolated']['centred_rms_us']} us, max {d['extrapolated']['centred_max_abs_us']} us")
      if d.get("limits"):
        out.append(f"  NOTE {d['limits']}")
    out += [f"FINDING {f['code']} pod={f['pod']} count={f['count']}" for f in doc["findings"]]
  elif c == "tracks":
    for r in doc["records"]:
      tm = r.get("timing", {})
      out.append(f"t={r['t']} zones={ {k: v['state'] for k, v in r['zones'].items()} } tracks={[(t['id'], t['x'], t['y']) for t in r['tracks']]}"
                 f" late={tm.get('refused_late', 0)} late_by_cam={tm.get('refused_late_by_camera', [])}"
                 f" late_mask=0x{tm.get('late_camera_mask', 0):x} dropped_frames={tm.get('dropped_frames', 0)}")
  elif c == "frame":
    out.append(f"{doc.get('file', '(image)')}  {doc['cam']} frame {doc['frame_id']} t={doc['t']} video={doc['video']} {doc['notes']}")
  elif c == "ledcheck":
    out.append(f"{doc['summary']}")
    out += [f"  frame {x['frame_id']} step row {x['step_row']}" for x in doc["frames"][:20]]
  elif c == "height":
    out.append(f"{doc['records']} records, versions {doc['versions']}, damaged lines {doc['damaged_lines']}")
    for r in doc["stretches"]:
      a = r["acc"]
      out.append(f"pod {r['pod']} t={r['t']} {'stored' if r['stored'] else 'dropped:' + str(r['reason']):<22} h={r['h_fixed']} q_free={r['q_free']}+-{r['q_free_sigma']} "
                 f"fit={r['n_fit']}/{r['n_eligible']} median={a['median']} n={a['n']} valid={a['valid']} may_rise={a['may_rise']}")
    out += [f"STATE pod {r['pod']} t={r['t']} valid={r['acc']['valid']} may_rise={r['acc']['may_rise']} median={r['acc']['median']}" for r in doc["states"]]
    out += [f"CLEAR pod {r['pod']} {r['why']} ({r['dropped_stretches']} stretches)" for r in doc["clears"]]
    out += [f"DEAD {r['why']}" for r in doc["dead"]]
  elif c == "usb":
    out += [f"NOTE {n}" for n in doc.get("notes", [])]
    out.append(f"route {doc['route']} segments {doc['segments'][0]}..{doc['segments'][-1]} files={doc['files']} events={doc['events']} damaged_lines={doc['damaged_lines']}")
    for p in doc["pods"]:
      line = f"pod {p['pod']}: link_ups={p['link_ups']} closes={p['closes']} counter_lines={p['counter_lines']}"
      if p.get("endpoints"):
        line += " " + " ".join(f"{k}={v['mean_kbps']}kbit/s({v['msgs']} msgs)" for k, v in p["endpoints"].items())
        line += f" rec_queue_peak={p['rec_queue_peak']} rec_dropped={p['rec_dropped']} rec_disk_errors={p['rec_disk_errors']}"
      out.append(line)
    out += [f"t={e['t']:>9} {e['src']:<5} pod={e['pod']} {e['ev']} " + " ".join(f"{k}={v}" for k, v in e.items() if k not in ("t", "src", "ev", "pod", "seg", "k", "q", "txt", "sev")) +
            (f" | {e['txt']}" if e.get("txt") else "") for e in doc["timeline"]]
    out += [f"FINDING {f['severity']} {f['code']} pod={f['pod']} count={f['count']} first t={f['first_t']}s" for f in doc["findings"]]
  elif c == "export":
    out.append(f"wrote {doc['rows_written']} rows to {doc['file']}" if "file" in doc else f"{len(doc['rows'])} rows")
  return "\n".join(out)


def run(args):
  """Run one parsed command; returns (doc, csv_text or None)."""
  c, root = args.command, args.root
  lim = args.limit if args.limit is not None else C.DEFAULT_LIMIT
  if c == "routes":
    return C.cmd_routes(root, args.route, args.health, args.limit if args.limit is not None else 20, args.all), None
  if c == "summary":
    return C.cmd_summary(args.route, root, lim), None
  if c == "streams":
    return C.cmd_streams(args.route, root, args.pod, args.cam, args.stream, lim, args.series), None
  if c == "sync":
    return C.cmd_sync(args.route, root, args.window, lim), None
  if c == "frame":
    doc = C.cmd_frame(args.route, args.cam, args.t, root, [o for o in args.overlay.split(",") if o], args.out, args.width, args.calib)
    doc.pop("_image", None)
    return doc, None
  if c == "tracks":
    doc = C.cmd_tracks(args.route, root, args.t0, args.t1, args.side, lim, args.lanes)
    return doc, C.tracks_csv(doc) if args.csv else None
  if c == "height":
    return C.cmd_height(args.pod_root, lim, args.file, args.pod), None
  if c == "usb":
    return C.cmd_usb(args.route, root, lim), None
  if c == "ledcheck":
    return C.cmd_ledcheck(args.route, root, args.cam, args.edges, args.min_step, lim), None
  if c == "export":
    if args.csv and not args.out:
      from openpilot.starpilot.sidepod.podinspect.store import select
      return {"schema_version": SCHEMA_VERSION, "command": "export"}, C.export_csv_text(select(args.route, root), lim)
    return C.cmd_export(args.route, root, args.limit if args.out else lim, args.out), None
  raise InspectError("bad_command", c)


def entry():
  """The command line (`SIDEPOD_PROC=1 python -m openpilot.starpilot.sidepod.podinspect ...`): like every pod entry point it needs the marker."""
  pod_isolation.require_pod_process("podinspect")
  return main()


def main(argv=None):
  args = _parser().parse_args(argv)
  token = POD_ROOT.set(args.pod_root) if args.pod_root else None
  try:
    doc, csv_text = run(args)
  except InspectError as e:
    return _fail(args, e.code, e.message)
  except Exception as e:   # noqa: BLE001 - the contract is exit 2 with a message, never a traceback
    return _fail(args, "internal", f"{type(e).__name__}: {e}")
  finally:
    if token is not None:
      POD_ROOT.reset(token)
  if csv_text is not None:
    sys.stdout.write(csv_text)
  elif args.json:
    json.dump(doc, sys.stdout, allow_nan=False, indent=None, separators=(",", ":"))
    sys.stdout.write("\n")
  else:
    print(_text(doc))
  return 1 if doc.get("findings") and args.command in C.FINDING_COMMANDS + ("ledcheck",) else 0


def _fail(args, code, message):
  if args.json:
    sys.stderr.write(json.dumps({"schema_version": SCHEMA_VERSION, "error": {"code": code, "message": message}}) + "\n")
  else:
    sys.stderr.write(f"error: {message}\n")
  return 2
