#!/usr/bin/env python3
"""`review` command line: every action of the page, through the same code (actions.py).

  cli.py gui [FOLDER]                 start the page (Ctrl-C stops it)
  cli.py list | folders [add|remove PATH] | open REC | index REC
  cli.py frame REC --t 561 [--layers det,tracks] --out a.png | data REC --t 561 | moments REC --from 0 --n 20
  cli.py events REC [--kind fault] | strip REC speed,lead_diff [--t0 S --t1 S] | lead REC [--source model|radarState]
  cli.py replay REC [--cal NAME|FILE] [--comma-lanes off] | runs REC | selfcheck REC [--cal NAME|FILE]
  cli.py profile REC [set --side left --front-camera 1 --lens-front FILE --lens-rear FILE ...]     (profile set --help)
  cli.py export REC --t0 560 --t1 620 [--layers ...] [--fps 10] [--out clip.mp4] | reveal NAME
  cli.py video REC --cam front --seg 6 --offset N --length N --out x.hevc | picture REC --cam front --i N --out a.jpg

REC = recording id (see `list`), a recording folder, or a unique part of its label.  --run KEY|auto|none picks the tracker run.
--json gives machine output.  Exit codes: 0 ok, 1 findings (fault events), 2 error.  Ctrl-C / SIGTERM cancels a running job.
"""
import argparse
import glob
import json
import os
import signal
import subprocess
import sys
import threading
import urllib.request

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import actions
from actions import ReviewError

CHROME = "/mnt/c/Program Files/Google/Chrome/Application/chrome.exe"


def parser():
  common = argparse.ArgumentParser(add_help=False)
  common.add_argument("--json", action="store_true")
  common.add_argument("--progress", action="store_true", help="progress lines on stderr: PROGRESS <0..1> <text>")
  ap = argparse.ArgumentParser(prog="review", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  sub = ap.add_subparsers(dest="cmd", required=True)

  def add(name, rec=True):
    p = sub.add_parser(name, parents=[common])
    if rec:
      p.add_argument("rec")
    return p

  p = add("gui", rec=False)
  p.add_argument("folder", nargs="?")
  p.add_argument("--port", type=int, default=8197)
  p.add_argument("--no-browser", action="store_true")
  p.add_argument("--verbose", action="store_true")
  add("list", rec=False)
  p = add("folders", rec=False)
  p.add_argument("action", nargs="?", choices=("add", "remove"))
  p.add_argument("path", nargs="?")
  add("open")
  add("index")
  p = add("frame")
  p.add_argument("--t", type=float, required=True)
  p.add_argument("--layers")
  p.add_argument("--run", default="auto")
  p.add_argument("--out", required=True)
  p.add_argument("--raw", action="store_true", help="raw steps: no time shift")
  p.add_argument("--zoom", type=float, default=1.0, help="top view: 1 .. 4 times further out")
  p = add("data")
  p.add_argument("--t", type=float, required=True)
  p.add_argument("--run", default="auto")
  p.add_argument("--raw", action="store_true")
  p = add("moments")
  p.add_argument("--from", dest="start", type=int, default=0)
  p.add_argument("--n", type=int, default=20)
  p.add_argument("--run", default="auto")
  p = add("events")
  p.add_argument("--kind")
  p = add("strip")
  p.add_argument("names", help="comma list")
  p.add_argument("--t0", type=float)
  p.add_argument("--t1", type=float)
  p.add_argument("--run", default="auto")
  p = add("lead")
  p.add_argument("--source", default="model", choices=("model", "radarState"))
  p.add_argument("--run", default="auto")
  p = add("replay")
  p.add_argument("--cal")
  for flag in ("--comma-lanes", "--edge-mask", "--own-car", "--own-mask"):
    p.add_argument(flag, choices=("on", "off"), default="off" if flag == "--edge-mask" else "on")
  add("runs")
  p = add("selfcheck")
  p.add_argument("--cal", help="a calibration file (name or path); else the recording's own")
  p = add("profile")
  p.add_argument("action", nargs="?", default="show", choices=("show", "set"))
  p.add_argument("--side", choices=("left", "right"))
  p.add_argument("--front-camera", type=int, choices=(0, 1), help="the recorded camera that looks forward")
  for flag in ("--wheelbase", "--front-overhang", "--length", "--width", "--lens-side", "--lens-height", "--lens-back", "--comma-x"):
    p.add_argument(flag, type=float)
  p.add_argument("--comma-x-source", choices=("assumed", "measured"))
  p.add_argument("--note")
  for flag in ("--lens-front", "--lens-rear"):
    p.add_argument(flag, help="lens calibration file")
  p.add_argument("--angles-file", help="a calibration document: angles, positions, IMU matrices")
  for flag in ("--angles-front", "--angles-rear", "--circle-front", "--circle-rear"):
    p.add_argument(flag, help="three numbers, comma separated")
  p = add("export")
  p.add_argument("--t0", type=float, required=True)
  p.add_argument("--t1", type=float, required=True)
  p.add_argument("--layers")
  p.add_argument("--fps", type=int, default=20)
  p.add_argument("--run", default="auto")
  p.add_argument("--out")
  p.add_argument("--raw", action="store_true")
  p.add_argument("--size", default="1080p", choices=("1080p", "720p"), help="720p: smaller, for sharing")
  p.add_argument("--zoom", type=float, default=1.0, help="top view: 1 .. 4 times further out")
  p = add("reveal", rec=False)
  p.add_argument("name")
  p = add("video")
  p.add_argument("--cam", required=True)
  for flag in ("--seg", "--offset", "--length"):
    p.add_argument(flag, type=int, required=True)
  p.add_argument("--out", required=True)
  p = add("picture")
  p.add_argument("--cam", required=True)
  p.add_argument("--i", type=int, required=True)
  p.add_argument("--width", type=int, default=960)
  p.add_argument("--out", required=True)
  return ap


def run(args, a, progress, cancel):
  """-> (result, exit code)"""
  c = args.cmd
  if c == "list":
    return a.recordings(), 0
  if c == "folders":
    if args.action is None:
      return a.recordings(), 0
    if not args.path:
      raise ReviewError("folders add|remove needs a PATH")
    return (a.add_folder if args.action == "add" else a.remove_folder)(args.path), 0
  if c == "reveal":
    return a.reveal(args.name), 0
  rid = a.resolve(args.rec)["id"]
  if c == "open":
    r = a.open(rid, progress=progress, cancel=cancel)
    return r, 1 if r["faults"] else 0
  if c == "index":
    return a.index(rid), 0
  if c == "profile":
    if args.action == "show":
      return a.profile(rid), 0
    keys = ("side", "front_camera", "wheelbase", "front_overhang", "length", "width", "lens_side", "lens_height", "lens_back", "comma_x",
            "comma_x_source", "note", "lens_front", "lens_rear", "angles_file")
    values = {k: getattr(args, k) for k in keys if getattr(args, k) is not None}
    for k in ("angles_front", "angles_rear", "circle_front", "circle_rear"):
      if getattr(args, k) is not None:
        values[k] = [float(x) for x in getattr(args, k).split(",")]
    return a.set_profile(rid, values), 0
  if c == "frame":
    return a.frame_png(rid, args.t, args.layers, args.run, args.out, args.raw, args.zoom), 0
  if c == "data":
    return a.data(rid, args.t, args.run, args.raw), 0
  if c == "moments":
    return a.moments(rid, args.start, args.n, args.run), 0
  if c == "events":
    ev = a.events(rid, args.kind)
    return {"events": ev}, 1 if any(x.get("kind") == "fault" for x in ev) else 0
  if c == "strip":
    return {"strips": [a.strip(rid, n, args.run, args.t0, args.t1) for n in args.names.split(",")]}, 0
  if c == "lead":
    return a.lead(rid, args.run, args.source), 0
  if c == "replay":
    r = a.replay(rid, args.cal, args.comma_lanes == "on", args.edge_mask == "on", args.own_car == "on", progress=progress, cancel=cancel,
                 own_mask=args.own_mask == "on")
    print("\n".join(r["selfcheck"]), file=sys.stderr)
    return r, 0
  if c == "selfcheck":
    r = a.selfcheck(rid, args.cal, progress=progress, cancel=cancel)
    return r, 1 if r["warnings"] else 0
  if c == "runs":
    return {"runs": a.runs(rid)}, 0
  if c == "export":
    return a.export(rid, args.t0, args.t1, args.layers, args.run, args.fps, args.out, progress=progress, cancel=cancel,
                    raw=args.raw, size=args.size, zoom=args.zoom), 0
  if c in ("video", "picture"):
    body = a.video(rid, args.cam, args.seg, args.offset, args.length) if c == "video" else a.frame_jpg(rid, args.cam, args.i, args.width)
    out = a._check_out(args.out)
    with open(out, "wb") as f:
      f.write(body)
    return {"path": out, "bytes": len(body)}, 0
  raise ReviewError("unknown command")


def text(cmd, r):
  if cmd in ("list", "folders"):
    lines = [f"folder {f}" for f in r["folders"]]
    return "\n".join(lines + [f"{x['id']}  {x['label']}  {x['path']}  {' '.join(x['notes'])}" for x in r["recordings"]])
  if cmd == "events":
    return "\n".join(f"{x['t']:8.1f}  {x['kind']:9s} {x['text']}" for x in r["events"]) or "no events"
  if cmd == "selfcheck":
    return "\n".join(r["lines"])
  if cmd == "runs":
    return "\n".join(f"{x['key']}  {x.get('label', '')}" for x in r["runs"]) or "no tracker runs"
  return json.dumps(r, indent=1, default=str)


def find_chrome():
  for path in (CHROME, CHROME.replace("Program Files", "Program Files (x86)"), *glob.glob("/mnt/c/Users/*/AppData/Local/Google/Chrome/Application/chrome.exe")):
    if os.path.isfile(path):
      return path
  return None


def open_browser(url):
  chrome = find_chrome()
  if chrome:
    subprocess.Popen([chrome, url], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    return
  print("Google Chrome was not found on this PC.  Install it and open the address above in it.\n"
        "Opening your default browser instead: without Chrome the pictures may come in the slower fallback mode.", flush=True)
  try:
    subprocess.run(["/mnt/c/Windows/explorer.exe", url], timeout=15, check=False)
  except (OSError, subprocess.SubprocessError):
    print("Could not open a browser: copy the address above into one.", flush=True)


def already_running(port):
  try:
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/status", timeout=3) as r:
      return "export_dir" in json.load(r)
  except (OSError, ValueError):
    return False


def gui(args, a):
  import server
  if args.folder:
    try:
      a.add_folder(args.folder)
    except ReviewError as ex:
      print(f"note: {ex}", flush=True)        # the page still starts: use Add folder there
  url = f"http://127.0.0.1:{args.port}/"
  try:
    s = server.Server(a, args.port, verbose=args.verbose)
  except OSError as ex:
    if already_running(args.port):
      print(f"The review tool is already running at {url}: opening it.  It stops when its own window is closed.", flush=True)
      if not args.no_browser:
        open_browser(url)
      return 0
    raise ReviewError(f"cannot listen on 127.0.0.1:{args.port}: {ex.strerror} (another program uses it; try --port)") from ex
  url = f"http://127.0.0.1:{s.server_address[1]}/"

  def stop(*_):
    threading.Thread(target=s.shutdown, daemon=True).start()
  for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):     # SIGHUP: the Windows console window was closed
    signal.signal(sig, stop)
  print(f"review tool at {url}\nClose this window (or press Ctrl-C) to stop it.", flush=True)
  if not args.no_browser:
    open_browser(url)
  try:
    s.serve_forever(poll_interval=0.2)
  finally:
    s.server_close()
  return 0


def main(argv=None):
  args = parser().parse_args(argv)
  stop = threading.Event()

  def on_signal(*_):
    stop.set()

  def progress(fraction, message=""):
    if args.progress:
      sys.stderr.write(f"PROGRESS {float(fraction):.4f} {str(message).replace(chr(10), ' ')}\n")
      sys.stderr.flush()

  try:
    a = actions.Actions()
    if args.cmd == "gui":
      return gui(args, a)
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    # G1 / G2 may print while they read: stdout carries only the answer
    out, sys.stdout = sys.stdout, sys.stderr
    try:
      result, code = run(args, a, progress, stop.is_set)
    finally:
      sys.stdout = out
  except Exception as ex:
    message = "cancelled" if type(ex).__name__ == "Cancelled" else str(ex) if isinstance(ex, ReviewError) else f"{type(ex).__name__}: {ex}"
    if args.json:
      print(json.dumps({"error": message}))
    print("review: " + message, file=sys.stderr)
    return 2
  from server import clean
  print(json.dumps(clean(result)) if args.json else text(args.cmd, result))
  return code


if __name__ == "__main__":
  sys.exit(main())
