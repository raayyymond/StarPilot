#!/usr/bin/env python3
"""Copy one drive from the comma to this PC (../DRIVE_DAY.md): the pod recording, the snapshots and the stock drive LOG files.

  python3 drive_copy.py --dest DIR [--list] [--route ROUTE ...]

Plain Python, no openpilot needed. On the comma it only lists and reads; nothing there is written or deleted. Never a stock video:
of the stock log folders only the names in STOCK_LOGS are looked at. Every file is checked by sha256. Run it again after a broken transfer:
finished files are skipped and a half file is continued. A file that is still being appended to (the pod's own
parked log) is copied up to the size it had when the copy started.
"""
import argparse
import hashlib
import json
import os
import shlex
import shutil
import subprocess
import sys
import time
from pathlib import Path

POD_ROOT = "/data/media/0/podlog"
STOCK_ROOT = "/data/media/0/realdata"
SHEET = "/data/sidepod-wt/drive_sheet.txt"       # the owner's numbers: copied as they are at copy time (end heights may be written later)
STOCK_LOGS = ("rlog", "rlog.zst", "rlog.bz2", "qlog", "qlog.zst", "qlog.bz2")
SPARE_BYTES = 500_000_000            # stays free on the PC
LIVE_S = 20                          # a drive file written this recently: the drive is still being recorded
SAME_DRIVE_S = 12 * 3600             # start snapshots this close to the newest one belong to the same drive day

# runs on the comma (python3 from stdin, so nothing is stored there): names, sizes and times only
LIST_SCRIPT = r'''
import json, os, re, sys, time
pod_root, stock_root, stock_logs, sheet = sys.argv[1], sys.argv[2], sys.argv[3].split(","), sys.argv[4]
seg = re.compile(r"(.+)--(0|[1-9][0-9]{0,5})")
def entry(root, path):
  st = os.lstat(path)
  return {"path": os.path.relpath(path, root), "size": st.st_size, "mtime": st.st_mtime}
def walk(root, top):
  out = []
  for base, _, names in os.walk(top):
    for n in sorted(names):
      p = os.path.join(base, n)
      if os.path.isfile(p) and not os.path.islink(p) and not n.endswith(".tmp"):
        out.append(entry(root, p))
  return out
pod = []
for name in sorted(os.listdir(pod_root)):
  top = os.path.join(pod_root, name)
  if os.path.isdir(top) and (seg.fullmatch(name) or name in ("drive", "log")):
    pod += walk(pod_root, top)
stock = []
for name in sorted(os.listdir(stock_root)) if os.path.isdir(stock_root) else []:
  if seg.fullmatch(name):
    for n in stock_logs:
      p = os.path.join(stock_root, name, n)
      if os.path.isfile(p):
        stock.append(entry(stock_root, p))
sheets = [entry(os.path.dirname(sheet), sheet)] if os.path.isfile(sheet) else []
print(json.dumps({"now": time.time(), "pod": pod, "stock": stock, "sheet": sheets}))
'''

# runs on the comma: the bytes [offset, size) of one file, or their sha256 of [0, size). One program and no pipe, so that a file that is gone,
# unreadable or shorter than listed is a failed command and never an empty or cut answer.
READ_SCRIPT = r'''
import hashlib, os, sys
os.nice(10)
mode, path, offset, size = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
h = hashlib.sha256()
with open(path, "rb") as f:
  f.seek(offset)
  left = size - offset
  while left > 0:
    chunk = f.read(min(left, 1 << 20))
    if not chunk:
      sys.exit(f"{path} is shorter than the {size} bytes listed")
    left -= len(chunk)
    if mode == "read":
      sys.stdout.buffer.write(chunk)
    else:
      h.update(chunk)
if mode == "sha256":
  print(h.hexdigest())
'''


class Comma:
  def __init__(self, ssh: str, host: str):
    self.cmd = [*shlex.split(ssh), host]

  def run(self, command: str, stdin: bytes = b"") -> bytes:
    r = subprocess.run([*self.cmd, command], input=stdin, capture_output=True)
    if r.returncode:
      raise RuntimeError(f"comma command failed ({r.returncode}): {r.stderr.decode(errors='replace').strip()[-400:]}")
    return r.stdout

  def listing(self, pod_root: str, stock_root: str, sheet: str) -> dict:
    args = " ".join(shlex.quote(x) for x in (pod_root, stock_root, ",".join(STOCK_LOGS), sheet))
    return json.loads(self.run(f"nice python3 - {args}", LIST_SCRIPT.encode()))

  def _read_command(self, mode: str, path: str, offset: int, size: int) -> str:
    return f"nice python3 - {mode} {shlex.quote(path)} {offset} {size}"

  def sha256(self, path: str, size: int) -> str:
    """Of the first `size` bytes."""
    return self.run(self._read_command("sha256", path, 0, size), READ_SCRIPT.encode()).split()[0].decode()

  def read(self, path: str, offset: int, size: int, out) -> None:
    p = subprocess.Popen([*self.cmd, self._read_command("read", path, offset, size)], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
      p.stdin.write(READ_SCRIPT.encode())
      p.stdin.close()
      shutil.copyfileobj(p.stdout, out, 1 << 20)
    finally:
      p.stdout.close()
      code = p.wait()
    if code:
      raise RuntimeError(f"transfer of {path} failed (exit {code}): the file is gone or cut short, or the link broke; run the command again")


def top(f: dict) -> str:
  return f["path"].split("/", 1)[0]


def route_of(segment: str) -> str | None:
  route, sep, number = segment.rpartition("--")
  return route if sep and number.isdigit() and not segment.startswith("offroad_") else None


def drive_since(listing: dict) -> float | None:
  """When the drive started: the first `start` snapshot of the newest drive day."""
  starts = [f["mtime"] for f in listing["pod"] if top(f) == "drive" and f["path"].rsplit("/", 1)[-1].startswith("snapshot_start_")]
  if not starts:
    return None
  return min(t for t in starts if t >= max(starts) - SAME_DRIVE_S)


def select(listing: dict, routes: list[str]) -> tuple[list[dict], list[str]]:
  """-> (files to copy, routes). Named routes, else every route written since the drive's start snapshot."""
  since = None
  if not routes:
    since = drive_since(listing)
    if since is None:
      raise RuntimeError("no start snapshot on the comma: name the routes with --route (--list shows them)")
    routes = sorted({r for f in listing["pod"] if f["mtime"] >= since and (r := route_of(top(f)))})
  if not routes:
    raise RuntimeError("no pod recording since the start snapshot")
  unknown = [r for r in routes if not any(route_of(top(f)) == r for f in listing["pod"])]
  if unknown:
    raise RuntimeError(f"no pod recording of: {', '.join(unknown)}")
  if since is None:                              # named routes: the parked and snapshot files from their time on
    since = min(f["mtime"] for f in listing["pod"] if route_of(top(f)) in routes)
  picked = []
  for f in listing["pod"]:
    name = top(f)
    if route_of(name) in routes:
      keep = True
    elif name == "drive":
      keep = f["mtime"] >= since - 3600 or f["path"].split("/")[1] in routes
    elif name == "log":
      keep = True
    else:
      keep = name.startswith("offroad_") and f["mtime"] >= since
    if keep:
      picked.append({**f, "side": "pod"})
  picked += [{**f, "side": "stock"} for f in listing["stock"] if route_of(top(f)) in routes]
  picked += [{**f, "side": "sheet"} for f in listing["sheet"]]
  return picked, routes


def still_recording(files: list[dict], now: float) -> list[str]:
  return [f["path"] for f in files if route_of(top(f)) and now - f["mtime"] < LIVE_S]


def route_number(route: str) -> int | None:
  """The comma counts its routes: `<number in hex>--<random>`."""
  head = route.split("--", 1)[0]
  return int(head, 16) if len(head) == 8 and all(c in "0123456789abcdef" for c in head) else None


def left_out(listing: dict, routes: list[str]) -> list[str]:
  """What to say about the routes the default choice (by file time) did not take. A wrong comma clock can leave a route of the drive out: one
  that was recorded AFTER a taken one (by its number) is certainly such a case; the newest earlier one is shown with its date to be checked."""
  newest: dict[str, float] = {}
  for f in listing["pod"]:
    if r := route_of(top(f)):
      newest[r] = max(f["mtime"], newest.get(r, f["mtime"]))
  taken = [n for r in routes if (n := route_number(r)) is not None]
  if not taken:
    return []
  dated = lambda r: time.strftime("%Y-%m-%d %H:%M", time.localtime(newest[r]))   # noqa: E731
  others = sorted((n, r) for r in newest if r not in routes and (n := route_number(r)) is not None)
  out = [f"WARNING: {r} is left out although it was recorded after {min(routes)} (dated {dated(r)}): the comma's clock jumped; add --route {r}"
         for n, r in others if n > min(taken)]
  if earlier := [r for n, r in others if n < min(taken)]:
    out.append(f"not taken: {len(earlier)} earlier route(s), the newest {earlier[-1]} dated {dated(earlier[-1])}; if it belongs to this drive, add --route")
  return out


def local_path(dest: Path, f: dict) -> Path:
  parts = f["path"].split("/")
  if f["path"].startswith("/") or ".." in parts or any(c in f["path"] for c in '\\:*?"<>|'):
    raise RuntimeError(f"unexpected file name on the comma: {f['path']!r}")
  return dest.joinpath(f["side"], *parts)


def file_sha256(path: Path) -> str:
  h = hashlib.sha256()
  with open(path, "rb") as fh:
    while chunk := fh.read(1 << 20):
      h.update(chunk)
  return h.hexdigest()


def missing_bytes(dest: Path, files: list[dict]) -> int:
  total = 0
  for f in files:
    done = local_path(dest, f)
    part = done.with_name(done.name + ".part")
    if done.is_file() and done.stat().st_size == f["size"]:
      continue
    have = part.stat().st_size if part.is_file() else 0
    total += f["size"] - (have if have <= f["size"] else 0)
  return total


def copy_file(comma: Comma, remote: str, f: dict, dest: Path) -> str:
  done = local_path(dest, f)
  part = done.with_name(done.name + ".part")
  done.parent.mkdir(parents=True, exist_ok=True)
  want = comma.sha256(remote, f["size"])
  if done.is_file() and done.stat().st_size == f["size"] and file_sha256(done) == want:
    return want
  for attempt in (1, 2):
    have = part.stat().st_size if part.is_file() else 0
    if have > f["size"]:
      have = 0
    with open(part, "ab" if have else "wb") as out:
      if have < f["size"]:
        comma.read(remote, have, f["size"], out)
    if part.stat().st_size != f["size"]:
      raise RuntimeError(f"{remote}: received {part.stat().st_size} of {f['size']} bytes: run the command again")
    if file_sha256(part) == want:
      os.replace(part, done)
      return want
    part.unlink()                                # a wrong half file: once more from the beginning
  raise RuntimeError(f"sha256 of {remote} does not match after {attempt} tries")


def default_ssh() -> str:
  return "ssh.exe" if os.name != "nt" and shutil.which("ssh.exe") else "ssh"      # WSL uses the Windows keys


def main(argv=None) -> int:
  p = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
  p.add_argument("--dest", type=Path, help="folder on this PC")
  p.add_argument("--route", action="append", default=[], help="copy this route (may be repeated); default: the drive of the start snapshot")
  p.add_argument("--list", action="store_true", help="only show what would be copied, and every route on the comma")
  p.add_argument("--host", default="comma")
  p.add_argument("--ssh", default=default_ssh())
  p.add_argument("--pod-root", default=POD_ROOT)
  p.add_argument("--stock-root", default=STOCK_ROOT)
  p.add_argument("--sheet", default=SHEET, help="the sheet file on the comma")
  a = p.parse_args(argv)
  if not a.list and a.dest is None:
    p.error("--dest is needed")
  comma = Comma(a.ssh, a.host)
  try:
    listing = comma.listing(a.pod_root, a.stock_root, a.sheet)
    if a.list:
      for route in sorted({r for f in listing["pod"] if (r := route_of(top(f)))}):
        mine = [f for f in listing["pod"] if route_of(top(f)) == route]
        print(f"route {route}: {sum(f['size'] for f in mine) / 1e6:.0f} MB, {len({top(f) for f in mine})} segments")
    files, routes = select(listing, a.route)
    roots = {"pod": a.pod_root, "stock": a.stock_root, "sheet": os.path.dirname(a.sheet)}
    print(f"routes: {', '.join(routes)}")
    for line in [] if a.route else left_out(listing, routes):
      print(f"  {line}")
    for side, what in (("pod", "pod recording and snapshots"), ("stock", "stock drive logs")):
      mine = [f for f in files if f["side"] == side]
      print(f"  {what}: {len(mine)} files, {sum(f['size'] for f in mine) / 1e6:.0f} MB")
    for route in routes:
      pod = {top(f) for f in files if f["side"] == "pod" and route_of(top(f)) == route}
      logged = {top(f) for f in files if f["side"] == "stock" and f["path"].rsplit("/", 1)[-1].startswith("rlog")}
      if pod - logged:
        print(f"  WARNING: {len(pod - logged)} of {len(pod)} segments of {route} have no full stock log (rlog) on the comma")
    if not listing["sheet"]:
      print(f"  WARNING: no sheet file on the comma ({a.sheet})")
    if a.list:
      return 0
    live = still_recording(listing["pod"] + listing["stock"], listing["now"])      # any drive, not only the ones asked for
    if live:
      raise RuntimeError(f"still being recorded ({live[0]}): switch the ignition off, wait {LIVE_S} s, run again")
    a.dest.mkdir(parents=True, exist_ok=True)
    need, free = missing_bytes(a.dest, files), shutil.disk_usage(a.dest).free
    print(f"to transfer: {need / 1e6:.0f} MB, free in {a.dest}: {free / 1e6:.0f} MB")
    if need + SPARE_BYTES > free:
      raise RuntimeError("not enough space on this PC: nothing copied")
    done = []
    for i, f in enumerate(files, 1):
      print(f"[{i}/{len(files)}] {f['side']}/{f['path']} ({f['size'] / 1e6:.1f} MB)", flush=True)
      sha = copy_file(comma, f"{roots[f['side']]}/{f['path']}", f, a.dest)
      done.append({"side": f["side"], "path": f["path"], "size": f["size"], "sha256": sha})
    with open(a.dest / "manifest.json", "w") as out:
      json.dump({"routes": routes, "files": done}, out, indent=1)
  except (RuntimeError, OSError, ValueError) as e:
    print(f"STOPPED: {e}", file=sys.stderr)
    return 1
  print(f"done: {len(done)} files verified by sha256 -> {a.dest}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
