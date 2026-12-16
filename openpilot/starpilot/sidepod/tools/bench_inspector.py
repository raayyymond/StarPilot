#!/usr/bin/env python3
"""Development-only: the Galaxy page `#/sidepod` (the pod inspector) served from a side folder, on a port you choose, against a pod log root you
choose.  No stock service is started or touched: it is `galaxy.server.make_server` with its own access owner (a password it makes in
<state-dir>), the log roots and the parameter store (PARAMS_ROOT) forced to the folders you name, and no drive-history thread, no cloud, no hotspot,
no stock Galaxy credential, no stock sentry / pairing state.

  python -m openpilot.starpilot.sidepod.tools.bench_inspector --port 8099 --pod-root DIR --log-root DIR --state-dir DIR

  --pod-root   the pod log tree (`POD_LOG_ROOT`: podlog.<k>.zst, segment.json, pod_*.hevc)
  --log-root   the stock-style log root the route list is read against (`LOG_ROOT`; the recorder's empty `<route>--<n>` folders)
  --state-dir  where this server keeps its access record, pairing folder, private parameter store and `password.txt` (mode 0600; the password is never printed)

Listens on 127.0.0.1 only (the page answers local connections only; from a PC reach the comma with `ssh -L PORT:127.0.0.1:PORT`).
On the comma it refuses any folder outside /data/sidepod-wt.  Pictures need a video decoder (ffmpeg / PyAV): without one the page says so (the
comma has none); run it on the PC copy of the recording for pictures.  The release builder strips this folder.
"""
import argparse
import os
import secrets
import sys
from pathlib import Path

SIDE_FOLDER = "/data/sidepod-wt"
PASSWORD_FILE = "password.txt"


def on_device() -> bool:
  return os.path.isfile("/AGNOS")


def refusal(pod_root, log_root, state_dir, device=None) -> str | None:
  """Why this must not start, or None."""
  from openpilot.starpilot.sidepod import release
  if release.is_release() or release.release_file_present():
    return "bench_inspector: refusing to start: this is a release build (a development tool)"
  device = on_device() if device is None else device
  for name, d in (("--pod-root", pod_root), ("--log-root", log_root)):
    if not d or not os.path.isdir(d):
      return f"bench_inspector: {name} {d!r} is not a folder"
  if device:
    for name, d in (("--pod-root", pod_root), ("--log-root", log_root), ("--state-dir", state_dir)):
      real = os.path.realpath(d)
      if not (real + "/").startswith(SIDE_FOLDER + "/"):
        return f"bench_inspector: refusing: {name} {d!r} is outside {SIDE_FOLDER} (this device's side folder)"
  if os.path.realpath(pod_root) == os.path.realpath(log_root):
    return "bench_inspector: --pod-root and --log-root must be different folders"
  return None


class _Unavailable:
  """Stands in for a stock owner that would create state in the device's stock folders (Params, `persist/starpilot/...`): answers nothing, starts nothing."""

  def start(self):
    pass

  def close(self):
    pass

  def snapshot(self):
    return {}

  def download(self):
    raise OSError("not available on a bench inspector")


def make(pod_root, log_root, state_dir, port):
  """-> (server, password file).  Sets POD_LOG_ROOT / LOG_ROOT for this process (the readers of the inspector take them from there)."""
  os.environ["POD_LOG_ROOT"] = os.path.realpath(pod_root)
  os.environ["LOG_ROOT"] = os.path.realpath(log_root)
  os.makedirs(state_dir, mode=0o700, exist_ok=True)
  # the Galaxy code builds `Params()` objects (and imports a stock UI module that does): without a private root they would create files in the device's
  # real parameter store, so the parameters of this server live in the state folder
  os.environ["PARAMS_ROOT"] = os.path.join(os.path.realpath(state_dir), "params")
  from openpilot.starpilot.galaxy.access import AccessStatus, GalaxyAccessOwner
  from openpilot.starpilot.galaxy.remote import RemotePairing
  from openpilot.starpilot.galaxy.server import make_server
  owner = GalaxyAccessOwner(Path(state_dir) / "access")
  path = os.path.join(state_dir, PASSWORD_FILE)
  if owner.status().status != AccessStatus.CONFIGURED_LOCAL or not os.path.isfile(path):
    password = secrets.token_urlsafe(12)
    if not owner.configure(password, lambda: True):
      raise RuntimeError("the bench access record could not be written")
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
      f.write(password + "\n")
  return make_server(port=port, host="127.0.0.1", owner=owner,
                     remote_pairing=RemotePairing(Path(state_dir) / "pairing"), notifications=_Unavailable(), training_results=_Unavailable()), path


def main(argv=None) -> int:
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  ap.add_argument("--port", type=int, required=True)
  ap.add_argument("--pod-root", required=True)
  ap.add_argument("--log-root", required=True)
  ap.add_argument("--state-dir", required=True)
  args = ap.parse_args(argv)
  why = refusal(args.pod_root, args.log_root, args.state_dir)
  if why:
    sys.stderr.write(why + "\n")
    return 2
  server, path = make(args.pod_root, args.log_root, args.state_dir, args.port)
  with server:
    print(f"bench_inspector: http://127.0.0.1:{server.server_port}/#/sidepod  (password in {path})", flush=True)
    try:
      server.serve_forever()
    except KeyboardInterrupt:
      pass
  return 0


if __name__ == "__main__":
  sys.exit(main())
