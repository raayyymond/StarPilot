"""Start-up guard of the pod supervisor: the pod software never runs on top of stock binaries that predate the upload-isolation code.

The isolation of pod data from the stock sinks is done in part by compiled stock code (`system/loggerd/loggerd`: the pod log socket routing of
common/swaglog.cc / hw.h; `system/loggerd/bootlog`: the text scrub). A device that runs older builds of those two would log pod data into the stock
sinks. That can happen by procedure (a stale committed binary, a failed or skipped build, a `git checkout` that restores an old file over a built
one: see BUILD.md), so the supervisor checks the binaries itself, once, before it starts any pod process (supervisor.main). A binary that is
missing or lacks one of its marker strings is a reason to REFUSE: no pod process starts, so no pod data is produced and nothing can leak (the pod
software fails closed). The same marker strings are the ones the device-release test group searches for (tests/isolation/release_markers.py; a
test keeps both lists equal).

`SIDEPOD_STOCK_ROOT` points the check at another `openpilot/` tree: a test hook (the PC test suites run beside the device binaries that are
left in the work tree); unset on a device.
"""
import os
import time

from openpilot.common import pod_isolation
from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.release import dev_env

ROOT_ENV = "SIDEPOD_STOCK_ROOT"
REFUSAL_FILE = "supervisor_refused.log"          # in <pod root>/log: podlogd, which owns podlog.txt, is not running when the supervisor refuses

# path under openpilot/ -> strings that only the isolation code compiles in (literals on purpose, as in tests/isolation/release_markers.py)
REQUIRED_MARKERS: dict[str, tuple[str, ...]] = {
  "system/loggerd/loggerd": ("/tmp/podlogmessage", "SIDEPOD_PROC"),
  "system/loggerd/bootlog": ("[scrub error]", "known_serials", "/tmp/podlogmessage"),
}


def stock_root() -> str:
  return dev_env(ROOT_ENV) or os.path.join(BASEDIR, "openpilot")


def problems(root: str | None = None) -> list[str]:
  """One sentence per stock binary that is missing, unreadable or lacks a marker string. Empty list: every binary carries the isolation code."""
  root = root or stock_root()
  out = []
  for rel, markers in REQUIRED_MARKERS.items():
    path = os.path.join(root, rel)
    try:
      with open(path, "rb") as f:
        data = f.read()
    except OSError as e:
      out.append(f"{rel} cannot be read ({e.strerror or e}): the stock build is missing")
      continue
    absent = [m for m in markers if m.encode() not in data]
    if absent:
      out.append(f"{rel} lacks the isolation marker(s) {absent}: it was built before the upload-isolation code")
  return out


def refusal_text(reasons: list[str]) -> str:
  return ("pod supervisor: REFUSING to start the pod processes (no pod data is produced): " + "; ".join(reasons) +
          ". Rebuild the stock binaries from this checkout on the device: openpilot/starpilot/sidepod/BUILD.md")


def refuse(reasons: list[str]) -> str:
  """Say why: stdout (the supervisor's stdout is <pod root>/log/stdout.log), the pod log socket (lost when podlogd is not running, which is the
  case here) and `<pod root>/log/supervisor_refused.log` (the line that is always there). Returns the text."""
  text = refusal_text(reasons)
  print(text, flush=True)
  try:
    from openpilot.starpilot.sidepod.podlog.log import podlog
    podlog.error(text)
  except Exception:
    pass
  try:
    d = os.path.join(pod_isolation.pod_root(), "log")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, REFUSAL_FILE), "a") as f:
      f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {text}\n")
  except OSError:
    pass
  return text
