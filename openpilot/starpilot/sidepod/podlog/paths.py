"""Where the pod log tree lives: a sibling of the stock log root, never inside it (see UPLOADS.md)."""
import os
from pathlib import Path

from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths

DEVICE_ROOT = "/data/media/0/podlog"

# Words that mark text as pod-related for the log sinks that must not carry it (swaglog, managerState, procLog, getMessage, bootlog).
# The ONE definition is pod_markers.txt (one lowercase word per line, no blank lines, no comments): the C++ bootlog
# (system/loggerd/bootlog.cc) reads the same file, so the Python and the C++ filter cannot drift apart.
MARKERS_FILE = Path(__file__).with_name("pod_markers.txt")
POD_MARKERS = tuple(line.strip().lower() for line in MARKERS_FILE.read_text().splitlines() if line.strip())


def pod_log_root() -> str:
  """POD_LOG_ROOT, else `<comma home>/media/0/podlog` on a PC and `/data/media/0/podlog` on the device."""
  if os.environ.get("POD_LOG_ROOT"):
    return os.environ["POD_LOG_ROOT"]
  if PC:
    return str(Path(Paths.comma_home()) / "media" / "0" / "podlog")
  return DEVICE_ROOT


def is_pod_service(name: str) -> bool:
  return name.lower().startswith("pod")


def is_pod_text(text: str) -> bool:
  low = text.lower()
  return any(m in low for m in POD_MARKERS)


def is_pod_process(name: str = "", exe: str = "", cmdline=()) -> bool:
  """A process of the side-pod stack (daemon name, executable or command line)."""
  if name.lower().startswith(("pod", "sidepod")):
    return True
  return is_pod_text(" ".join((name, exe, *cmdline)))


def inside(child: str, parent: str) -> bool:
  c, p = os.path.realpath(child), os.path.realpath(parent)
  return c == p or c.startswith(p.rstrip("/") + "/")
