"""Where the pod log tree lives: a sibling of the stock log root, never inside it (see UPLOADS.md)."""
import os
from pathlib import Path

from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths
from openpilot.starpilot.sidepod.release import dev_env

DEVICE_ROOT = "/data/media/0/podlog"

def pod_log_root() -> str:
  """POD_LOG_ROOT, else `<comma home>/media/0/podlog` on a PC and `/data/media/0/podlog` on the device."""
  if dev_env("POD_LOG_ROOT"):
    return dev_env("POD_LOG_ROOT")
  if PC:
    return str(Path(Paths.comma_home()) / "media" / "0" / "podlog")
  return DEVICE_ROOT


def inside(child: str, parent: str) -> bool:
  c, p = os.path.realpath(child), os.path.realpath(parent)
  return c == p or c.startswith(p.rstrip("/") + "/")
