"""DEVICE RELEASE check (re-check 3, item 6b). Not in the default suite: run it with

    SIDEPOD_DEVICE_RELEASE=1 ./dev pytest openpilot/starpilot/sidepod/tests/isolation/device_release -q

The committed prebuilt aarch64 binaries that must carry the upload-isolation code are searched for marker strings that only that code compiles
in. A binary built before the isolation code (loggerd and bootlog of 2026-12-06) has none of them: the check FAILS LOUDLY. It cannot be fixed on a
PC (no aarch64 toolchain): rebuild on the device, see `podlog/UPLOADS.md`, section "Before any device test". The tracked `prebuilt` flag makes a
device skip `build.py` and run the committed binaries as they are, so a stale binary there is a stale device.

The same marker strings are required to exist in the isolation sources by `test_static.test_release_markers_exist_in_the_isolation_sources`
(default suite), so a marker cannot rot unnoticed.
"""
import subprocess
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.isolation.release_markers import DEVICE_BINARIES

OP = Path(BASEDIR) / "openpilot"
HOWTO = "Rebuild on the device and verify: podlog/UPLOADS.md, section 'Before any device test'."


def is_tracked(path: Path) -> bool:
  r = subprocess.run(["git", "ls-files", "--error-unmatch", str(path)], cwd=BASEDIR, capture_output=True, text=True)
  return r.returncode == 0


def missing_markers(entry) -> list[str]:
  data = (OP / entry["path"]).read_bytes()
  return [m for m in entry["markers"] if m.encode() not in data]


@pytest.mark.parametrize("entry", DEVICE_BINARIES, ids=[e["path"] for e in DEVICE_BINARIES])
def test_device_binary_carries_the_isolation_code(entry):
  path = OP / entry["path"]
  if not path.exists():
    if entry["tracked"]:
      pytest.fail(f"DEVICE RELEASE: {entry['path']} is a committed device binary and is missing. {HOWTO}")
    pytest.skip(f"{entry['path']} is built on the device (not committed); verify it there: {HOWTO}")
  missing = missing_markers(entry)
  assert not missing, (f"DEVICE RELEASE: {entry['path']} ({path.stat().st_size} bytes, built {path.stat().st_mtime:.0f}) was built BEFORE the "
                       f"upload-isolation code: markers absent: {missing}. A device running it logs pod data into the stock sinks. {HOWTO}")


def test_the_tracked_prebuilt_flag_does_not_hide_a_stale_binary():
  """`launch_chffrplus.sh` runs `build.py` only when the file `prebuilt` is missing; the flag is committed, so a device runs the committed binaries."""
  flag = Path(BASEDIR) / "prebuilt"
  stale = [e["path"] for e in DEVICE_BINARIES if (OP / e["path"]).exists() and missing_markers(e)]
  if is_tracked(flag) and stale:
    pytest.fail(f"DEVICE RELEASE: `prebuilt` is tracked in git, so a device will NOT rebuild; it runs the committed stale binaries {stale}. "
                f"Delete the stale binaries from the tree and the commit, and remove the flag on the device before its first start. {HOWTO}")
