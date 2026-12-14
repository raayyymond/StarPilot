"""DEVICE RELEASE check. Not in the default suite: run it ON THE DEVICE, after the first on-device build (BUILD.md; UPLOADS.md "Before any device test"):

    SIDEPOD_DEVICE_RELEASE=1 python3 -m pytest openpilot/starpilot/sidepod/tests/isolation/device_release -q

The `sidepod` branch is a source-build branch: it tracks no `prebuilt` flag and none of the committed aarch64 products of 2026-12-06 that the isolation
work changes the sources of, so the stock launcher (`launch_chffrplus.sh`) runs `build.py` (scons) at start and the device builds everything from the
checkout. This group proves, after that build, that the binaries the device runs carry the isolation code:

  - `loggerd`, `bootlog` and `podlinkd` exist and contain the marker strings that only the isolation code compiles in (a binary built before it has
    none: the check FAILS LOUDLY; a binary that is missing means the build did not finish, which is also a failure);
  - no `prebuilt` flag file is present (a flag, from any source, makes the next start skip the build) and git tracks neither it nor a stale product;
  - `cereal/services.h` equals the output of `services.py` (the table that keeps pod services out of rlog / qlog).

The same marker strings are required to exist in the isolation sources by `test_static.test_release_markers_exist_in_the_isolation_sources`
(default suite), and the pod supervisor refuses to start (`isolation_guard`) when `loggerd` or `bootlog` lacks them.
"""
import os
import subprocess
import sys
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.isolation.release_markers import DEVICE_BINARIES, UNTRACKED_ON_THIS_BRANCH

OP = Path(BASEDIR) / "openpilot"
HOWTO = "Build on the device and verify: sidepod/BUILD.md and podlog/UPLOADS.md, section 'Before any device test'."


def is_tracked(rel: str) -> bool:
  r = subprocess.run(["git", "ls-files", "--error-unmatch", rel], cwd=BASEDIR, capture_output=True, text=True)
  return r.returncode == 0


def missing_markers(entry) -> list[str]:
  data = (OP / entry["path"]).read_bytes()
  return [m for m in entry["markers"] if m.encode() not in data]


@pytest.mark.parametrize("entry", DEVICE_BINARIES, ids=[e["path"] for e in DEVICE_BINARIES])
def test_device_binary_carries_the_isolation_code(entry):
  path = OP / entry["path"]
  if not path.exists():
    pytest.fail(f"DEVICE RELEASE: {entry['path']} does not exist: the on-device build has not run or did not finish. {HOWTO}")
  missing = missing_markers(entry)
  assert not missing, (f"DEVICE RELEASE: {entry['path']} ({path.stat().st_size} bytes, built {path.stat().st_mtime:.0f}) was built BEFORE the "
                       f"upload-isolation code: markers absent: {missing}. A device running it logs pod data into the stock sinks. {HOWTO}")


def test_no_prebuilt_flag_file_on_the_device():
  """`launch_chffrplus.sh` runs `build.py` only when the file `prebuilt` is missing: with the flag the device runs whatever binaries are there."""
  assert not (Path(BASEDIR) / "prebuilt").exists(), f"DEVICE RELEASE: the file `prebuilt` exists: the next start would skip the build. `rm -f prebuilt`. {HOWTO}"


def test_git_tracks_neither_the_flag_nor_a_stale_product():
  tracked = [p for p in UNTRACKED_ON_THIS_BRANCH if is_tracked(p)]
  assert not tracked, (f"DEVICE RELEASE: git tracks {tracked}: a checkout or update restores them over the built files and scons calls them up to date "
                       f"(sidepod/BUILD.md). `git rm --cached` them in the source branch. {HOWTO}")


def test_services_header_equals_the_generator():
  header = OP / "cereal" / "services.h"
  assert header.exists(), f"DEVICE RELEASE: cereal/services.h was not generated (the build did not finish). {HOWTO}"
  r = subprocess.run([sys.executable, str(OP / "cereal" / "services.py")], capture_output=True, text=True, cwd=BASEDIR, timeout=120,
                     env={**os.environ, "PYTHONPATH": os.pathsep.join(filter(None, [BASEDIR, os.environ.get("PYTHONPATH", "")]))})
  assert r.returncode == 0, r.stderr[-1500:]
  assert header.read_text() == r.stdout, f"DEVICE RELEASE: cereal/services.h differs from `python3 cereal/services.py`: stale header. {HOWTO}"
