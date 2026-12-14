"""The `sidepod` branch is a source-build branch (sidepod/BUILD.md): the device builds it with the stock path (`launch_chffrplus.sh` -> `build.py` ->
scons). Default suite, no device needed.
"""
import subprocess
import sys
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.starpilot.sidepod.tests.isolation.release_markers import UNTRACKED_ON_THIS_BRANCH


def tracked_files() -> set[str]:
  if ".host_runtime" in Path(BASEDIR).parts:
    pytest.skip("`./dev` runs in a synced copy whose own git index is not the branch's: run this file in the checkout (or a clean clone)")
  r = subprocess.run(["git", "ls-files", "-z"], cwd=BASEDIR, capture_output=True, text=True)
  if r.returncode != 0:
    pytest.skip("not a git work tree")
  return set(filter(None, r.stdout.split("\0")))


def test_the_branch_tracks_no_prebuilt_flag_and_no_stale_isolation_product():
  tracked = tracked_files()
  if not tracked:
    pytest.skip("empty index")
  bad = [p for p in UNTRACKED_ON_THIS_BRANCH if p in tracked]
  assert not bad, (f"tracked, but produced by the on-device build: {bad}. With `prebuilt` the launcher skips the build; a tracked product is restored by "
                   f"git over the built one and scons calls it up to date (BUILD.md, 'Why the stale binaries are removed').")


def test_the_launcher_still_builds_when_prebuilt_is_missing():
  """The stock path this branch relies on: build.py runs when `prebuilt` is absent. If the stock launcher changes, BUILD.md is wrong: fail here."""
  text = (Path(BASEDIR) / "launch_chffrplus.sh").read_text()
  assert 'if [ ! -f "$DIR/prebuilt" ]; then\n    ./build.py\n  fi\n  ./manager.py' in text


def test_the_device_built_products_are_ignored_by_git():
  """A device build leaves no untracked noise: the products the build creates are git-ignored."""
  for rel in ("openpilot/starpilot/sidepod/podlinkd/podlinkd", "openpilot/system/loggerd/loggerd", "openpilot/system/loggerd/bootlog",
              "openpilot/common/libcommon.a", "openpilot/common/libparams_c.so", "openpilot/cereal/libcereal.a"):
    assert subprocess.run(["git", "check-ignore", "-q", "--no-index", rel], cwd=BASEDIR).returncode == 0, f"{rel} is not git-ignored"


# ---- the evidence of BUILD.md, "Why the stale binaries are removed": what scons does with a committed product (same Decider as SConstruct:19)
def scons(cwd: Path):
  r = subprocess.run([sys.executable, "-m", "SCons", "-Q"], cwd=cwd, capture_output=True, text=True, timeout=120)
  return r.returncode, r.stdout + r.stderr


def make_project(tmp_path, action="cp $SOURCE $TARGET"):
  (tmp_path / "SConstruct").write_text(f"Decider('MD5-timestamp')\nEnvironment().Command('out.bin', 'src.txt', '{action}')\n")
  (tmp_path / "src.txt").write_text("source v1")


def test_scons_rebuilds_a_committed_target_when_it_has_no_signature_database(tmp_path):
  make_project(tmp_path)
  (tmp_path / "out.bin").write_text("STALE COMMITTED")                       # E1: a fresh clone: the file is there, the .sconsign.dblite is not
  assert scons(tmp_path)[0] == 0
  assert (tmp_path / "out.bin").read_text() == "source v1"


def test_scons_calls_a_restored_stale_target_up_to_date_when_the_database_knows_the_sources(tmp_path):
  make_project(tmp_path)
  assert scons(tmp_path)[0] == 0 and (tmp_path / "out.bin").read_text() == "source v1"
  (tmp_path / "out.bin").write_text("STALE COMMITTED")                       # E3: `git checkout` / the updater restores the committed file
  code, out = scons(tmp_path)
  assert code == 0 and "up to date" in out
  assert (tmp_path / "out.bin").read_text() == "STALE COMMITTED", "this is why the stale products are not committed on this branch"


def test_a_failed_scons_build_deletes_its_target_and_exits_nonzero(tmp_path):
  make_project(tmp_path, action="false")
  (tmp_path / "out.bin").write_text("STALE COMMITTED")                       # E6: a target scons reached; one it never reached would keep its file
  code, _ = scons(tmp_path)
  assert code != 0 and not (tmp_path / "out.bin").exists()
