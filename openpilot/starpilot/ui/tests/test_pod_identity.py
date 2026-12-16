"""Preference-off identity of the stock UI, proved on fixed frames (no time-live sim).

`pod_identity_frames.py` renders the real shell views (3X large on-road and settings, comma 4 compact on-road and settings)
and the StarPort birds-eye HUD from fixed state with a frozen clock. Run it once per tree and compare the report files:

  ./dev python <tests>/pod_identity_frames.py large|compact|starport OUT          # this branch, preference off
  POD=gray ./dev python <tests>/pod_identity_frames.py large|compact|starport OUT # preference on, no pod connected
  (same command, no POD, in a checkout of the base commit)                        # base

This test renders the three sets itself (a GL window is needed: skipped on the device's headless run, a failure on a PC without a display):
  base = a scratch copy of the built runtime with the tracked sources put back to the commit BEFORE the pod UI (BASE_REV), this branch = the tree it runs in.
base == off byte for byte, and on differs from off only inside the pod widget's box. POD_IDENTITY_BASE / _OFF / _ON may point at existing
frame folders instead (then nothing is rendered).
"""
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests import strict

BASE_REV = "785b5e1960~1"                      # the parent of "U3: side-pod status icon and calibration widget"
ROOT = Path(__file__).resolve().parents[4]
FRAMES = Path(__file__).with_name("pod_identity_frames.py")
KINDS = ("large", "compact", "starport")


def _env_for(tree, pod):
  env = {k: v.replace(str(ROOT), str(tree)) for k, v in os.environ.items()}
  env.pop("POD", None)
  if pod:
    env["POD"] = pod
  env["SCALE"] = "1"
  return env


def _render(tree, script, out, pod=None):
  for kind in KINDS:
    done = subprocess.run([sys.executable, str(script), kind, str(out / kind)], cwd=tree, env=_env_for(tree, pod), capture_output=True, text=True, timeout=300)
    assert done.returncode == 0 and "done" in done.stdout, (kind, done.stdout[-500:], done.stderr[-1500:])


def _git_state(root):
  """what the read-only guard compares: HEAD commit, the branch (or detached), and the status of the tree"""
  def run(*args):
    done = subprocess.run(["git", "-C", str(root), *args], capture_output=True, text=True)
    return done.returncode, done.stdout, done.stderr
  return {"head": run("rev-parse", "HEAD"), "branch": run("symbolic-ref", "-q", "HEAD"), "status": run("status", "--porcelain")}


def _base_tree(scratch, root=ROOT, base_rev=BASE_REV):
  """the built runtime copied, its tracked sources put back to base_rev (ignored build products stay: the base UI needs no pod native code).

  Git NEVER runs inside the copy: the copy has no `.git` at all, and the only git commands that touch `root` are read-only (`diff --name-only`, `archive`).
  (An earlier form copied the `.git` FILE of a linked worktree and ran `git checkout -f --detach` in the copy; the copy shares the real git folder, so that
  moved the HEAD and the index of the worktree the tests run in.) The git state of `root` is compared before and after."""
  before = _git_state(root)
  tree = scratch / "base"
  tree.mkdir(parents=True)
  subprocess.run(["rsync", "-a", "--exclude=.git", f"{root}/", f"{tree}/"], check=True)
  # files the branch added after base_rev do not exist in the base: remove them (--no-renames: a rename is a delete plus an add)
  added = subprocess.run(["git", "-C", str(root), "diff", "--name-only", "-z", "--no-renames", "--diff-filter=A", base_rev, "HEAD"], check=True, capture_output=True).stdout
  for name in filter(None, added.decode().split("\0")):
    (tree / name).unlink(missing_ok=True)
  # every file of base_rev written over the copy (tracked sources put back; files the branch deleted come back)
  with subprocess.Popen(["git", "-C", str(root), "archive", base_rev], stdout=subprocess.PIPE) as archive:
    subprocess.run(["tar", "-x", "-C", str(tree)], stdin=archive.stdout, check=True)
    archive.stdout.close()
  assert archive.returncode == 0, "git archive failed"
  # compiled products (.so) are not sources: the runtime's own build replaces whatever binary the base commit tracked (an old prebuilt one does not load)
  subprocess.run(["rsync", "-a", "--exclude=.git", "--include=*/", "--include=*.so", "--include=*.so.*", "--exclude=*", f"{root}/", f"{tree}/"], check=True)
  assert _git_state(root) == before, "building the base tree changed the git state of the tree the tests run in"
  return tree


@pytest.fixture(scope="module")
def sets():
  given = [os.environ.get(k) for k in ("POD_IDENTITY_BASE", "POD_IDENTITY_OFF", "POD_IDENTITY_ON")]
  if all(given):
    yield tuple(given)
    return
  if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
    strict.skip_missing_tool("no display for a GL window (identity frames)")
  with tempfile.TemporaryDirectory(prefix="pod_identity_") as scratch:
    scratch = Path(scratch)
    tree = _base_tree(scratch)
    script = scratch / "pod_identity_frames.py"
    shutil.copy(FRAMES, script)
    _render(tree, script, scratch / "base_frames")
    _render(ROOT, script, scratch / "off")
    _render(ROOT, script, scratch / "on", pod="gray")
    yield scratch / "base_frames", scratch / "off", scratch / "on"


def _frames(root):
  return {p.relative_to(root).as_posix(): p for p in sorted(Path(root).glob("*/*.png"))}


def test_preference_off_frames_are_byte_identical_to_the_base_commit(sets):
  base, off = _frames(sets[0]), _frames(sets[1])
  assert base and set(base) == set(off)
  for name in base:
    assert base[name].read_bytes() == off[name].read_bytes(), name


def test_preference_on_without_a_pod_differs_only_inside_the_widget_box(sets):
  from PIL import Image, ImageChops
  from openpilot.starpilot.ui import onroad_customization as customization, pod_icon
  off, on = _frames(sets[1]), _frames(sets[2])
  assert set(off) == set(on)
  for key in off:
    name = key.split("/")[-1]
    profile = "large" if name.startswith("large") else "compact"
    a, b = Image.open(off[key]).convert("RGB"), Image.open(on[key]).convert("RGB")
    box = ImageChops.difference(a, b).getbbox()
    if "settings" in name:
      assert box is None, name        # the settings fixture is built outside the on-road state: unchanged
      continue
    if name.startswith("starport"):
      assert box is not None, name    # the HUD draws the corners; checked by test_birds_eye_hud_pods
      continue
    if name == "compact_onroad_alert_small.png":
      assert box is None, name        # the comma 4 hides the pair under any alert, by design
      continue
    assert box is not None, f"{name}: the enabled widget drew nothing"
    place = customization.PROFILES[profile]["widgets"][customization.POD_WIDGET]["default"]
    width, height = pod_icon.widget_size(profile)
    margin = 4
    left, top, right, bottom = place["x"] - margin, place["y"] - margin, place["x"] + width + margin, place["y"] + height + margin
    assert left <= box[0] and top <= box[1] and box[2] <= right and box[3] <= bottom, (name, box, (left, top, right, bottom))
