"""Preference-off identity of the stock UI, proved on fixed frames (no time-live sim).

`pod_identity_frames.py` renders the real shell views (3X large on-road and settings, comma 4 compact on-road and settings)
and the StarPort birds-eye HUD from fixed state with a frozen clock. Run it once per tree and compare the report files:

  ./dev python <tests>/pod_identity_frames.py large|compact|starport OUT          # this branch, preference off
  POD=gray ./dev python <tests>/pod_identity_frames.py large|compact|starport OUT # preference on, no pod connected
  (same command, no POD, in a checkout of the base commit)                        # base

This test renders the three sets itself on an X server of its own (Xvfb, no desktop display needed: without Xvfb it is skipped on the device and a failure
on a PC):
  base = a scratch copy of the built runtime with the tracked sources put back to BASE_REV, the stock side of the last merge of stock UI (so it must move with
  every later such merge, or stock's own changes read as differences), this branch = the tree it runs in.
base == off byte for byte, and on differs from off only inside the pod widget's box; with a car beside, a lane-change alert differs only
by the tile in its slot. POD_IDENTITY_BASE / _OFF / _ON / _SLOT may point at existing
frame folders instead (then nothing is rendered).
"""
import contextlib
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.tests import strict

BASE_REV = "4394ae13b6"                       # the stock side of the last merge of stock UI (7c9cc2bb0a): move it with every such merge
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


def _render(tree, script, out, pod=None, kinds=KINDS):
  for kind in kinds:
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


@contextlib.contextmanager
def _display():
  """an X server of its own (Xvfb picks a free number): the test namespace hides the desktop's socket, and a window on a missing display segfaults"""
  r, w = os.pipe()
  server = subprocess.Popen(["Xvfb", "-displayfd", str(w), "-screen", "0", "2400x1400x24", "-nolisten", "tcp"], pass_fds=(w,), stderr=subprocess.DEVNULL)
  os.close(w)
  try:
    with os.fdopen(r) as said, pytest.MonkeyPatch.context() as patch:
      number = said.readline().strip()
      assert number, "Xvfb did not start"
      patch.setenv("DISPLAY", f":{number}")
      patch.delenv("WAYLAND_DISPLAY", raising=False)
      yield
  finally:
    server.terminate()
    server.wait(10)


@pytest.fixture(scope="module")
def sets():
  given = [os.environ.get(k) for k in ("POD_IDENTITY_BASE", "POD_IDENTITY_OFF", "POD_IDENTITY_ON", "POD_IDENTITY_SLOT")]
  if all(given):
    yield tuple(given)
    return
  if not shutil.which("Xvfb"):
    strict.skip_missing_tool("no Xvfb (identity frames)")
  with tempfile.TemporaryDirectory(prefix="pod_identity_") as scratch, _display():
    scratch = Path(scratch)
    tree = _base_tree(scratch)
    script = scratch / "pod_identity_frames.py"
    shutil.copy(FRAMES, script)
    _render(tree, script, scratch / "base_frames")
    _render(ROOT, script, scratch / "off")
    _render(ROOT, script, scratch / "on", pod="gray")
    _render(ROOT, script, scratch / "slot", pod="occupied", kinds=("compact",))    # a car on the left, the right side free
    yield scratch / "base_frames", scratch / "off", scratch / "on", scratch / "slot"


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
    if name == "compact_onroad_alert_small.png" or name.startswith("compact_lane_"):
      assert box is None, name        # the comma 4 hides the pair under any alert, and a side that never had a pod has no tile
      continue
    assert box is not None, f"{name}: the enabled widget drew nothing"
    place = customization.PROFILES[profile]["widgets"][customization.POD_WIDGET]["default"]
    width, height = pod_icon.widget_size(profile)
    margin = 4
    left, top, right, bottom = place["x"] - margin, place["y"] - margin, place["x"] + width + margin, place["y"] + height + margin
    assert left <= box[0] and top <= box[1] and box[2] <= right and box[3] <= bottom, (name, box, (left, top, right, bottom))


def test_a_lane_change_alert_gains_only_the_signalled_side_tile(sets):
  """the comma four's real view, pods off against a car on the left: the tile in its slot and not one pixel of stock elsewhere"""
  from PIL import Image, ImageChops
  off, slot = _frames(sets[1]), _frames(sets[3])
  # per frame: the box (left, top, right, bottom) the difference must fill, None = no difference (the right side is free)
  for name, expected in (("lane_left", (121, 8, 151, 48)), ("lane_right", None), ("lane_blocked", (63, 160, 93, 200))):
    key = f"compact/compact_{name}.png"
    box = ImageChops.difference(Image.open(off[key]).convert("RGB"), Image.open(slot[key]).convert("RGB")).getbbox()
    assert box == expected, (name, box)
