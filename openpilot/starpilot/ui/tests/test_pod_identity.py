"""Preference-off identity of the stock UI, proved on fixed frames (no time-live sim).

`pod_identity_frames.py` renders the real shell views (3X large on-road and settings, comma 4 compact on-road and settings)
and the StarPort birds-eye HUD from fixed state with a frozen clock. Run it once per tree and compare the report files:

  ./dev python <tests>/pod_identity_frames.py large|compact|starport OUT          # this branch, preference off
  POD=gray ./dev python <tests>/pod_identity_frames.py large|compact|starport OUT # preference on, no pod connected
  (same command, no POD, in a checkout of the base commit)                        # base

This test compares the three output folders when POD_IDENTITY_BASE / _OFF / _ON point at them (it needs a GL window, so it is
skipped otherwise): base == off byte for byte, and on differs from off only inside the pod widget's box.
"""
import os
from pathlib import Path

import pytest

BASE, OFF, ON = (os.environ.get(k) for k in ("POD_IDENTITY_BASE", "POD_IDENTITY_OFF", "POD_IDENTITY_ON"))
pytestmark = pytest.mark.skipif(not (BASE and OFF and ON), reason="set POD_IDENTITY_BASE/_OFF/_ON to the frame folders")


def _frames(root):
  return {p.name: p for p in sorted(Path(root).glob("*/*.png"))}


def test_preference_off_frames_are_byte_identical_to_the_base_commit():
  base, off = _frames(BASE), _frames(OFF)
  assert base and set(base) == set(off)
  for name in base:
    assert base[name].read_bytes() == off[name].read_bytes(), name


def test_preference_on_without_a_pod_differs_only_inside_the_widget_box():
  from PIL import Image, ImageChops
  from openpilot.starpilot.ui import onroad_customization as customization, pod_icon
  off, on = _frames(OFF), _frames(ON)
  assert set(off) == set(on)
  for name in off:
    profile = "large" if name.startswith("large") else "compact"
    a, b = Image.open(off[name]).convert("RGB"), Image.open(on[name]).convert("RGB")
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
