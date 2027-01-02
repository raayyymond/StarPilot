"""The lane-change hook never takes "I cannot tell" for free: before the first message, with the hook broken or the preference unreadable, after an
uncalibrated pod is unplugged, and for a verdict whose age cannot be judged. With blockLaneChange off it stays "no input". All values made up."""
import math
import os
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import messaging
from openpilot.common import pod_isolation
from openpilot.common.params import Params
from openpilot.starpilot.sidepod import blindspot, preferences

NOW, BOOT = 50_000_000_000, 90_000_000_000
MS = 1_000_000
NV = blindspot.NO_VIEW
HELD = (NV, NV)


class Saved:
  def __init__(self, path):
    self.path = path

  def get_param_path(self, key):
    return str(self.path)


def document(enabled=True, block=True):
  return preferences.encode(preferences.Preferences(enabled=enabled, block_lane_change=block))


@pytest.fixture(autouse=True)
def sent(monkeypatch, tmp_path):
  got = []
  monkeypatch.setattr(pod_isolation, "report", got.append)
  monkeypatch.setattr(pod_isolation, "pod_root", lambda: str(tmp_path / "podlog"))
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "params"))
  blindspot._unreadable._last = -1e18
  return got


def zone(state="free", reason="none", measured=True, verdict=BOOT, sight="alive"):
  z = NS(state=state, reason=reason, calibrationMeasured=measured)
  if sight != "missing":
    z.sight = sight
  if verdict != "missing":
    z.verdictTimeNs = verdict
  return z


class SM(dict):
  def __init__(self, left=None, right=None, age_ms=20):
    super().__init__()
    self.logMonoTime = {"podTracks": 0 if left is None else NOW - age_ms * MS}
    if left is not None:
      self["podTracks"] = NS(left=left, right=right or zone())


def hook(read=lambda _p: True, boot=lambda: BOOT):
  return blindspot.PodBlindspot(None, read=read, boot_clock=boot)


NOPOD = dict(state="unknown", reason="disconnected", measured=False, verdict=0)


# ---- 1: before the first usable message
@pytest.mark.parametrize("sm", [SM(), SM(zone(), age_ms=900)], ids=["nothing", "stale"])
def test_before_the_first_usable_message_both_sides_are_held(sm):
  assert hook().sample(sm, NOW) == HELD              # also the state of a restarted modeld whose pod daemon is dead


def test_a_daemon_wide_fault_as_the_first_message_releases_nothing():
  down = zone("unknown", "fault", False, 0)
  pod = hook()
  assert pod.sample(SM(down, down), NOW) == HELD
  assert pod.sample(SM(), NOW) == HELD


def test_the_first_message_releases_a_side_without_a_pod():
  pod = hook()
  assert pod.sample(SM(zone(**NOPOD), zone()), NOW) == (False, False)
  assert pod.sample(SM(), NOW) == (False, NV)


# ---- 2: the hook or the preference fails
def stored(tmp_path, raw):
  path = tmp_path / "params" / os.environ.get("OPENPILOT_PREFIX", "d") / preferences.KEY
  path.parent.mkdir(parents=True, exist_ok=True)
  if raw == "unreadable":
    path.mkdir()
  elif raw is not None:
    path.write_bytes(raw)
  return path


def test_the_params_path_is_the_one_params_uses(monkeypatch):
  monkeypatch.delenv("PARAMS_ROOT")
  assert pod_isolation.params_path(preferences.KEY) == Params().get_param_path(preferences.KEY)


def broken_hook(monkeypatch, how):
  import openpilot.starpilot.sidepod.stock_api as api
  if how == "package":
    monkeypatch.setattr(pod_isolation, "API_MODULE", "openpilot.starpilot.sidepod.no_such_module")
    return pod_isolation.resolve("blindspot_sample", None, warm="blindspot_init")
  if how == "warm":
    monkeypatch.setattr(api, "blindspot_init", lambda: 1 / 0)
    return pod_isolation.resolve("blindspot_sample", None, warm="blindspot_init")
  monkeypatch.setattr(api, "blindspot_sample", lambda *a: 1 / 0)
  return pod_isolation.resolve("blindspot_sample", None)


@pytest.mark.parametrize("how", ["package", "warm", "raises"])
@pytest.mark.parametrize("raw,want", [(document(), HELD), ("unreadable", HELD), (b"{broken", HELD), (document(block=False), None),
                                      (document(enabled=False), None), (None, None)],
                         ids=["on", "unreadable", "garbled", "block off", "pods off", "never set"])
def test_a_broken_hook_holds_exactly_when_the_preference_is_on_or_unknown(monkeypatch, tmp_path, how, raw, want):
  stored(tmp_path, raw)
  run = broken_hook(monkeypatch, how)
  assert run(SM(), NOW) == want and run(SM(), NOW) == want


def test_an_unreadable_preference_is_logged_once(monkeypatch, tmp_path, sent):
  stored(tmp_path, "unreadable")
  run = broken_hook(monkeypatch, "package")
  for _ in range(50):
    run(SM(), NOW)
  assert sum("held" in line for line in sent) == 1


def test_the_default_of_another_function_is_unchanged(monkeypatch, tmp_path):
  stored(tmp_path, document())
  monkeypatch.setattr(pod_isolation, "API_MODULE", "openpilot.starpilot.sidepod.no_such_module")
  assert pod_isolation.resolve("ui_sides", ())() == ()


@pytest.mark.parametrize("raw,copy,want", [(None, None, None), (document(block=False), None, None), (document(enabled=False), None, None),
                                           (b"{broken", None, HELD), ("unreadable", None, HELD), (b"{broken", document(), HELD),
                                           (b"{broken", document(block=False), None)],
                         ids=["never set", "block off", "pods off", "garbled", "unreadable", "copy on", "copy off"])
def test_the_hooks_own_read_is_off_only_when_the_preference_says_so(tmp_path, raw, copy, want):
  path = tmp_path / "pref"
  if raw == "unreadable":
    path.mkdir()
  elif raw is not None:
    path.write_bytes(raw)
  if copy is not None:
    (tmp_path / "podlog").mkdir()
    (tmp_path / "podlog" / preferences.LAST_GOOD_NAME).write_bytes(copy)
  assert blindspot.PodBlindspot(Saved(path)).sample(SM(), NOW) == want


def test_a_read_that_raises_follows_the_stored_preference(tmp_path, sent):
  def boom(_p):
    raise RuntimeError("pod bug")
  (tmp_path / "on").write_bytes(document())
  (tmp_path / "off").write_bytes(document(block=False))
  assert blindspot.PodBlindspot(Saved(tmp_path / "on"), read=boom).sample(SM(), NOW) == HELD
  assert blindspot.PodBlindspot(Saved(tmp_path / "off"), read=boom).sample(SM(), NOW) is None
  for _ in range(20):
    assert blindspot.PodBlindspot(None, read=boom).sample(SM(), NOW) == HELD
  assert sum("unreadable" in line for line in sent) == 1


# ---- 3: an uncalibrated pod unplugged
def test_an_uncalibrated_pod_that_is_unplugged_keeps_the_hold():
  pod = hook()
  there = zone("unknown", "uncalibrated", False, 0)
  assert pod.sample(SM(there), NOW) == (NV, False)
  assert pod.sample(SM(zone(**NOPOD)), NOW) == (NV, False)
  assert pod.sample(SM(), NOW) == HELD


# ---- 4: a verdict whose age cannot be judged
@pytest.mark.parametrize("verdict", ["missing", 0, -1, math.nan, math.inf, None, "soon", BOOT - 900 * MS])
def test_a_free_whose_age_cannot_be_judged_is_not_free(verdict):
  assert hook().sample(SM(zone(verdict=verdict), zone()), NOW) == (NV, False)


def test_no_boot_clock_means_no_free():
  assert hook(boot=lambda: None).sample(SM(zone(), zone()), NOW) == HELD


@pytest.mark.parametrize("verdict", ["missing", 0, math.nan])
def test_a_seen_car_without_a_judgeable_time_still_blocks(verdict):
  assert hook().sample(SM(zone("occupied", verdict=verdict)), NOW) == (True, False)


# ---- 5: a `free` releases only when the side's cameras are shown to see
def test_a_free_with_a_view_releases():
  assert hook().sample(SM(zone(), zone()), NOW) == (False, False)


@pytest.mark.parametrize("sight", ["assumed", "none", "missing", "", None, "a newer value"])
def test_a_free_without_a_proven_view_holds_the_automatic_change_only(sight):
  assert hook().sample(SM(zone(sight=sight), zone()), NOW) == (NV, False)     # NO_VIEW: a change the driver steers goes ahead


def test_a_sight_that_cannot_be_read_holds():
  class Unreadable:
    state, reason, calibrationMeasured, verdictTimeNs = "free", "none", True, BOOT

    @property
    def sight(self):
      raise RuntimeError("unknown enum value")
  assert hook().sample(SM(Unreadable(), zone()), NOW) == (NV, False)


@pytest.mark.parametrize("sight,want", [(None, NV), ("none", NV), ("assumed", NV), ("alive", False)],
                         ids=["a message older than the field", "none", "assumed", "alive"])
def test_the_real_message(sight, want):
  m = messaging.new_message("podTracks").podTracks
  for z in (m.left, m.right):
    z.state, z.calibrationMeasured, z.verdictTimeNs = "free", True, BOOT
    if sight is not None:
      z.sight = sight
  assert blindspot.pod_zone_blocks(m.as_reader(), NOW, NOW, BOOT) == (want, want)


def test_occupied_does_not_ask_for_sight():
  assert hook().sample(SM(zone("occupied", sight="none"), zone("occupied", "hidden", sight="none")), NOW) == (True, True)


# ---- off (the default) is "no input", whatever the pods say
def test_block_lane_change_off_gives_no_input_in_every_scene(tmp_path):
  (tmp_path / "pref").write_bytes(document(block=False))
  pod = blindspot.PodBlindspot(Saved(tmp_path / "pref"))
  scenes = (SM(), SM(zone("occupied")), SM(zone(verdict="missing")), SM(zone(**NOPOD)), SM(zone(), age_ms=900))
  for i, sm in enumerate(scenes + tuple(SM(zone(sight=s), zone(sight=s)) for s in ("alive", "assumed", "none", "missing"))):
    assert pod.sample(sm, NOW + i * 2_000_000_000) is None
