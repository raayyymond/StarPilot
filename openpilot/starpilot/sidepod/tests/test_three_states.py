"""A side reads one of three things (owner): `unknown` = the pod is not functional for it, `occupied` = not clear, `free` = clear.  Every input
the publisher can meet is listed once here with the one outward state it must give.  Made-up states only."""
import itertools
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import custom, log, messaging  # noqa: F401  (log registers the cereal schemas)
from openpilot.starpilot.sidepod import blindspot as B
from openpilot.starpilot.sidepod import podtrackd, sight, zone_display
from openpilot.starpilot.sidepod.podinspect import commands
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.track.types import Health, SideZoneOut, TrackerOutput
from openpilot.starpilot.sidepod.track.world.wiring import Wiring

SEC = 1_000_000_000
NOW = U.T0 + 10 * SEC
REASONS = tuple(custom.PodTracks.Zone.UnknownReason.schema.enumerants)
SIGHTS = (sight.NONE, sight.ALIVE, sight.ASSUMED)
DAEMON = ("disconnected", "stale", "unsynced", "uncalibrated", "fault", "ego", "warmup")      # the daemon's own: the pod is not functional


def inputs():
  """-> (name, dict of what `build` meets).  `waits`: a road user vanished in the zone and the view has not yet cleared it."""
  for s, waits in itertools.product(SIGHTS, (False, True)):
    if s == sight.NONE and not waits:
      continue                                             # `sight.withholds_free` never lets `free` through without a view
    at = {"sighted": s, "waits": waits}
    for r in DAEMON:
      yield f"daemon {r} / {s} {waits}", dict(at, daemon=r)
    for r in ("hidden", "occluded", "noEvidence", "fault"):
      yield f"core {r} / {s} {waits}", dict(at, core="unknown", why=r)
    yield f"core free / {s} {waits}", dict(at, core="free")
    yield f"core occupied / {s} {waits}", dict(at, core="occupied")
    yield f"core guarded / {s} {waits}", dict(at, core="unknown", guarded=True)
    yield f"own-car block / {s} {waits}", dict(at, core="free", block=True)


def expected(x):
  """the ruling, written out from the input"""
  s = x["sighted"]
  if "daemon" in x:
    return "unknown", x["daemon"]
  why = x.get("why")
  if why == "fault":
    return "unknown", "fault"
  if why == "hidden":                                      # ends within 2 s: not clear even with a blind camera
    return "occupied", "hidden"
  if why in ("occluded", "noEvidence"):
    return ("unknown", "noView") if s == sight.NONE else ("occupied", why)
  if x["core"] == "occupied":
    return "occupied", "none"
  if x.get("block"):
    return ("unknown", "noView") if s == sight.NONE else ("occupied", "occluded")
  if x["waits"]:                                           # `free` or held back, too soon after a road user vanished, or no view
    return ("unknown", "noView") if s == sight.NONE else ("occupied", "noView")
  if x.get("guarded"):
    return "occupied", "unconfirmed"
  return "free", "none"


def publish(monkeypatch, x):
  d = U.new_daemon()
  reason = x.get("daemon")
  core = x.get("core", "free")
  zo = {s: SideZoneOut(s, core, 0.9 if core == "occupied" else 0.0, core == "occupied", (7,) if core == "occupied" else (), x.get("why"),
                       "lane", False, guarded=x.get("guarded", False)) for s in podtrackd.SIDES}
  d.output = TrackerOutput(NOW * 1e-9, [], [], [], zo, Health(NOW * 1e-9, 1, 0, 0, 2, {}, 0.0, False, {}))
  d.ready_since = dict.fromkeys(podtrackd.SIDES, 0)
  d.valid_ns = NOW
  monkeypatch.setattr(d, "_update_sides", lambda now: dict.fromkeys(podtrackd.SIDES, reason))
  monkeypatch.setattr(d, "_withheld_block", lambda s: x.get("block", False))
  monkeypatch.setattr(d.sight, "withholds_free", lambda *a: (x["sighted"], x["waits"]))
  return d, d.build(NOW).podTracks


def test_the_table_covers_every_reason_of_the_schema():
  assert {expected(x)[1] for _, x in inputs()} == set(REASONS)


@pytest.mark.parametrize("name,x", list(inputs()), ids=[n for n, _ in inputs()])
def test_every_input_gives_its_one_outward_state(name, x, monkeypatch):
  _, p = publish(monkeypatch, x)
  for z in (p.left, p.right):
    assert (str(z.state), str(z.reason)) == expected(x)
    assert str(z.state) in ("unknown", "occupied", "free")
    assert (z.verdictTimeNs != 0) == (str(z.state) != "unknown")


def test_free_comes_out_only_of_a_free_core_with_a_view_and_nothing_against_it(monkeypatch):
  """no path moves toward clear: these are the inputs that read `free` before the three states too"""
  got = {n for n, x in inputs() if str(publish(monkeypatch, x)[1].left.state) == "free"}
  assert got == {"core free / alive False", "core free / assumed False"}


@pytest.mark.parametrize("name,x", list(inputs()), ids=[n for n, _ in inputs()])
def test_the_hook_and_the_screen_agree_with_the_state(name, x, monkeypatch):
  _, p = publish(monkeypatch, x)
  z = messaging.new_message("podTracks").podTracks.left
  for f in ("state", "reason", "sight", "verdictTimeNs"):
    setattr(z, f, getattr(p.left, f) if f == "verdictTimeNs" else str(getattr(p.left, f)))
  z.calibrationMeasured = True
  state = str(z.state)
  blocked = B.side_block(z, NOW)
  tile = zone_display.base_intent(pod_known=True, number_shown=False, row=19, state=state, measured=True, range_covers=True, fresh=True)
  if state == "occupied":
    assert blocked is True and tile == zone_display.OCCUPIED
  elif state == "unknown":
    assert blocked == B.NO_VIEW and tile == zone_display.UNAVAILABLE
  else:
    assert blocked is False if str(z.sight) == sight.ALIVE else blocked == B.NO_VIEW
    assert tile == zone_display.FREE


def test_a_change_of_reason_alone_does_not_restart_since(monkeypatch):
  x = {"sighted": sight.ASSUMED, "waits": False, "core": "unknown", "why": "hidden"}
  d, p = publish(monkeypatch, x)
  d.output.zones["left"] = SideZoneOut("left", "occupied", 0.9, True, (7,), None, "lane", False)
  q = d.build(NOW + SEC).podTracks
  assert str(q.left.reason) == "none" and q.left.sinceNs == p.left.sinceNs == NOW
  rows = [commands._zone(m.left.to_dict(), lambda t: t) for m in (p, q)]        # the inspector's row: reason changes, `since` does not
  assert [r["state"] for r in rows] == ["occupied", "occupied"] and [r["reason"] for r in rows] == ["hidden", "none"]
  assert rows[0]["since"] == rows[1]["since"] == NOW


def test_a_tracker_that_gives_no_answer_is_not_functional(monkeypatch):
  o = NS(lane_mode="lane", lane_occupied=False)
  zo = Wiring._no_answer("left", o)
  assert (zo.state, zo.unknown_reason) == ("unknown", "fault")
