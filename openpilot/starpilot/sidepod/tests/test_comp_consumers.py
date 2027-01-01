"""Consumers of the compensated podTracks (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8 and 10a, packages T9 and test T-C7).

* the lane-change hook (blindspot.py): a verdict whose stated time is too old is not used (that side reads False, like a stale message: the hook can only
  ever ADD a block, so an ignored verdict is never read as `free`); an `occupied` without a time is judged by the message age alone, a `free` without one is not used;
* the inspector (podinspect): the recorded log carries the new fields (to_dict of the message), `t` of a record is the measurement time, `valid_t` the
  reference time, the overlay of a camera frame uses published minus `comp`, a message without the new fields reads exactly as before.
Needs cereal (`./dev pytest`).
"""
import types

import pytest

from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import blindspot
from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.podinspect import store

MS = 1_000_000
BOOT = 50_000_000_000
NOW = 7_000_000_000


def message(left=("occupied", 0), right=("free", BOOT - 100 * MS), measured=True, comp=None):
  m = messaging.new_message("podTracks")
  p = m.podTracks
  p.version = 1
  for z, (state, verdict) in ((p.left, left), (p.right, right)):
    z.state = state
    z.verdictTimeNs = verdict
    z.sight = "alive"
    z.calibrationMeasured = measured
  if comp is not None:
    p.measTimeNs = BOOT - 90 * MS
    p.validTimeNs = BOOT
    tr = p.init("tracks", 1)
    tr[0].id, tr[0].x, tr[0].y, tr[0].heading, tr[0].comp = 7, -1.6, 3.2, 0.01, comp
  return m.podTracks


def blocks(msg, age_ms=20, boot_now=BOOT):
  return blindspot.pod_zone_blocks(msg, NOW - age_ms * MS, NOW, boot_now)


def test_a_fresh_stated_verdict_blocks_like_before():
  assert blocks(message(left=("occupied", BOOT - 120 * MS))) == (True, False)


def test_an_old_verdict_is_not_used_and_never_reads_as_free():
  m = message(left=("occupied", BOOT - 450 * MS), right=("occupied", BOOT - 100 * MS))
  assert blocks(m) == ("unknown", True)                                  # the old side cannot be checked (blocks); the fresh side sees a car
  assert blindspot.verdict_fresh(m.left, BOOT) is False
  assert blocks(message(left=("free", BOOT - 900 * MS), right=("free", BOOT - 900 * MS))) == ("unknown", "unknown")   # an old `free` is not free
  assert blocks(message(left=("occupied", BOOT + 400 * MS)))[0] == "unknown"                                  # a verdict from the future: a clock that cannot be trusted


def test_a_verdict_without_a_time_is_judged_by_the_message_age_alone():
  m = message(left=("occupied", 0))                                      # an old message / an unknown zone
  assert blocks(m) == (True, False)
  assert blocks(m, age_ms=400) == (False, False)                         # the 300 ms message-age rule is unchanged
  assert blocks(message(left=("occupied", BOOT - 900 * MS)), boot_now=None) == (True, "unknown")  # no boot clock: the car blocks, no `free`


def test_the_hook_object_reads_the_boot_clock_and_a_consumer_without_the_fields_is_unchanged():
  class SM(dict):
    logMonoTime = {"podTracks": NOW - 20 * MS}
  s = SM(podTracks=message(left=("occupied", BOOT - 450 * MS)))
  assert blindspot.PodBlindspot(None, read=lambda _p: True, boot_clock=lambda: BOOT).sample(s, NOW)[0] == "unknown"
  assert blindspot.PodBlindspot(None, read=lambda _p: True, boot_clock=lambda: BOOT - 400 * MS).sample(s, NOW) == (True, False)
  assert blindspot.PodBlindspot(None, read=lambda _p: True, boot_clock=lambda: None).sample(s, NOW) == (True, "unknown")    # no clock: no `free`
  # a plain object that has no verdictTimeNs at all (an old writer / reader): the car still blocks, the `free` is not used
  old = types.SimpleNamespace(left=types.SimpleNamespace(state="occupied", calibrationMeasured=True),
                              right=types.SimpleNamespace(state="free", calibrationMeasured=True))
  assert blindspot.pod_zone_blocks(old, NOW - 20 * MS, NOW, BOOT) == (True, "unknown")


# ---------------------------------------------------------------- inspector and the recorded log
def stub_route(monkeypatch, rows):
  seg = types.SimpleNamespace(rows=rows, t_first=0, t_last=1 << 62)
  sel = types.SimpleNamespace(segs=[0], route="0000002a--stub")
  monkeypatch.setattr(C, "route_t0", lambda s: 0)
  monkeypatch.setattr(C, "load_segment", lambda s, g: seg)
  return sel


def row_of(msg, t):
  return store._tracks(msg, t)                                            # what podlog's reader makes of a recorded podTracks event


def test_the_log_row_carries_the_new_fields_and_the_inspector_reads_both_times(monkeypatch):
  m = message(left=("occupied", BOOT), comp=[-1.26, 0.0, 0.002])
  row = row_of(m, BOOT + 30 * MS)
  assert row["measTimeNs"] == BOOT - 90 * MS and row["validTimeNs"] == BOOT and row["tracks"][0]["comp"] == pytest.approx([-1.26, 0.0, 0.002])
  assert row["left"]["verdictTimeNs"] == BOOT
  sel = stub_route(monkeypatch, [row])
  (rec,) = list(C.iter_tracks(sel))
  assert rec["t"] == pytest.approx((BOOT - 90 * MS) / 1e9) and rec["valid_t"] == pytest.approx(BOOT / 1e9) and rec["compensated"]
  tr = rec["tracks"][0]
  assert tr["x"] == pytest.approx(-1.6) and tr["x_meas"] == pytest.approx(-1.6 + 1.26) and tr["y_meas"] == pytest.approx(3.2)
  assert tr["heading_meas"] == pytest.approx(0.008) and tr["comp"] == pytest.approx([-1.26, 0.0, 0.002])
  assert rec["zones"]["left"]["verdict_t"] == pytest.approx(BOOT / 1e9)


def test_a_log_row_without_the_new_fields_reads_exactly_as_before(monkeypatch):
  m = messaging.new_message("podTracks")
  p = m.podTracks
  p.validTimeNs = BOOT
  tr = p.init("tracks", 1)
  tr[0].id, tr[0].x, tr[0].y = 5, -2.0, 3.0
  sel = stub_route(monkeypatch, [row_of(p, BOOT + 20 * MS)])
  (rec,) = list(C.iter_tracks(sel))
  assert rec["t"] == pytest.approx(BOOT / 1e9) and rec["valid_t"] == rec["t"] and not rec["compensated"]
  assert rec["tracks"][0]["comp"] == [] and rec["tracks"][0]["x_meas"] == rec["tracks"][0]["x"] == -2.0
  assert rec["zones"]["left"]["verdict_t"] is None


def test_the_frame_overlay_gets_the_tracks_as_held_at_the_measurement_time(monkeypatch):
  m = message(left=("occupied", BOOT), comp=[-1.26, 0.0, 0.0])
  sel = stub_route(monkeypatch, [row_of(m, BOOT + 30 * MS)])
  seen = {}
  monkeypatch.setattr(C, "select", lambda spec, root=None: sel)
  import openpilot.starpilot.sidepod.podinspect.render as R
  monkeypatch.setattr(R, "render_frame", lambda *a, tracks=None, **k: (seen.setdefault("tracks", tracks), (None, {}))[1])
  monkeypatch.setattr(R, "encode", lambda img, fmt: b"")
  C.cmd_frame("x", "lf", (BOOT - 90 * MS) / 1e9, overlay=("tracks",))
  (tr,) = seen["tracks"]
  assert tr["x"] == pytest.approx(-1.6 + 1.26) and tr["y"] == pytest.approx(3.2)
