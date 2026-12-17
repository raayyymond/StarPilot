"""The development-only standing-car publisher (tools/bench_ego.py): refuses a non-private prefix and a release, and what it publishes is accepted
by podtrackd and podcalibd as a fresh, valid, standing car."""
import pytest

from openpilot.starpilot.sidepod import release
from openpilot.starpilot.sidepod.tools import bench_ego


def test_refuses_without_a_private_prefix(capsys):
  for env in ({}, {"OPENPILOT_PREFIX": ""}, {"OPENPILOT_PREFIX": "  "}, {"OPENPILOT_PREFIX": "a/b"}):
    assert bench_ego.refusal(env)
    assert bench_ego.main(["--seconds", "0.01"], env) == 2
  assert "OPENPILOT_PREFIX" in capsys.readouterr().err


def test_accepts_a_private_prefix_in_a_development_tree():
  assert bench_ego.refusal({"OPENPILOT_PREFIX": "bench"}) is None


def test_refuses_in_a_release_build(monkeypatch, tmp_path):
  (tmp_path / release.RELEASE_FILE).write_text("{}")
  monkeypatch.setattr(release, "DEFAULT_ROOT", tmp_path)
  assert "release" in bench_ego.refusal({"OPENPILOT_PREFIX": "bench"})
  assert bench_ego.main([], {"OPENPILOT_PREFIX": "bench"}) == 2


def test_the_message_is_a_valid_standing_car():
  m = bench_ego.standing_car()
  cs = m.carState
  assert m.valid and cs.vEgo == 0.0 and cs.yawRate == 0.0 and cs.standstill and str(cs.gearShifter) == "park"


def test_run_sends_at_the_rate_and_stops():
  sent, t = [], [0.0]
  n = bench_ego.run(sent.append, hz=100.0, seconds=0.5, clock=lambda: t[0], sleep=lambda s: t.__setitem__(0, t[0] + s))
  assert n == len(sent) == 50
  sent2 = []
  assert bench_ego.run(sent2.append, hz=100.0, stop=lambda: len(sent2) >= 7, sleep=lambda s: None) == 7


def test_podtrackd_takes_it_as_the_ego_input():
  from openpilot.starpilot.sidepod.podtrackd import PodTrackDaemon
  d = PodTrackDaemon()
  d.on_car_state(bench_ego.standing_car())
  assert d.car_ns is not None and d.standstill and d.car_yaw == 0.0
  assert d.counters.ego_refused == 0 and d.ego and d.ego[-1].speed == 0.0 and d.ego[-1].yaw_rate == 0.0


def test_podcalibd_takes_it_as_the_car_input():
  from openpilot.starpilot.sidepod import podcalibd
  d = podcalibd.PodCalibDaemon(params=None)
  d.on_car_state(bench_ego.standing_car())
  assert d.car_t is not None and d.stats.get("refusedCar", 0) == 0 and not any(k.startswith("unknownEnum") for k in d.stats)
