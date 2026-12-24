"""Tests of strips.py: events, strips and the lead comparison."""
import json
import math
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
import pytest

import replay
import runs
import strips
from test_replay import CAL_DOC, ROUTE, SWAPPED, write_drive


def test_lead_positions():
  """the model lead and its radarState copy are one position; a radar-sourced one is front bumper + dRel."""
  front = 3.60
  model = strips.lead_position((0, 0.9, 20.0, -1.0, 5.0), "model", 1.4, front)
  state = strips.lead_position((0, 0.9, 20.0 - 1.52, 1.0, 5.0, 0.0), "radarState", 1.4, front)
  assert model[0] == pytest.approx(state[0]) == pytest.approx(21.4) and model[1] == state[1] == 1.0
  radar = strips.lead_position((0, 0.9, 20.0, 1.0, 5.0, 1.0), "radarState", 1.4, front)
  assert radar[0] == pytest.approx(front + 20.0) and radar[4] == "radar"


def test_match_and_summary():
  car = lambda i, x, y, cls=0: (i, x, y, 0.0, 4.0, 1.9, 0.0, 1.0, cls, "confirmed", ("l0",), 0.1, 0.1)
  tracks = [car(1, 30.0, 0.0), car(2, 13.0, 0.5), car(3, 12.0, 4.0), car(4, 12.0, 0.0, cls=3)]
  tid, along, side = strips.match_track(tracks, 10.0, 0.0)
  assert (tid, along, side) == (2, pytest.approx(1.0), pytest.approx(0.5))     # rear bumper against the lead's rear
  assert strips.match_track(tracks, 45.0, 0.0) is None
  rows = [dict(track=2, along=1.0, side=0.5), dict(track=None, along=None, side=None)]
  s = strips.summary(rows)
  assert s["lead_steps"] == 2 and s["share"] == 0.5 and s["along"]["median"] == 1.0
  assert strips.summary([])["share"] is None


def test_series():
  t = np.arange(10000) * 0.01
  v = np.zeros(10000)
  v[5000] = 7.0
  s = strips.series("x", t, v, max_points=200)
  assert len(s["t"]) <= 204 and 7.0 in s["v"]                                  # a spike survives the cut
  gap = strips.series("x", [0.0, 0.1, 10.0], [1.0, math.nan, 2.0])
  assert gap["v"] == [1.0, None, None, 2.0]
  cut = strips.series("x", t, v, t0=1.0, t1=2.0)
  assert cut["t"][0] == 1.0 and cut["t"][-1] == 2.0
  assert strips.series("x", [], [])["t"] == []


def test_yaw_about_up():
  t = np.arange(500) * 0.01
  for up in ((0, 0, 1), (1, 0, 0), (0, -0.6, 0.8)):
    acc = np.tile(9.81 * np.array(up), (500, 1))
    gyro = np.column_stack([t, np.tile(0.3 * np.array(up), (500, 1))])
    assert strips.yaw_about_up(gyro, t, acc) == pytest.approx(np.full(500, 0.3))


@pytest.fixture(scope="module")
def recorded(tmp_path_factory):
  tmp = tmp_path_factory.mktemp("s")
  old = os.environ.get("SIDEPOD_REVIEW_CACHE")
  os.environ["SIDEPOD_REVIEW_CACHE"] = str(tmp / "cache")
  folder = write_drive(tmp / "drive", speed=0.0, lead_x=8.0 - 4.62 / 2 - 1.4 + 2.0)      # 2 m beyond the rear of the car at x 8
  cache = runs.cache_dir(folder)
  cache.mkdir(parents=True)
  (cache / "profile.json").write_text(json.dumps(dict(SWAPPED, calibration="cal.json")))
  (cache / "cal.json").write_text(json.dumps(CAL_DOC))
  snap = tmp / "drive" / "pod" / "drive" / ROUTE
  snap.mkdir(parents=True)
  from test_replay import T0
  (snap / "snapshot_start_x.json").write_text(json.dumps({"when": "start", "clocks": {"bootNs": T0 + 10**9}, "vin": "SECRETVIN"}))
  key = runs.compute(folder, runs.make_settings(folder))
  yield folder, *runs.load_run(folder, key)
  if old is None:
    del os.environ["SIDEPOD_REVIEW_CACHE"]
  else:
    os.environ["SIDEPOD_REVIEW_CACHE"] = old


def test_events(recorded):
  folder, steps, _ = recorded
  events = strips.events(folder, steps=steps)
  kinds = {e["kind"] for e in events}
  assert {"missing", "comma", "bookmark", "snapshot"} <= kinds, events
  assert any(e["text"] == "minute 2 is missing" and 119 < e["t"] < 121 for e in events)
  assert any(e["code"] == "doorOpen" and 0.9 < e["t"] < 1.1 and e["severity"] == "warn" for e in events)
  assert any(e["kind"] == "snapshot" and 0.9 < e["t"] < 1.1 for e in events)
  assert [e["t"] for e in events] == sorted(e["t"] for e in events)
  assert "SECRETVIN" not in json.dumps(events)


def test_strips(recorded):
  folder, steps, stats = recorded
  for name, info in strips.STRIPS.items():
    s = strips.strip(name, folder, steps=steps, stats=stats)
    assert s["name"] == name and s["unit"] == info["unit"]
    json.dumps(s, allow_nan=False)
    if name in ("speed", "zone", "lead_diff", "turn_rate", "pod_imu", "delay", "exposure", "gain"):
      assert s["series"], name
    if name not in ("speed",):
      assert s["series"] or s["note"], name
  turn = strips.strip("turn_rate", folder)["series"]
  assert [x["label"] for x in turn] == ["pod gyro", "comma gyro"]
  assert turn[0]["v"][3] == pytest.approx(0.2) and turn[1]["v"][3] == pytest.approx(0.1)
  assert "comma lanes were an input" in strips.strip("lead_diff", folder, steps=steps, stats=stats)["note"]
  assert strips.strip("lead_diff", folder)["note"] == "no tracker output"
  with pytest.raises(ValueError):
    strips.strip("nope", folder)


def test_lead_compare(recorded):
  folder, steps, _ = recorded
  model = strips.lead_compare(folder, steps, "model")
  state = strips.lead_compare(folder, steps, "radarState")
  assert model["rows"] and model["summary"]["matched"] > 0, model["summary"]
  assert [(r["t"], r["lead_m"], r["along"], r["side"]) for r in model["rows"]] == \
         [(r["t"], r["lead_m"], r["along"], r["side"]) for r in state["rows"]]
  row = [r for r in model["rows"] if r["track"] is not None][-1]
  assert abs(row["along"] + 2.0) < 0.3 and abs(row["side"]) < 0.2, row
  assert row["text"].startswith("lead ") and "our #" in row["text"]
  with pytest.raises(ValueError):
    strips.lead_compare(folder, steps, "radar")
