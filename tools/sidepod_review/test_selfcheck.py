"""Tests of selfcheck.py on a drawn road.

  pytest -p no:cacheprovider tools/sidepod_review/test_selfcheck.py
"""
import os
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np

import runs
import selfcheck as S
from test_replay import CAL, write_drive, ROUTE

GRID = np.random.default_rng(3).uniform(0, 255, (512, 512)).astype(np.float32)


def road_picture(lens, travelled, height=lambda y: 0.0 * y):
  """what the camera sees of a gravel road after we have driven `travelled` metres: a random pattern fixed to the ground.
  height(y): the road's height at sideways place y."""
  V, U = np.mgrid[0:1080, 0:1920].astype(float)
  ray, _ = lens.rays(U, V)
  d = ray @ lens.R.T
  with np.errstate(invalid="ignore", divide="ignore"):
    down = np.where(d[..., 2] < -0.02, -d[..., 2], np.nan)
    t = lens.p[2] / down
    for _ in range(4):
      t = (lens.p[2] - height(lens.p[1] + t * d[..., 1])) / down
  x, y = lens.p[0] + t * d[..., 0], lens.p[1] + t * d[..., 1]
  ok = np.isfinite(x) & (np.abs(x) < 40) & (np.abs(y) < 40)
  img = np.full(U.shape, 128.0, np.float32)
  img[ok] = S.sample(GRID, ((x[ok] + travelled) / 0.12) % 510, (y[ok] / 0.12) % 510)
  return img


def measured_turn(model, error=(0.0, 0.0, 0.0), **road):
  """track the drawn road with a calibration that is (lean, pitch, heading) degrees off -> what the check makes of it.
  Ten "pieces of road" of one picture pair each."""
  true = S.Lens(model)
  wrong = S.Lens(model)
  wrong.R = S.turn(*error) @ true.R
  rows = []
  for k in range(10):
    motion = (0.05, 6.0, 0.0)
    a, b = road_picture(true, 0.37 * k, **road), road_picture(true, 0.37 * k + 0.3, **road)
    mask = S.road_mask(wrong, "left", a.shape)
    rows += [(k, *motion, *r) for r in S.pair_points(wrong, a, b, mask, motion)]
  return S.texture_result(wrong, rows)


def test_the_road_texture_finds_a_wrong_lean(monkeypatch):
  monkeypatch.setattr(S, "ROW_S", 0.0)          # the drawn pictures have no rolling shutter
  model = CAL.cameras[0]
  wrong = measured_turn(model, (2.5, 0.0, 0.0))
  assert wrong["usable"] >= S.MIN_PIECES and abs(wrong["lean_all_deg"] + 2.5) < 0.4, wrong
  assert "lean" in S.judge(dict(front=wrong), dict(enough=False))[0]
  right = measured_turn(model)
  assert right["enough"] and right["pieces"] >= S.MIN_PIECES and abs(right["lean_deg"]) < 0.3, right
  assert all(abs(right[n + "_all_deg"]) < 0.2 for n in ("pitch", "heading")), right
  assert not S.judge(dict(front=right), dict(enough=False))
  assert S.verdict(dict(texture=dict(front=right), lanes=dict(enough=False), warnings=[])) == "no gross error"


def test_a_crowned_road_neither_fails_nor_certifies(monkeypatch):
  """a two-way street falls away to the side: that reads as a lean with a right calibration."""
  monkeypatch.setattr(S, "ROW_S", 0.0)
  got = measured_turn(CAL.cameras[0], height=lambda y: -0.03 * np.clip(np.abs(y) - 1.5, 0, 4.0))
  assert 0.6 < got["lean_all_deg"] < S.LIMITS_DEG["lean"] and got["pieces"] == 0, got
  result = dict(texture=dict(front=got), lanes=dict(enough=False), warnings=[])
  assert S.verdict(result) == "no gross error" and f"lean {got['lean_all_deg']:+.2f}" in S.summary(result)
  assert S.lines(result)[-1].endswith("this does not certify the calibration")


def camera(**changes):
  out = dict(usable=16, pieces=0, lean_all_deg=0.7, pitch_all_deg=-0.2, heading_all_deg=0.3,
             lean_all_sd_deg=0.2, pitch_all_sd_deg=0.05, heading_all_sd_deg=0.05)
  return dict(out, **changes)


def result_of(**cameras):
  return dict(texture=cameras, lanes=dict(enough=False), warnings=[])


def test_limits():
  assert S.verdict(result_of(front=camera())) == "no gross error"
  for name, value in (("lean", -1.6), ("pitch", 0.45), ("heading", 0.65)):
    r = result_of(front=camera(**{name + "_all_deg": value}))
    assert S.verdict(r) == "failed" and len(S.warnings_of(r)) == 1 and name in S.summary(r), S.summary(r)


def test_flat_pieces_decide_nothing():
  assert S.verdict(result_of(front=camera(pieces=20, lean_deg=1.4, pitch_deg=0.9, heading_deg=0.9, enough=True))) == "no gross error"


def test_few_pieces_fail_only_when_clearly_over_and_the_camera_is_named():
  """a few usable pieces that are clearly over a limit must not stay silent."""
  wrong = camera(usable=4, lean_all_deg=3.0, lean_all_sd_deg=0.25)
  r = result_of(front=camera(), rear=wrong)
  assert S.verdict(r) == "failed" and "rear camera is off by lean +3.0" in S.summary(r)
  assert S.verdict(result_of(rear=dict(wrong, lean_all_sd_deg=0.6))) == "not enough data"      # not clearly over
  assert S.verdict(result_of(rear=dict(wrong, usable=3))) == "not enough data"
  r = result_of(front=camera(lean_all_deg=2.5), rear=camera(usable=2))
  assert S.verdict(r) == "failed" and "the rear camera could not be checked (only 2 usable pieces of road)" in S.summary(r)


def test_the_bar_says_what_was_looked_at():
  nothing = result_of(front=dict(usable=0, pieces=0), rear=dict(usable=0, pieces=0))
  some = result_of(front=camera(), rear=camera(usable=5))
  assert S.verdict(nothing) == S.verdict(some) == "not enough data"
  assert "no usable road" in S.summary(nothing)
  assert "lean +0.70" in S.summary(some) and "(16 pieces of road)" in S.summary(some) and "only 5 usable" in S.summary(some)


def test_a_result_of_the_first_version_is_never_a_clean_bill():
  old = dict(texture=dict(front=dict(enough=True, lean_deg=0.9), rear=dict(enough=True, lean_deg=0.7)), lanes=dict(enough=False), warnings=[])
  assert S.verdict(old) == "earlier version" and "check it again" in S.summary(old) and "NOT CHECKED" in S.HEADLINE[S.verdict(old)][0]
  assert S.verdict(None) == "earlier version"                                                 # a run from before any check
  assert S.verdict(dict(old, warnings=["x"])) == "failed"                                      # a failure it found stays one


def test_compute_checks_an_old_run_again_without_running_the_tracker(tmp_path, monkeypatch):
  import json
  from test_replay import CAL_DOC, SWAPPED
  monkeypatch.setenv("SIDEPOD_REVIEW_CACHE", str(tmp_path / "cache"))
  write_drive(tmp_path / "drive")
  cache = tmp_path / "cache" / ROUTE
  cache.mkdir(parents=True)
  (cache / "cal.json").write_text(json.dumps(CAL_DOC))
  (cache / "profile.json").write_text(json.dumps(dict(SWAPPED, calibration="cal.json")))
  settings = runs.make_settings(tmp_path / "drive")
  key = runs.compute(tmp_path / "drive", settings)
  path = cache / "runs" / key / "stats.json"
  stats = json.loads(path.read_text())
  stats["selfcheck"] = dict(texture=dict(front=dict(enough=True, lean_deg=0.6)), lanes=dict(enough=False), warnings=[])
  path.write_text(json.dumps(stats))
  assert runs.list_runs(tmp_path / "drive")[0]["calcheck"] == "earlier version"
  steps = (path.parent / "steps.pkl").stat().st_mtime_ns
  monkeypatch.setattr(runs.replay, "run_replay", lambda *a: (_ for _ in ()).throw(AssertionError("tracker run again")))
  assert runs.compute(tmp_path / "drive", settings) == key
  after = json.loads(path.read_text())
  assert after["created"] == stats["created"] and (path.parent / "steps.pkl").stat().st_mtime_ns == steps
  assert runs.list_runs(tmp_path / "drive")[0]["calcheck"] == "not enough data" and len(list(path.parent.iterdir())) == 2


def test_the_video_says_the_state(tmp_path, monkeypatch):
  """the words drawn on a rendered picture, for every state."""
  import json
  import paint
  import record
  from PIL import ImageDraw
  from test_replay import CAL_DOC, SWAPPED
  monkeypatch.setenv("SIDEPOD_REVIEW_CACHE", str(tmp_path / "cache"))
  write_drive(tmp_path / "drive")
  cache = tmp_path / "cache" / ROUTE
  cache.mkdir(parents=True)
  (cache / "cal.json").write_text(json.dumps(CAL_DOC))
  (cache / "profile.json").write_text(json.dumps(dict(SWAPPED, calibration="cal.json")))
  key = runs.compute(tmp_path / "drive", runs.make_settings(tmp_path / "drive"))
  steps, stats = runs.load_run(tmp_path / "drive", key)
  rec = record.open_recording(str(tmp_path / "drive"), ROUTE, str(cache))
  drawn, text = [], ImageDraw.ImageDraw.text
  monkeypatch.setattr(ImageDraw.ImageDraw, "text", lambda self, xy, words, *a, **k: drawn.append(words) or text(self, xy, words, *a, **k))

  def words(selfcheck):
    drawn.clear()
    paint.render(rec, 0, set(), steps, None if selfcheck == "no run" else dict(stats, selfcheck=selfcheck))
    return [w for w in drawn if "CALIBRATION" in w or "VERSION" in w or "CERTIFIED" in w][::-1]      # drawn from the bottom up

  assert words(dict(result_of(front=camera(lean_all_deg=3.0)))) == ["CALIBRATION CHECK FAILED"]
  assert words(dict(error="x", warnings=[])) == ["CALIBRATION NOT CHECKED"]
  assert words(result_of(front=camera(usable=1))) == ["CALIBRATION: NOT ENOUGH DATA"]
  assert words(result_of(front=camera())) == ["NO GROSS CALIBRATION ERROR", "FOUND (NOT CERTIFIED)"]
  assert words(None) == ["CALIBRATION NOT CHECKED", "BY THIS VERSION"]
  assert words("no run") == []


def test_the_lane_width_alone_never_passes():
  wide, none = dict(enough=True, ratio=1.0), dict(usable=2, pieces=0)
  assert S.verdict(dict(texture=dict(front=none, rear=none), lanes=wide, warnings=[])) == "not enough data"
  assert S.verdict(dict(texture={}, lanes=wide, warnings=[])) == "not enough data"
  assert S.verdict(dict(error="ValueError: x", warnings=[])) == "not checked"


def test_the_lane_width_finds_lines_laid_too_close():
  """lines 3.6 m apart, seen with a calibration whose lean is wrong, measure too close together; the right one passes."""
  model = CAL.cameras[0]
  true = S.Lens(model)
  lines = []
  for y in (1.8, 5.4):
    ray = (np.stack([np.linspace(2.0, 9.0, 30), np.full(30, y), np.zeros(30)], 1) - true.p) @ true.R
    lines.append(("lane", 0.9, *true.pixels(ray).T))
  spacing = {}
  for name, R in (("right", true.R), ("wrong", S.turn(2.5, 0, 0) @ true.R), ("wrong2", S.turn(-2.5, 0, 0) @ true.R)):
    lens = S.Lens(model)
    lens.R = R
    a, b = S.line_offsets(lens, lines, 1)
    spacing[name] = b - a
  assert abs(spacing["right"] - 3.6) < 0.05
  close = min(spacing["wrong"], spacing["wrong2"])
  result = S.width_result([(close, 3.6, 3.6, 1.8, 1.8)] * S.MIN_WIDTHS)
  assert close < 3.2 and S.judge({}, result) and not S.judge({}, S.width_result([(spacing["right"], 3.6, 3.6, 1.8, 1.8)] * S.MIN_WIDTHS))


def test_every_run_stores_the_check_and_says_when_it_fails(tmp_path, monkeypatch):
  monkeypatch.setenv("SIDEPOD_REVIEW_CACHE", str(tmp_path / "cache"))
  write_drive(tmp_path / "drive")
  cache = tmp_path / "cache" / ROUTE
  cache.mkdir(parents=True)
  import json
  from test_replay import CAL_DOC, SWAPPED
  (cache / "cal.json").write_text(json.dumps(CAL_DOC))
  (cache / "profile.json").write_text(json.dumps(dict(SWAPPED, calibration="cal.json")))
  settings = runs.make_settings(tmp_path / "drive")
  key = runs.compute(tmp_path / "drive", settings)
  stats = runs.load_run(tmp_path / "drive", key)[1]
  assert set(stats["selfcheck"]) >= {"texture", "lanes", "warnings"}, stats["selfcheck"]
  assert not any("fits" in r for r in stats["selfcheck"]["texture"].values())
  assert "CALIBRATION CHECK FAILED" not in runs.label(stats)
  assert runs.label(dict(stats, selfcheck=dict(warnings=["x"]))).endswith("CALIBRATION CHECK FAILED")
  # the short synthetic drive cannot be checked: the page's list says so, not as a failure in the run's name
  assert runs.list_runs(tmp_path / "drive")[0]["calcheck"] == "not enough data" and "CALIBRATION" not in runs.label(stats)
  # a run with another calibration file, named on purpose, stays up to date while that file is unchanged
  other = json.loads(json.dumps(CAL_DOC))
  other["cameras"][0]["extrinsics"]["position"][1] += 0.05
  (cache / "cal other.json").write_text(json.dumps(other))
  key2 = runs.compute(tmp_path / "drive", dict(settings, calibration=str(cache / "cal other.json")))
  listed = {r["key"]: r["stale"] for r in runs.list_runs(tmp_path / "drive")}
  assert listed == {key: "", key2: ""}
  (cache / "cal other.json").write_text(json.dumps(CAL_DOC).replace("{", "{ ", 1))
  assert {r["key"]: r["stale"] for r in runs.list_runs(tmp_path / "drive")}[key2] == "other set-up"


def test_impossible_output_is_flagged():
  """a tracked line a million metres away must not pass unnoticed."""
  y, known = np.zeros(71, np.float32), np.ones(71, bool)
  good = dict(t=10.0, lanes=[(y, known)], edges=[], tr=[(1, 5.0, 3.0, 0.0, 4.5, 1.9, 10.0)])
  far = y.copy()
  far[40] = 2.5e5
  bad = dict(good, t=12.0, edges=[(far, known)])
  assert S.step_fault(good) == "" and "edge at 2.5e+05 m" in S.step_fault(bad)
  assert "#1" in S.step_fault(dict(good, tr=[(1, float("nan"), 3.0, 0.0, 4.5, 1.9, 10.0)]))
  assert S.step_fault(dict(good, lanes=[(far, np.zeros(71, bool))])) == ""          # not known: not drawn
  assert S.output_faults([good]) == [] and "1 steps, first about 2 s" in S.output_faults([good, bad])[0]


def test_a_check_that_crashes_says_not_checked(tmp_path, monkeypatch):
  """not the same as a wrong calibration: in the run's name, on the page's list and on the exported video."""
  import json
  from test_replay import CAL_DOC, SWAPPED
  monkeypatch.setenv("SIDEPOD_REVIEW_CACHE", str(tmp_path / "cache"))
  write_drive(tmp_path / "drive")
  cache = tmp_path / "cache" / ROUTE
  cache.mkdir(parents=True)
  (cache / "cal.json").write_text(json.dumps(CAL_DOC))
  (cache / "profile.json").write_text(json.dumps(dict(SWAPPED, calibration="cal.json")))

  def crash(*a, **k):
    raise ZeroDivisionError("boom")
  monkeypatch.setattr(S, "check", crash)
  key = runs.compute(tmp_path / "drive", runs.make_settings(tmp_path / "drive"))
  listed = runs.list_runs(tmp_path / "drive")[0]
  assert listed["key"] == key and listed["calcheck"] == "not checked" and "boom" in listed["calnote"]
  assert listed["label"].endswith("CALIBRATION NOT CHECKED") and "FAILED" not in listed["label"]
  assert S.HEADLINE[listed["calcheck"]] == ("CALIBRATION NOT CHECKED",)
