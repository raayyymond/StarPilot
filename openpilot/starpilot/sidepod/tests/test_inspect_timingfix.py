"""The two inspector faults of the first real timing run (triage-timing notes, 2026-12-17).

1. Model outputs the pod replaced BY DESIGN (a newer frame took the place of a waiting input; the pod counts them in health.mlReplaced)
   were reported as missing detections / lanes.
2. The clock check compared the live estimate (comma raw monotonic link clock) with a refit on receive stamps taken on CLOCK_BOOTTIME,
   whose rate the system corrects: a rate difference of about 19 ppm showed as a disagreement of hundreds of microseconds.
"""
import numpy as np
import pytest

from openpilot.starpilot.sidepod.podinspect import analyze as A
from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.tests.make_fake_route import make_fake_route, pod_root_env  # noqa: F401
from openpilot.starpilot.sidepod.tests.test_inspect_engine import run_cli

IDS = [20 + 10 * i for i in range(15)]          # frame ids (20 frames / s; the route is 12 s): 15 of them get no detection


def _route(tmp_path_factory, name, n_missing, replaced):
  return make_fake_route(tmp_path_factory.mktemp(name) / "root", route="0000002a--" + name, n_segments=1, segment_s=12.0, defects=False, video=False,
                         drop_ids={(0, 0, "det"): set(IDS[:n_missing])}, ml_replaced={(0, 0, "det"): replaced} if replaced else None)


def _det_lf(doc):
  p = next(p for p in doc["pods"] if p["pod"] == 0)
  return next(s for s in p["streams"] if s["kind"] == "detections" and s["cam"] == "lf")


def _missing(doc):
  return sum(f["count"] for f in doc["findings"] if f["code"] == "missing_detections" and f["pod"] == 0)


@pytest.fixture(scope="module")
def all_replaced(tmp_path_factory, pod_root_env):    # noqa: F811
  return _route(tmp_path_factory, "repl12", 12, 12)


@pytest.fixture(scope="module")
def some_replaced(tmp_path_factory, pod_root_env):  # noqa: F811
  return _route(tmp_path_factory, "repl15", 15, 12)


@pytest.fixture(scope="module")
def none_replaced(tmp_path_factory, pod_root_env):  # noqa: F811
  return _route(tmp_path_factory, "repl0", 12, 0)


def test_missing_outputs_the_counter_explains_are_not_a_finding(all_replaced):
  doc = C.cmd_summary(all_replaced.route, all_replaced.root)
  assert _missing(doc) == 0
  s = _det_lf(doc)
  assert s["replaced_by_design"]["count"] == 12 and s["replaced_by_design"]["counter"] == 12
  assert 0 < s["replaced_by_design"]["share"] < 0.1
  assert "missing" not in s["lost"]
  code, out, _ = run_cli("summary", all_replaced.route, "--root", all_replaced.root)
  assert "replaced: 12" in out and "missing_detections" not in out


def test_only_what_the_counter_does_not_explain_is_missing(some_replaced):
  doc = C.cmd_summary(some_replaced.route, some_replaced.root)
  assert _missing(doc) == 3
  s = _det_lf(doc)
  assert s["lost"] == {"missing": 3} and s["replaced_by_design"]["count"] == 12


def test_without_a_counter_everything_missing_stays_missing(none_replaced):
  doc = C.cmd_summary(none_replaced.route, none_replaced.root)
  assert _missing(doc) == 12 and _det_lf(doc)["replaced_by_design"]["count"] == 0


def test_streams_command_agrees(some_replaced):
  doc = C.cmd_streams(some_replaced.route, some_replaced.root)
  s = next(s for s in doc["streams"] if s["pod"] == 0 and s["kind"] == "detections" and s["cam"] == "lf")
  assert s["lost"] == {"missing": 3} and s["replaced_by_design"]["count"] == 12


def test_counter_delta_handles_reset_and_baseline():
  d = A.counter_delta
  assert d(None, 40, True) == 0          # first reading of the data: a baseline, the earlier part is not this route's
  assert d(None, 5, False) == 5          # first reading of a new session: the counter started at zero
  assert d(5, 9, False) == 4
  assert d(9, 2, False) == 2             # a counter that goes down: reset, the new value is the increase since


# ---- item 2: one clock ----------------------------------------------------------------------------------------------

def _clock_route(tmp_path_factory, name, boot_ppm, step=None, bins=True):
  return make_fake_route(tmp_path_factory.mktemp(name) / "root", route="0000002a--" + name, n_segments=1, segment_s=40.0, defects=False, video=False,
                         boot_ppm=boot_ppm, sync_bins=bins, online_noise=0.1, online_step=step)


def _diff(doc, pod=0):
  p = next(p for p in doc["pods"] if p["pod"] == pod)
  return p["refit"]["diff_vs_online"], p


def test_boottime_rate_is_not_a_sync_error(tmp_path_factory, pod_root_env):   # noqa: F811
  fk = _clock_route(tmp_path_factory, "boot20", 20.0)
  d, p = _diff(C.cmd_sync(fk.route, fk.root))
  assert "link clock" in p["refit"]["clock"]
  assert d["centred_max_abs_us"] < 20, d


def test_the_old_comparison_of_two_clocks_is_visible_without_bins(tmp_path_factory, pod_root_env):   # noqa: F811
  fk = _clock_route(tmp_path_factory, "boot20old", 20.0, bins=False)
  d, p = _diff(C.cmd_sync(fk.route, fk.root))
  assert "BOOTTIME" in p["refit"]["clock"] and d["centred_max_abs_us"] > 100     # what the report showed on the real data


def test_a_real_sync_error_is_still_reported(tmp_path_factory, pod_root_env):   # noqa: F811
  fk = _clock_route(tmp_path_factory, "step", 20.0, step=(0, 20.0, 300_000))
  doc = C.cmd_sync(fk.route, fk.root)
  d, p = _diff(doc)
  assert d["centred_max_abs_us"] > 100, d
  ser = [x for x in p["series"] if x.get("refit_minus_online_us") is not None]
  before = np.median([x["refit_minus_online_us"] for x in ser if x["t"] < 8])
  after = np.median([x["refit_minus_online_us"] for x in ser if x["t"] > 32])
  assert before - after == pytest.approx(300.0, abs=40)    # the refit sees the pod clock where it was; the online estimate stepped by 300 us


# ---- review round: gaps, untimed remainder, extrapolation, fallback wording -------------------------------------------------

def test_replacements_during_a_disconnect_do_not_excuse_real_losses(tmp_path_factory, pod_root_env):   # noqa: F811
  # pod 1 is disconnected 14 .. 16.5 s with the same session; its counter jumps by 12 inside the gap; 3 frames before the gap are really lost
  fk = make_fake_route(tmp_path_factory.mktemp("gap") / "root", route="0000002a--gap", n_segments=1, segment_s=24.0, video=False, disc_same_session=True,
                       drop_ids={(1, 0, "det"): {30, 50, 70}}, ml_replaced={(1, 0, "det"): [(0, 0), (15.0, 12)]})
  doc = C.cmd_summary(fk.route, fk.root)
  p1 = next(p for p in doc["pods"] if p["pod"] == 1)
  s = next(s for s in p1["streams"] if s["kind"] == "detections" and s["cam"] == "rf")
  # the 3 ids are missing in both frame-id runs of the pod (the ids restart after the gap): 6 real losses, none of them excused
  assert s["lost"].get("missing") == 6 and s["replaced_by_design"]["count"] == 0
  assert sum(f["count"] for f in doc["findings"] if f["code"] == "missing_detections" and f["pod"] == 1) == 6


def test_what_the_counter_does_not_explain_has_no_frame_times(some_replaced):
  doc = C.cmd_summary(some_replaced.route, some_replaced.root)
  f = next(f for f in doc["findings"] if f["code"] == "missing_detections" and f["pod"] == 0)
  assert f["count"] == 3 and f["first_t"] is None and "3 of 15 not separable in time" in f["note"]
  st = C.cmd_streams(some_replaced.route, some_replaced.root)
  s = next(s for s in st["streams"] if s["pod"] == 0 and s["kind"] == "detections" and s["cam"] == "lf")
  assert s["loss_events"][0]["t"] is None and s["loss_events"][0]["count"] == 3
  code, out, _ = run_cli("summary", some_replaced.route, "--root", some_replaced.root)
  assert "3 of 15 not separable in time" in out


def test_fallback_says_it_is_not_a_sync_error_and_limits_are_stated(tmp_path_factory, pod_root_env):   # noqa: F811
  fk = _clock_route(tmp_path_factory, "fallbacknote", 20.0, bins=False)
  d, p = _diff(C.cmd_sync(fk.route, fk.root))
  assert "not a sync error" in d["note"] and "FALLBACK" in d["note"]
  assert "stamp errors" in d["limits"] and "asymmetry" in d["limits"] and "BOOTTIME" in d["limits"]


def test_extrapolation_between_state_rows_is_checked_too(tmp_path_factory, pod_root_env):   # noqa: F811
  good = _clock_route(tmp_path_factory, "extra_ok", 20.0)
  dg, _ = _diff(C.cmd_sync(good.route, good.root))
  assert dg["extrapolated"]["centred_rms_us"] < 20
  # right offset at every reference time, wrong drift (150 ppm): only the extrapolated comparison sees it
  bad = make_fake_route(tmp_path_factory.mktemp("extra_bad") / "root", route="0000002a--extra_bad", n_segments=1, segment_s=40.0, defects=False,
                        video=False, boot_ppm=20.0, sync_bins=True, online_noise=0.1, online_drift_error_ppb=150_000.0)
  db, _ = _diff(C.cmd_sync(bad.route, bad.root))
  assert db["centred_rms_us"] < 25, db
  assert db["extrapolated"]["centred_rms_us"] > 50 and db["extrapolated"]["centred_rms_us"] > 3 * db["centred_rms_us"], db
