"""The inspector shows the pod chip temperature and its protection level (health.cpuTempC / throttleLevel of podLinkState)."""
import io
import json
from contextlib import redirect_stderr, redirect_stdout

import pytest

from openpilot.starpilot.galaxy import sidepod_http as H
from openpilot.starpilot.sidepod.podinspect import analyze, cli, store
from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.tests.make_fake_route import make_fake_route, pod_root_env  # noqa: F401

# Link-state rows are 0.5 s apart at route seconds 0.25 + 0.5 j (j = 0..15 in 8 s); a row stands for 0.5 s, the last one for 0.
NO_READING_VALID_FALSE, NO_READING_ZERO = 4, 2        # rows 0..3 are not valid, rows 4..5 are valid with exactly 0 C


def course(pod, ts):
  if pod == 1:
    return 50.0, 0, True
  if ts < 2:
    return 0.0, 0, False
  if ts < 3:
    return 0.0, 0, True
  if ts < 5:
    return (60.0 if int((ts - 0.25) / 0.5) % 2 == 0 else 70.0), 0, True
  if ts < 6.5:
    return 96.0, 1, True
  return 101.0, 3, True


def build(tmp_path_factory, name, temp):
  return make_fake_route(tmp_path_factory.mktemp(name) / "root", route=f"0000002a--{name}", n_segments=1, segment_s=8.0, defects=False,
                         video=False, pod_temp=temp)


@pytest.fixture(scope="module")
def hot(tmp_path_factory, pod_root_env):
  return build(tmp_path_factory, "hot", course)


def pod(doc, slot):
  return next(p for p in doc["pods"] if p["pod"] == slot)


def codes(doc):
  return sorted((f["code"], f["pod"]) for f in doc["findings"])


def test_summary_numbers_on_a_made_up_course(hot):
  t = pod(C.cmd_summary(hot.route, hot.root), 0)["temperature"]
  # 10 readings: 60 70 60 70 | 96 96 96 | 101 101 101; the 6 rows without a reading are 3.0 s
  assert (t["readings"], t["min_c"], t["median_c"], t["max_c"]) == (10, 60.0, 96.0, 101.0)
  assert t["no_reading_s"] == 3.0
  assert t["limits_c"] == list(analyze.PROTECTION_LIMITS_C) == [95.0, 100.0, 105.0]
  assert t["time_at_or_above_s"] == {"95": 2.5, "100": 1.0, "105": 0.0}
  assert t["max_level"] == 3
  ch = t["level_changes"]
  assert [(c["from"], c["to"]) for c in ch] == [(0, 1), (1, 3)] and ch[1]["t"] - ch[0]["t"] == pytest.approx(1.5)
  s = t["series"]
  assert len(s["temp_max_c"]) == analyze.TEMP_BINS and max(s["temp_max_c"], key=lambda v: v or -1) == 101.0
  assert max(v for v in s["level_max"] if v is not None) == 3
  assert pod(C.cmd_summary(hot.route, hot.root), 1)["temperature"]["median_c"] == 50.0


def test_no_reading_rows_are_never_zero_degrees(hot):
  t = pod(C.cmd_summary(hot.route, hot.root), 0)["temperature"]
  assert t["min_c"] == 60.0 and 0.0 not in t["series"]["temp_max_c"]                    # valid false and exactly 0 C are both excluded
  assert t["readings"] == 16 - NO_READING_VALID_FALSE - NO_READING_ZERO
  assert analyze.temp_reading({"valid": False, "cpuTempC": 70.0}) is None
  assert analyze.temp_reading({"valid": True, "cpuTempC": 0.0}) is None
  assert analyze.temp_reading({"valid": True, "cpuTempC": 0.5}) == 0.5
  assert analyze.temp_reading({}) is None


def test_findings_appear(hot):
  doc = C.cmd_summary(hot.route, hot.root)
  assert codes(doc) == [("pod_overtemp_protection", 0), ("pod_temp_near_limit", 0)]
  prot = next(f for f in doc["findings"] if f["code"] == "pod_overtemp_protection")
  assert prot["level"] == 3 and prot["count"] == 2 and len(prot["times"]) == 2 and prot["severity"] == "warn"
  assert next(f for f in doc["findings"] if f["code"] == "pod_temp_near_limit")["temp_c"] == 96.0


@pytest.mark.parametrize("peak, expected", [(84.5, []), (85.0, [("pod_temp_near_limit", 0)])])
def test_findings_do_not_appear_below_the_margin(tmp_path_factory, pod_root_env, peak, expected):
  fake = build(tmp_path_factory, f"warm{int(peak)}", lambda p, ts: (peak if p == 0 and ts > 3 else 0.0, 0, ts > 1))
  doc = C.cmd_summary(fake.route, fake.root)
  assert codes(doc) == expected
  assert pod(doc, 0)["temperature"]["max_c"] == peak and pod(doc, 0)["temperature"]["max_level"] == 0


def test_no_temperature_at_all_is_no_finding_and_no_numbers(tmp_path_factory, pod_root_env):
  fake = build(tmp_path_factory, "none", None)       # health without a temperature (0) as before this feature
  doc = C.cmd_summary(fake.route, fake.root)
  t = pod(doc, 0)["temperature"]
  assert doc["findings"] == [] and (t["readings"], t["min_c"], t["median_c"], t["max_c"]) == (0, None, None, None)
  assert t["no_reading_s"] > 0 and all(v is None for v in t["series"]["temp_max_c"])


def test_cli_text_and_json_carry_the_temperature(hot):
  out = io.StringIO()
  with redirect_stdout(out), redirect_stderr(io.StringIO()):
    code = cli.main(["summary", hot.route, "--root", hot.root, "--json"])
  assert code == 1 and pod(json.loads(out.getvalue()), 0)["temperature"]["max_c"] == 101.0
  out = io.StringIO()
  with redirect_stdout(out), redirect_stderr(io.StringIO()):
    cli.main(["summary", hot.route, "--root", hot.root])
  text = out.getvalue()
  assert "temperature C: min=60.0 median=96.0 max=101.0" in text and "FINDING warn pod_overtemp_protection" in text and "level=3" in text


def test_the_pages_data_call_returns_the_series(hot, monkeypatch):
  monkeypatch.setattr(store.Paths, "log_root", lambda: hot.root)
  doc = H.answer("summary", {"route": [hot.route]})[0]
  s = pod(doc, 0)["temperature"]["series"]
  assert len(s["temp_max_c"]) == len(s["level_max"]) == analyze.TEMP_BINS and s["bin_s"] > 0 and s["t0"] is not None
  assert json.dumps(doc, allow_nan=False)
  assert any(f["code"] == "pod_overtemp_protection" for f in doc["findings"])


def test_one_hz_health_over_two_hz_rows_with_a_disconnect(tmp_path_factory, pod_root_env):
  # a health message per second (rxNs = whole second), link-state rows every 0.5 s; pod 1 is disconnected for the rows 14.25 .. 16.25
  fake = make_fake_route(tmp_path_factory.mktemp("onehz") / "root", route="0000002a--onehz", n_segments=1, segment_s=20.0, defects=True,
                         video=False, pod_temp=lambda p, ts: (96.0 if p == 1 else 50.0, 0, True, float(int(ts))))
  doc = C.cmd_summary(fake.route, fake.root)
  t0, t1 = pod(doc, 0)["temperature"], pod(doc, 1)["temperature"]
  assert t0["readings"] == 20                                          # distinct messages, not the 40 rows
  assert t1["readings"] == 18                                          # messages 14 and 15 only arrive during the disconnect
  assert t1["no_reading_s"] == 0.0                                     # a disconnected pod is the disconnect finding, not no reading
  assert t1["time_at_or_above_s"]["95"] == 17.0                        # 34 connected rows of 0.5 s (the last row stands for 0), none twice


def test_low_power_one_reading_per_five_seconds_is_valid(tmp_path_factory, pod_root_env):
  fake = make_fake_route(tmp_path_factory.mktemp("lowpower2") / "root", route="0000002a--lowpower2", n_segments=1, segment_s=20.0, defects=False,
                         video=False, pod_temp=lambda p, ts: (60.0, 0, True, 5.0 * int(ts / 5)))
  t = pod(C.cmd_summary(fake.route, fake.root), 0)["temperature"]
  assert t["no_reading_s"] == 0.0 and t["readings"] == 4 and t["median_c"] == 60.0


def test_a_connected_pod_whose_health_stops_has_no_reading_after_twelve_seconds(tmp_path_factory, pod_root_env):
  fake = make_fake_route(tmp_path_factory.mktemp("stale") / "root", route="0000002a--stale", n_segments=1, segment_s=20.0, defects=False,
                         video=False, pod_temp=lambda p, ts: (96.0, 1, True, min(ts, 3.0)))   # the last message arrives at 3.0 s, then the pod goes quiet
  t = pod(C.cmd_summary(fake.route, fake.root), 0)["temperature"]
  assert analyze.HEALTH_STALE_NS == 12_000_000_000
  assert t["no_reading_s"] == 4.5                                      # rows 15.25 .. 19.75 (age above 12 s); the last row stands for 0
  assert t["readings"] == 7 and t["max_c"] == 96.0
  assert t["time_at_or_above_s"]["95"] == 15.0                   # rows 0.25 .. 14.75 only: the stale last value is not held forever
  assert t["series"]["temp_max_c"][-1] is None and t["series"]["level_max"][-1] == 0


def test_a_summary_with_a_pod_without_a_reading_is_still_a_valid_data_call(tmp_path_factory, pod_root_env, monkeypatch):
  fake = build(tmp_path_factory, "firstquiet", lambda p, ts: (0.0, 0, False) if p == 0 else (55.0, 0, True))
  monkeypatch.setattr(store.Paths, "log_root", lambda: fake.root)
  doc = H.answer("summary", {"route": [fake.route]})[0]
  assert json.dumps(doc, allow_nan=False)
  assert pod(doc, 0)["temperature"]["max_c"] is None and pod(doc, 1)["temperature"]["max_c"] == 55.0
