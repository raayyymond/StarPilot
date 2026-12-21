"""podinspect usb: the USB timeline and its findings from a recorded `usb.<k>.jsonl` (podlog/usbevents.py format)."""
import io
import json
import os
from contextlib import redirect_stdout

import pytest

from openpilot.starpilot.sidepod.podinspect import cli, usbview
from openpilot.starpilot.sidepod.tests.make_fake_route import make_fake_route, pod_root_env  # noqa: F401

S = 1_000_000_000
T0 = 5_000 * S


def ctr(t, msgs_rt, msgs_bulk=0, sync=1, rec=(0, 3, 0, 0), viol=0, ev_fail=0):
  return {"src": "link", "bt": T0 + int(t * S), "slot": 0, "ev": "ctr", "dtMs": 2000,
          "ep": {"rtIn": [msgs_rt, msgs_rt * 100, 40], "rtOut": [msgs_rt // 4, 100, 1], "bulkIn": [msgs_bulk, msgs_bulk * 2000, 3000], "bulkOut": [0, 0, 0]},
          "rec": list(rec), "sync": [sync, 90000, viol, 0], "stale": 0, "evFail": ev_fail, "evSup": 0}


def link(t, ev, **kw):
  return {"src": "link", "bt": T0 + int(t * S), "slot": 0, "ev": ev, **kw}


def kern(t, ev, port="1-1.2", **kw):
  return {"src": "kern", "bt": T0 + int(t * S), "k": int(t * 1e6), "q": 1, "ev": ev, "sev": "warn", "port": port, "dev": "pod", "txt": ev, **kw}


def scenario():
  r = [link(0, "open", serial="PODSN7F3A91C2", transport="usb", linkUps=1, speed=3)]
  n = 0
  for i in range(1, 11):                       # 2 s counter lines; the real-time input stops moving from t = 10 s on
    n = n + 100 if i <= 5 else n
    r.append(ctr(i * 2, n, n * 2))
  r += [link(11, "xfer_err", ep="bulkIn", n=2, total=2), link(11.1, "xfer_err", ep="bulkIn", n=1, total=3), link(11.2, "xfer_err", ep="rtIn", n=1, total=1),
        link(11.3, "crc_err", ep="bulkIn", n=4, total=4), link(11.4, "xfer_err", ep="bulkIn", n=9, total=12),
        kern(12, "error", err=-71), kern(12.5, "disconnect", num=4),
        link(13, "recovery", step="resend", silenceMs=1000), link(14, "usb_reset", ok=1), link(14.5, "close", reason="ladder_exhausted", upMs=14500, linkUps=1),
        kern(15, "enum_start", port="1-1.2"), kern(17, "enum_start", port="1-1.2"),
        link(17.5, "open", serial="PODSN7F3A91C2", transport="usb", linkUps=2, speed=3),
        {"src": "usbev", "bt": T0 + 18 * S, "ev": "suppressed", "n": 77, "what": "kernel lines"}]
  return r


def test_analyze_finds_the_incident():
  doc = usbview.analyze(scenario())
  codes = {f["code"]: f for f in doc["findings"]}
  assert {"usb_link_lost", "usb_recovery_step", "usb_port_reset", "usb_transfer_errors", "usb_error_burst", "usb_endpoint_stalled", "usb_kernel_disconnect",
          "usb_kernel_error", "usb_reenumeration", "usb_record_incomplete"} <= set(codes)
  assert codes["usb_transfer_errors"]["count"] == 17 and codes["usb_transfer_errors"]["endpoints"] == ["bulkIn", "rtIn"]
  assert codes["usb_endpoint_stalled"]["endpoint"] == "rtIn"
  assert codes["usb_reenumeration"]["count"] == 1 and codes["usb_reenumeration"]["port"] == "1-1.2"
  p = doc["pods"][0]
  assert p["link_ups"] == 2 and p["closes"] == 1 and p["counter_lines"] == 10
  assert p["endpoints"]["rtIn"]["msgs"] == 400 and p["endpoints"]["bulkIn"]["max_kbps"] == 3000
  ts = [e["t"] for e in doc["timeline"]]
  assert ts == sorted(ts) and doc["timeline"][0]["ev"] == "open" and "ctr" not in {e["ev"] for e in doc["timeline"]}


def test_quiet_recording_has_no_findings_and_the_stall_needs_the_link_up():
  recs = [link(0, "open", serial="S", transport="usb", linkUps=1, speed=3)] + [ctr(i * 2, 100 * i, sync=1) for i in range(1, 8)]
  assert usbview.analyze(recs)["findings"] == []
  stuck = [ctr(i * 2, 100, sync=0) for i in range(1, 8)]          # sync state 0 = the pod is not talking yet: not a stall
  assert usbview.analyze(stuck)["findings"] == []


def test_recorder_loss_is_a_finding():
  recs = [ctr(2, 10, rec=(0, 3, 0, 0)), ctr(4, 20, rec=(1, 40, 5, 0))]
  f = {x["code"]: x for x in usbview.analyze(recs)["findings"]}
  assert f["usb_recorder_loss"]["count"] == 5


@pytest.fixture(scope="module")
def route(tmp_path_factory, pod_root_env):
  r = make_fake_route(tmp_path_factory.mktemp("usbroute") / "root", route="0000002a--usbtl", n_segments=2, segment_s=4.0, defects=False, video=False)
  recs = scenario()
  half = len(recs) // 2
  for d, part in zip(r.dirs, (recs[:half], recs[half:])):
    with open(os.path.join(d, "usb.0.jsonl"), "w") as f:
      f.write("".join(json.dumps(x) + "\n" for x in part))
  with open(os.path.join(r.dirs[1], "usb.1.jsonl"), "w") as f:
    f.write("{torn line\n")
  return r


def run(route, *args):
  out = io.StringIO()
  with redirect_stdout(out):
    rc = cli.main(["usb", route.route, "--root", route.root, "--pod-root", route.pod_root, *args])
  return rc, out.getvalue()


def test_cli_json_over_two_segments_and_exit_code(route):
  rc, text = run(route, "--json")
  doc = json.loads(text)
  assert rc == 1 and doc["command"] == "usb" and doc["files"] == 3 and doc["damaged_lines"] == 1
  assert doc["segments"] == [0, 1] and any(f["code"] == "usb_link_lost" for f in doc["findings"])
  assert {e["seg"] for e in doc["timeline"]} == {0, 1}


def test_cli_text_timeline(route):
  rc, text = run(route)
  assert "FINDING error usb_link_lost" in text and " disconnect " in text and "reason=ladder_exhausted" in text


def test_route_without_usb_records_says_so(tmp_path_factory, pod_root_env):
  r = make_fake_route(tmp_path_factory.mktemp("nousb") / "root", route="0000002a--nousb", n_segments=1, segment_s=4.0, defects=False, video=False)
  out = io.StringIO()
  with redirect_stdout(out):
    rc = cli.main(["usb", r.route, "--root", r.root, "--pod-root", r.pod_root, "--json"])
  doc = json.loads(out.getvalue())
  assert rc == 0 and doc["files"] == 0 and doc["notes"] and doc["findings"] == []


def test_pre_run_reenumerations_get_times_before_the_run():
    # 4 enumerations of one port were already in the kernel ring when the recorder started (hist, no read time); the recorder's clock pair maps their
    # kernel time to the boot clock: they come out BEFORE the first live record, flagged as history, and the live one stays a re-enumeration of the run
    raw0, bt0 = 900 * S, T0 - 40 * S                     # the clock pair of the recorder's start: boot clock = raw + 4100 s
    hist = [{"src": "kern", "bt": None, "hist": 1, "k": int((raw0 - (30 - 5 * i) * S) // 1000), "q": i, "ev": "enum_start", "sev": "info", "port": "1-1.2", "dev": "pod", "txt": "x"} for i in range(4)]
    recs = hist + [{"src": "usbev", "bt": bt0, "ev": "start"}, {"src": "usbev", "bt": bt0, "raw": raw0, "w": 1000, "ev": "clk", "koff": 0},
                   link(0, "open", serial="S", transport="usb", linkUps=1, speed=3), ctr(2, 10), kern(5, "enum_start", port="1-1.2")]
    doc = usbview.analyze(recs)
    f = {x["code"]: x for x in doc["findings"]}["usb_reenumeration"]
    assert f["count"] == 4 and f["before_run"] == 3          # the first of the four history lines is "the first enumeration"; the next three and the live one are re-enumerations
    pre = [e for e in doc["timeline"] if e.get("hist")]
    assert len(pre) == 4 and all(e["t"] is not None and e["t"] < 0 and e.get("t_est") for e in pre), pre
    assert [e["t"] for e in pre] == sorted(e["t"] for e in pre)
    assert [round(e["t"]) for e in pre] == [-30, -25, -20, -15]       # 30 .. 15 s before the recorder's start (t = 0 is its first live record, the start line)
    assert f["times"][-1] == pytest.approx(40.0 + 5.0, abs=0.01) and f["times"][0] < 0