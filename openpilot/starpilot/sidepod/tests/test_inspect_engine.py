"""The side-pod inspector against the fake route generator's ground truth (POD_LINK_DESIGN section 8)."""
import io
import json
from contextlib import redirect_stderr, redirect_stdout

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.podinspect import cli, store
from openpilot.starpilot.sidepod.tests.make_fake_route import CLOCK, T0, make_fake_route, pod_root_env, read_barcode  # noqa: F401

CAM = {(0, 0): "lf", (0, 1): "lr", (1, 0): "rf", (1, 1): "rr"}


@pytest.fixture(scope="module")
def fake(tmp_path_factory, pod_root_env):
  return make_fake_route(tmp_path_factory.mktemp("fake") / "root", route="0000002a--fake", n_segments=3, segment_s=10.0)


@pytest.fixture(scope="module")
def clean(tmp_path_factory, pod_root_env):
  return make_fake_route(tmp_path_factory.mktemp("clean") / "root", route="0000002a--clean", n_segments=1, segment_s=6.0, defects=False, video=False)


@pytest.fixture(scope="module")
def led(tmp_path_factory, pod_root_env):
  return make_fake_route(tmp_path_factory.mktemp("led") / "root", route="0000002a--led", n_segments=1, segment_s=4.0, defects=False, led_frames={5: 80, 12: 120})


@pytest.fixture(scope="module")
def h264(tmp_path_factory, pod_root_env):
  return make_fake_route(tmp_path_factory.mktemp("h264") / "root", route="0000002a--h264", n_segments=1, segment_s=4.0, defects=False, codec="h264")


def run_cli(*argv):
  out, err = io.StringIO(), io.StringIO()
  with redirect_stdout(out), redirect_stderr(err):
    code = cli.main([str(a) for a in argv])
  return code, out.getvalue(), err.getvalue()


def counts(doc):
  out = {}
  for f in doc["findings"]:
    key = (f["code"], f["pod"], f["cam"])
    out[key] = out.get(key, 0) + f["count"]
  return out


def expected_findings(fake):
  t = fake.truth
  exp = {}
  for (pod, cam), n in t["frames_lost"].items():
    if n:
      exp[("frame_id_gap", pod, cam)] = n
  for (pod, cam), gaps in t["au_seq_gaps"].items():
    if gaps:
      exp[("au_seq_gap", pod, cam)] = sum(n for _, n in gaps)
  for (pod, cam), n in t["video_not_written"].items():
    exp[("video_not_written", pod, cam)] = n
  for (pod, cam), n in t["missing_detections"].items():
    if n:
      exp[("missing_detections", pod, cam)] = n
  for (pod, cam), n in t["missing_lanes"].items():
    if n:
      exp[("missing_lanes", pod, cam)] = n
  for pod, n in t["batch_seq_gaps"].items():
    if n:
      exp[("batch_seq_gap", pod, None)] = n
  for pod, n in t["tick_discontinuities"].items():
    if n:
      exp[("tick_discontinuity", pod, None)] = n
  for pod, n in t["rt_seq_gaps"].items():
    exp[("rt_seq_gap", pod, None)] = n
  for pod, n in t["unconverted"].items():
    if n:
      exp[("times_not_converted", pod, None)] = n
  for e in t["holdover"]:
    exp[("sync_holdover", e["pod"], None)] = 1
  for e in t["disconnects"]:
    exp[("pod_disconnect", e["pod"], None)] = 1
    exp[("recovery", e["pod"], None)] = 1
    exp[("fault", e["pod"], None)] = 1   # the stale-lane fault bit is raised after the reconnect
  for e in t["stale"]:
    exp[("stream_stale", e["pod"], e["cam"])] = 1
  return exp


def test_every_injected_defect_found_and_counted_exactly(fake):
  doc = C.cmd_summary(fake.route, fake.root)
  assert counts(doc) == expected_findings(fake)
  assert doc["schema_version"] == store.SCHEMA_VERSION
  assert [h["health"] for h in doc["segment_health"]] == ["bad"] * 3


def test_defect_times_agree_with_truth(fake):
  doc = C.cmd_summary(fake.route, fake.root)
  first = {(f["code"], f["pod"]): f["first_t"] for f in doc["findings"]}
  hold = fake.truth["holdover"][0]
  disc = fake.truth["disconnects"][0]
  assert hold["t0"] - 0.1 <= first[("sync_holdover", 0)] <= hold["t0"] + 0.6   # state changes are noticed at the next link state
  assert disc["t0"] - 0.1 <= first[("pod_disconnect", 1)] <= disc["t0"] + 0.6
  assert abs(doc["duration_s"] - 3 * fake.segment_s) < 1.0


def test_clean_route_has_no_findings_and_exit_zero(clean):
  assert C.cmd_summary(clean.route, clean.root)["findings"] == []
  code, out, err = run_cli("summary", clean.route, "--root", clean.root, "--json")
  assert code == 0 and err == ""
  assert json.loads(out)["findings"] == []


def test_exit_codes_and_json_errors(fake):
  code, out, _ = run_cli("summary", fake.route, "--root", fake.root, "--json")
  assert code == 1 and json.loads(out)["n_findings"] > 0
  code, out, err = run_cli("summary", "nope--0", "--root", fake.root, "--json")
  assert code == 2 and out == ""
  doc = json.loads(err)
  assert doc["error"]["code"] == "route_not_found" and doc["schema_version"] == store.SCHEMA_VERSION
  code, out, err = run_cli("summary", "nope--0", "--root", fake.root)
  assert code == 2 and err.startswith("error:")


def test_single_segment_selection(fake):
  doc = C.cmd_summary(f"{fake.route}/1", fake.root)
  assert doc["segments"] == [1]
  assert ("frame_id_gap", 0, 0) in counts(doc) and ("frame_id_gap", 1, 1) not in counts(doc)
  assert C.cmd_summary(f"{fake.route}/0:2", fake.root)["segments"] == [0, 1]   # B is excluded


def _stage(doc, kind, stage):
  s = next(s for s in doc["streams"] if s["kind"] == kind)
  return s["latency_ms"][stage]


@pytest.mark.parametrize("pod,cam", [(0, 0), (0, 1), (1, 0)])
def test_latency_percentiles_match_truth(fake, pod, cam):
  doc = C.cmd_streams(fake.route, fake.root, pod=pod, cam=CAM[(pod, cam)])
  for kind, key, stages in (("frameMeta", "frame", ("capture", "link", "publish", "total")),
                            ("detections", "det", ("ml_det", "total")), ("lanes", "lane", ("ml_lane", "total"))):
    for stage in stages:
      truth = fake.latency[(pod, cam, key)][stage] / 1e6
      got = _stage(doc, kind, stage)
      if pod == 1:   # the pod restarts mid-route and has unconverted stamps: only the converted ones are measured
        assert got["n"] <= len(truth)
        continue
      assert got["n"] == len(truth)
      for q, name in ((50, "p50"), (95, "p95")):
        assert got[name] == pytest.approx(np.percentile(truth, q), abs=0.15 if stage != "link" else 0.3), (kind, stage, name)
      assert got["max"] == pytest.approx(truth.max(), abs=0.5)


def test_stream_presence_and_loss_accounting(fake):
  doc = C.cmd_streams(fake.route, fake.root, pod=0, cam="lf")
  video = next(s for s in doc["streams"] if s["kind"] == "video")
  assert video["lost"].get("au_seq_gap") == 3
  assert len(video["presence"]) >= 1
  frame = next(s for s in doc["streams"] if s["kind"] == "frameMeta")
  assert frame["lost"] == {"frame_id_gap": 2}
  assert frame["rate_hz"] == pytest.approx(20.0, abs=0.5)
  series = C.cmd_streams(fake.route, fake.root, pod=0, cam="lf", series=30)["streams"][0]["series"]
  assert len(series["total_p50_ms"]) == 30 and any(v is not None for v in series["total_p50_ms"])


def test_refit_recovers_the_clock_model(fake):
  doc = C.cmd_sync(fake.route, fake.root)
  p0 = next(p for p in doc["pods"] if p["pod"] == 0)
  sess = p0["refit"]["sessions"][0]
  x0 = (fake.t0_ns - T0) / 1e9
  c = CLOCK[0]
  # drift: the quadratic's slope in the middle of the route; the offset: the pod-minus-comma clock at route t0, seen from
  # the one-sided up-samples, i.e. low by the link's minimum delay (160 us here) and never above the truth.
  mid = x0 + 15.0
  assert sess["drift_ppb"] == pytest.approx(c["B"] + 2 * c["C"] * mid, abs=1500)
  truth_off = c["A"] + c["B"] * x0 + c["C"] * x0 ** 2
  assert -300e3 <= sess["offset_ns_at_route_t0"] - truth_off <= 50e3
  assert sess["residual_rms_ns"] < 60e3
  assert 0.4 < p0["online"]["state_share"]["holdover"] * 30 / 3.0 < 1.6   # 3 s of holdover in 30 s
  p1 = next(p for p in doc["pods"] if p["pod"] == 1)
  assert len(p1["refit"]["sessions"]) == 2   # the reconnect starts a new session with its own model
  assert doc["pods"][0]["refit"]["diff_vs_online"]["centred_rms_us"] < 40


def test_frame_found_for_a_time_is_that_frame(fake):
  for cam in ("lf", "lr", "rf", "rr"):
    for t in (0.5, 7.3, 12.0, 19.99, 26.0):
      doc = C.cmd_frame(fake.route, cam, t, fake.root, overlay=())
      from PIL import Image
      img = Image.open(io.BytesIO(doc["_image"]))
      pod, c, fid = read_barcode(img)
      assert (pod, c) == next(k for k, v in CAM.items() if v == cam)
      assert fid == doc["frame_id"] and doc["video"] is True
      assert abs(doc["t"] - t) < 0.06 or (cam == "rf" and 13.5 < t < 16.5)   # the right pod was disconnected 13.75..16.25 s
      assert doc["next_t"] is None or doc["next_t"] > doc["t"] > (doc["prev_t"] or -1)


def test_frame_overlay_and_width_and_degradation(fake):
  doc = C.cmd_frame(fake.route, "lf", 12.9, fake.root, overlay=("dets", "lanes", "tracks"), width=160, calib=fake.calib)
  from PIL import Image
  assert Image.open(io.BytesIO(doc["_image"])).size[0] == 160
  assert doc["overlays"]["lanes"] >= 1
  assert "tracks" in doc["overlays"]
  assert doc["sync"] in ("locked", "holdover")
  # without a calibration the track overlay degrades with a note instead of failing
  doc = C.cmd_frame(fake.route, "lf", 12.9, fake.root, overlay=("tracks",))
  assert doc["notes"]


def test_frame_without_video_degrades(clean):
  doc = C.cmd_frame(clean.route, "lf", 2.0, clean.root)
  assert doc["video"] is False and doc["notes"] and doc["_image"]


def test_h264_fallback(h264):
  from PIL import Image
  doc = C.cmd_frame(h264.route, "rf", 2.0, h264.root, overlay=())
  assert read_barcode(Image.open(io.BytesIO(doc["_image"])))[2] == doc["frame_id"]


def test_ledcheck_finds_the_step_row_and_matches_edges(led, tmp_path):
  doc = C.cmd_ledcheck(led.route, led.root, "lf")
  rows = {f["frame_id"]: f["step_row"] for f in doc["frames"]}
  assert set(rows) == {5, 12}
  assert abs(rows[5] - 80) <= 1 and abs(rows[12] - 120) <= 1
  edges = tmp_path / "edges.json"
  edges.write_text(json.dumps(led.led["edges_pod_ns"]))
  doc = C.cmd_ledcheck(led.route, led.root, "lf", edges=str(edges))
  assert doc["summary"]["pass_median_within_2_rows"] is True and doc["findings"] == []


def test_tracks_export_and_bounded_output(fake, tmp_path):
  doc = C.cmd_tracks(fake.route, fake.root, t0=10.0, t1=10.5, lanes=True)
  rec = doc["records"][0]
  assert len(rec["tracks"]) == 4 and rec["lanes"]["boundaries"] and set(rec["zones"]) == {"left", "right"}
  assert doc["zone_geometry"]["lat_max"] == pytest.approx(3.12)      # the generic car zone (podcal.car.zone_config: outer edge 3.0 m + 2 x the 0.06 m y sigma)
  assert C.cmd_tracks(fake.route, fake.root, side="left", limit=3)["records"][0]["zones"].keys() == {"left"}
  few = C.cmd_tracks(fake.route, fake.root, limit=3)
  assert len(few["records"]) == 3 and few["truncated"] is True
  rows = C.cmd_export(fake.route, fake.root, limit=10)
  assert len(rows["rows"]) == 10 and rows["truncated"] is True
  out = tmp_path / "x.csv"
  code, stdout, _ = run_cli("export", fake.route, "--root", fake.root, "--csv", "-o", out, "--json")
  assert code == 0
  lines = out.read_text().splitlines()
  n_frames = sum(v for k, v in fake.truth["counts"].items() if k[0] == "frame")
  assert json.loads(stdout)["rows_written"] == len(lines) - 1 and len(lines) - 1 >= n_frames - 1
  code, text, _ = run_cli("tracks", fake.route, "--root", fake.root, "--t0", 10, "--t1", 10.1, "--csv")
  assert code == 0 and text.splitlines()[0].startswith("t,left_zone")


def test_routes_listing(fake, clean, led, h264):
  doc = C.cmd_routes(fake.root, limit=0)       # the module's pod log root holds the routes of all its fixtures
  assert {r["route"] for r in doc["routes"]} == {fake.route, clean.route, "0000002a--led", "0000002a--h264"}
  entry = next(r for r in doc["routes"] if r["route"] == fake.route)
  assert entry["segment_count"] == 3 and entry["cameras"] == ["lf", "lr", "rf", "rr"] and entry["layout"] == "podlog"
  doc = C.cmd_routes(fake.root, fake.route, health=True)
  assert [s["health"] for s in doc["routes"][0]["segments"]] == ["bad"] * 3
  assert [s["health"] for s in C.cmd_routes(clean.root, clean.route, health=True)["routes"][0]["segments"]] == ["ok"]


def test_help_documents_every_command(capsys):
  with pytest.raises(SystemExit) as e:
    cli.main(["--help"])
  assert e.value.code == 0
  text = capsys.readouterr().out.lower()
  for name in ("routes", "summary", "streams", "sync", "frame", "tracks", "ledcheck", "export", "findings", "error", "--json", "--limit"):
    assert name in text


def test_time_flags_are_counted_and_exported_for_every_stamped_row_kind():
  # design 5.7: every stamped message (frame, detections, lanes, video, imu) has its own timeFlags; the inspector shows them all
  from openpilot.starpilot.sidepod.podinspect.analyze import Stream
  for kind in ("frame", "det", "lane", "video", "imu"):
    s = Stream(kind, 0, 0, "left")
    s.seen({"sync": "locked", "tflags": 0b100000001}, 1, 2, 3, kind)
    s.seen({"sync": "locked", "tflags": 0b1}, 2, 3, 4, kind)
    assert dict(s.tflag_counts) == {0: 2, 8: 1}, kind
  row = {}
  C._merge(row, {"k": "det", "n": 1, "done_p": 1, "tx_p": 2, "done": 0, "rx": 3, "pub": 4, "conv": False, "mid_ok": False, "tflags": 0x82})
  C._merge(row, {"k": "lane", "n": 1, "done_p": 1, "tx_p": 2, "done": 0, "rx": 3, "pub": 4, "conv": False, "mid_ok": False, "tflags": 0x1})
  C._merge(row, {"k": "video", "au": 1, "written": True, "segnum": 0, "offset": 0, "length": 1, "enc_p": 1, "tx_p": 2, "enc": 0, "rx": 3,
                 "written_ns": 5, "pub": 4, "conv": False, "mid_ok": False, "tflags": 0x110})
  assert (row["det_time_flags"], row["lane_time_flags"], row["video_time_flags"]) == (0x82, 0x1, 0x110)
  assert {"det_time_flags", "lane_time_flags", "video_time_flags"} <= set(C.EXPORT_COLUMNS)


def test_stream_document_carries_time_flags_for_every_kind(fake):
  doc = C.cmd_streams(fake.route, fake.root, pod=0, cam="lf")
  kinds = {s["kind"] for s in doc["streams"]}
  assert {"frameMeta", "video"} <= kinds
  assert all(isinstance(s["time_flags"], dict) for s in doc["streams"])   # present on every stream kind (empty: no bit set)


def _stale_findings(tmp_path_factory, name, override):
  doc = C.cmd_summary(*_route(tmp_path_factory, name, override))
  return [f for f in doc["findings"] if f["code"] == "stream_stale"]


def _route(tmp_path_factory, name, override):
  root = tmp_path_factory.mktemp(name) / "root"
  r = make_fake_route(root, route=f"0000002a--{name}", n_segments=1, segment_s=6.0, defects=False, video=False, stream_override=override)
  return r.route, r.root


def test_stream_stale_start_up_grace(tmp_path_factory, pod_root_env):
  """The real recording had 8 false stream_stale at t = 1.0 s (first frame 1.2 s): none now, before the first message or within 2 s of the start."""
  def startup(pod, kind, cam, ts):
    if pod == 0 and ts < 1.3:
      return True, 0          # flagged stale, no message yet
    if pod == 0 and ts < 2.0:
      return True, 5          # started, still flagged inside the 2 s grace
    return None
  assert _stale_findings(tmp_path_factory, "grace", startup) == []


def test_stream_stale_still_found_after_the_grace_and_never_started_is_reported(tmp_path_factory, pod_root_env):
  def broken(pod, kind, cam, ts):
    if pod == 0 and (kind, cam) == ("lanes", 1):
      return True, 0          # never delivers a message
    if pod == 0 and (kind, cam) == ("detections", 0) and 3.0 <= ts < 4.2:
      return True, 60         # a real stall after the start
    return None
  f = _stale_findings(tmp_path_factory, "never", broken)
  assert len(f) == 2, f
  never = [x for x in f if x.get("never_started")]
  stall = [x for x in f if not x.get("never_started")]
  assert [(x["stream"], x["cam"]) for x in never] == [("lanes", 1)]       # never started: reported once the grace is over
  assert [(x["stream"], x["cam"]) for x in stall] == [("detections", 0)]  # a stall of a running stream: as before


def test_a_camera_is_named_by_the_position_the_pod_announced(tmp_path_factory, pod_root_env):
  """podlinkd names a video file by the announced position: a pod whose camera 0 is the rear one must get its frames, rows and streams
  under `lr` / `rr`, and the picture found under a name must be that camera's"""
  r = make_fake_route(tmp_path_factory.mktemp("swapped") / "root", route="0000002a--swapped", n_segments=1, segment_s=6.0, defects=False,
                      reverse_positions=True)
  from PIL import Image
  wire = {"lf": (0, 1), "lr": (0, 0), "rf": (1, 1), "rr": (1, 0)}
  for name, want in wire.items():
    doc = C.cmd_frame(r.route, name, 3.0, r.root, overlay=())
    assert doc["video"] is True, name
    pod, c, fid = read_barcode(Image.open(io.BytesIO(doc["_image"])))
    assert (pod, c) == want and fid == doc["frame_id"] and doc["cam"] == name
    streams = C.cmd_streams(r.route, r.root, cam=name)["streams"]
    assert streams and {(s["pod"], s["cam"]) for s in streams} == {(want[0], name)}
  sel = store.select(r.route, r.root)
  names = {(row["pod"], row["frame_id"], row["cam"]) for row in C.iter_export(sel)}
  assert {n for _, _, n in names} == set(wire)
  for seg in sel.segs:
    for row in store.load_segment(sel, seg).rows:
      if row["k"] == "frame":
        name = next(n for n, w in wire.items() if w == (0 if row["side"] == "left" else 1, row["cam"]))
        assert (row["pod"], row["fid"], name) in names


def test_positions_come_from_link_rows_with_a_side_and_two_opposite_cameras():
  def link(side, first, second=None):
    cams = [{"cam": 0, "position": first}, {"cam": 1, "position": second or {"forward": "rear", "rear": "forward"}[first]}]
    return {"k": "link", "pods": [{"side": side, "cameras": cams}]}
  assert store.positions_in([]) == {}
  assert store.positions_in([link("left", "forward")]) == {("left", 0): "f", ("left", 1): "r"}
  assert store.positions_in([link("right", "rear")]) == {("right", 0): "r", ("right", 1): "f"}
  assert store.positions_in([link("left", "forward"), link("left", "rear"), link("left", "rear")])[("left", 0)] == "r"
  assert store.positions_in([link("unknown", "rear"), link("left", "rear", "rear"), {"k": "link", "pods": []}, {"k": "frame"}]) == {}
  assert store.cam_name("left", 0) == "lf" and store.cam_name("left", 0, {("left", 0): "r"}) == "lr"


def test_ledcheck_reads_the_video_of_the_camera_it_is_asked_for_by_position(tmp_path_factory, pod_root_env):
  """the LED pictures are wire camera 0 of pod 0; on a pod that announces camera 0 as the rear one that is `lr`"""
  r = make_fake_route(tmp_path_factory.mktemp("ledswapped") / "root", route="0000002a--ledswapped", n_segments=1, segment_s=4.0, defects=False,
                      led_frames={5: 80, 12: 120}, reverse_positions=True)
  found = {f["frame_id"]: f["step_row"] for f in C.cmd_ledcheck(r.route, r.root, "lr")["frames"]}
  assert {fid: found.get(fid) for fid in r.led["rows"]} == r.led["rows"]
  assert not {f["frame_id"] for f in C.cmd_ledcheck(r.route, r.root, "lf")["frames"]} & set(r.led["rows"])
