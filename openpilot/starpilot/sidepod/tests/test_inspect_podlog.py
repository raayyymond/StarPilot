"""The inspector reads the pod log tree (`<pod root>/<route>--<seg>/podlog.zst` + pod_*.hevc, podlog/UPLOADS.md), not the stock rlog.
Old recordings (pod messages inside the stock rlog) still open, labelled "legacy recording". A missing or foreign pod tree gives a
clear error. Each test says what the code did before: it read pod messages from rlog / qlog only, so a new-layout route had none."""
import io
import json
import os
import shutil
from contextlib import redirect_stderr, redirect_stdout

import pytest

from openpilot.starpilot.galaxy import sidepod_http as H
from openpilot.starpilot.sidepod.podinspect import cli, store
from openpilot.starpilot.sidepod.podinspect import commands as C
from openpilot.starpilot.sidepod.tests.make_fake_route import make_fake_route, pod_root_env, read_barcode  # noqa: F401
from openpilot.tools.lib.logreader import LogReader

ROW_KINDS = {"frame", "det", "lane", "video", "imu", "link", "tracks"}     # every pod row type the inspector parses


@pytest.fixture(scope="module")
def new(tmp_path_factory, pod_root_env):
  return make_fake_route(tmp_path_factory.mktemp("new") / "root", route="0000002b--new", n_segments=2, segment_s=6.0, defects=False)


@pytest.fixture(scope="module")
def old(tmp_path_factory, pod_root_env):
  return make_fake_route(tmp_path_factory.mktemp("old") / "root", route="0000002b--old", n_segments=2, segment_s=6.0, defects=False, layout="legacy")


def run_cli(*argv):
  out, err = io.StringIO(), io.StringIO()
  with redirect_stdout(out), redirect_stderr(err):
    code = cli.main([str(a) for a in argv])
  return code, out.getvalue(), err.getvalue()


def test_the_new_layout_keeps_pod_data_out_of_the_stock_log(new):
  kinds = {e.which() for d in new.stock_dirs for e in LogReader(os.path.join(d, "rlog.zst"))}
  assert kinds == {"carState"}                                                 # stock messages only
  assert all(os.path.isfile(os.path.join(d, "podlog.zst")) and os.path.isfile(os.path.join(d, "segment.json")) for d in new.dirs)
  assert any(f.startswith("pod_") for f in os.listdir(new.dirs[0])) and not any(f.startswith("pod_") for f in os.listdir(new.stock_dirs[0]))


def test_a_new_layout_recording_opens_with_every_pod_row_type_and_video(new):
  sel = store.select(new.route, new.root)
  assert sel.layout == "podlog" and sel.segs == [0, 1] and sel.dirs[0] == new.dirs[0]
  kinds = {r["k"] for s in sel.segs for r in store.load_segment(sel, s).rows}
  assert kinds == ROW_KINDS, kinds ^ ROW_KINDS
  doc = C.cmd_summary(new.route, new.root)
  assert doc["layout"] == "podlog" and doc["notes"] == [] and len(doc["pods"]) == 2
  assert {s["kind"] for p in doc["pods"] for s in p["streams"]} >= {"frameMeta", "detections", "lanes", "video", "imu"}
  routes = C.cmd_routes(new.root)["routes"]
  assert [r["route"] for r in routes] == [new.route] and routes[0]["layout"] == "podlog" and routes[0]["cameras"] == ["lf", "lr", "rf", "rr"]
  frame = C.cmd_frame(new.route, "lf", 2.0, new.root, overlay=())             # the picture comes from the video next to podlog.zst
  assert frame["video"] is True
  from PIL import Image
  assert read_barcode(Image.open(io.BytesIO(frame["_image"])))[2] == frame["frame_id"]


def test_a_pod_log_tree_without_the_stock_route_still_opens(new, tmp_path):
  stock = tmp_path / "empty_stock"                                             # the stock deleter may have removed the route
  stock.mkdir()
  assert C.cmd_summary(new.route, str(stock))["layout"] == "podlog"


def test_a_legacy_recording_opens_labelled_and_gives_the_same_numbers(new, old):
  doc = C.cmd_summary(old.route, old.root)
  assert doc["layout"] == "legacy" and doc["notes"] == [store.LEGACY_NOTE] and "legacy recording" in doc["notes"][0]
  ref = C.cmd_summary(new.route, new.root)
  streams = lambda d: [p["streams"] for p in d["pods"]]   # noqa: E731
  assert streams(doc) == streams(ref) and doc["findings"] == ref["findings"] and doc["duration_s"] == ref["duration_s"]
  entry = C.cmd_routes(old.root, old.route)["routes"][0]
  assert entry["layout"] == "legacy" and entry["pod_data"] is True and "legacy recording" in entry["notes"][0]
  code, out, err = run_cli("summary", old.route, "--root", old.root)
  assert "legacy recording" in out and code in (0, 1), err
  code, out, err = run_cli("routes", "--root", old.root, "--route", old.route)
  assert "legacy recording" in out and code == 0, err
  assert C.cmd_frame(old.route, "lf", 2.0, old.root, overlay=())["video"] is True        # video of an old recording: next to its rlog


def test_a_missing_pod_tree_is_a_clear_message_not_a_crash(new, tmp_path, monkeypatch):
  root = tmp_path / "root"
  shutil.copytree(new.stock_dirs[0], root / os.path.basename(new.stock_dirs[0]))         # the stock segment only, its rlog has no pod message
  monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "no_pod_tree_here"))
  with pytest.raises(store.InspectError) as e:
    C.cmd_summary(new.route, str(root))
  assert e.value.code == "no_pod_data" and "no pod log tree" in e.value.message and "no pod messages" in e.value.message
  code, out, err = run_cli("summary", new.route, "--root", root, "--json")
  doc = json.loads(err)
  assert code == 2 and out == "" and doc["error"]["code"] == "no_pod_data" and "Traceback" not in err
  code, out, err = run_cli("summary", new.route, "--root", root)
  assert code == 2 and err.startswith("error:") and "no pod log tree" in err
  listing = C.cmd_routes(str(root), all_routes=True)["routes"]                             # the listing says so too
  assert listing[0]["pod_data"] is False and listing[0]["layout"] is None
  assert H.STATUS["no_pod_data"] == 404


def test_a_pod_tree_whose_segment_names_do_not_match_is_refused(new, tmp_path, monkeypatch):
  # (a) segment.json of a directory names another route: a copied / renamed tree
  pod = tmp_path / "pod_a"
  shutil.copytree(os.path.dirname(new.dirs[0]), pod)
  meta = pod / os.path.basename(new.dirs[0]) / "segment.json"
  meta.write_text(json.dumps({"route": "someone-else", "segment": 0}))
  monkeypatch.setenv("POD_LOG_ROOT", str(pod))
  with pytest.raises(store.InspectError) as e:
    C.cmd_summary(new.route, new.root)
  assert e.value.code == "pod_tree_mismatch" and "does not belong" in e.value.message
  code, out, err = run_cli("summary", new.route, "--root", new.root, "--json")
  assert code == 2 and json.loads(err)["error"]["code"] == "pod_tree_mismatch"
  # (b) the pod tree holds the right route, but segments that the stock route does not have
  pod_b = tmp_path / "pod_b"
  for i, d in enumerate(new.dirs):
    shutil.copytree(d, pod_b / f"{new.route}--{i + 40}")
    (pod_b / f"{new.route}--{i + 40}" / "segment.json").write_text(json.dumps({"route": new.route, "segment": i + 40}))
  monkeypatch.setenv("POD_LOG_ROOT", str(pod_b))
  with pytest.raises(store.InspectError) as e:
    C.cmd_summary(new.route, new.root)
  assert e.value.code == "pod_tree_mismatch" and "no segment in common" in e.value.message
  # (c) an explicit --pod-root that holds other routes only (the default root is free to hold anything)
  other = tmp_path / "pod_c"
  shutil.copytree(new.dirs[0], other / "0000ffff--other--0")
  (other / "0000ffff--other--0" / "segment.json").write_text(json.dumps({"route": "0000ffff--other", "segment": 0}))
  code, out, err = run_cli("summary", new.route, "--root", new.root, "--pod-root", other, "--json")
  assert code == 2 and json.loads(err)["error"]["code"] == "pod_tree_mismatch" and "0000ffff--other" in err
  assert store.POD_ROOT.get() is None                                                    # restored after the command
  assert H.STATUS["pod_tree_mismatch"] == 409
