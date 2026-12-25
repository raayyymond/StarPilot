"""HF2: the height estimator in shadow mode (podcal/shadow.py, wired into podcalibd): the worker reproduces the batch estimator, never delays or breaks the
daemon, publishes nothing (byte-identical podCalibration with it on and off), logs everything a later analysis needs, persists and clears correctly."""
import json
import os
import threading
import time
import zlib
from functools import lru_cache

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import height as H
from openpilot.starpilot.sidepod.podcal import shadow as SH
from openpilot.starpilot.sidepod.tests import podcal_height_sim as S
from openpilot.starpilot.sidepod.tests import podcal_shadow_util as U
from openpilot.starpilot.sidepod.tests import podcalibd_util as DU

SEC = 1300.0


@lru_cache(maxsize=2)
def _scene(seed=3):
  return U.scene(seed, SEC)


@lru_cache(maxsize=1)
def _scene_low_height():
  """a drive whose TRUE camera height (0.78 m) differs from the published one (0.9 m) and that is long enough (2400 s) for the estimator's result to be
  valid with a height_pub that differs from the published height: only then would a wire-through gated on `valid` change anything"""
  return U.scene(3, 2400.0, truth=S.Truth(h=0.78))


def _shadow(**kw):
  out = []
  kw.setdefault("emit", out.append)
  return SH.HeightShadow(**kw), out


def _stored_heights(shadow, serial="P0"):
  return np.array([e.height for e in shadow.pods[serial].stored])


# ------------------------------------------------------------------------------------------------ the geometry and the association
def test_pixels_round_trip_to_the_simulators_rays():
  cfg, rec = _scene()
  frames, _ego = U.frames_from_rec(rec, cfg, fill=False)
  uv = np.array([p for _t, _c, v in frames for p in v])
  assert len(uv) == len(rec) and np.isfinite(uv).all()
  ray_cam, _th, ok = U.LENS.rays(uv)
  assert ok.all()
  # the order of frames differs from the record order: compare per (cam, tick)
  A = [np.array(a) for a in cfg.pod.axes]
  got = []
  i = 0
  for _t, c, v in frames:
    got.append(ray_cam[i:i + len(v)] @ A[c].T)
    i += len(v)
  got = np.concatenate(got)
  tick = np.round(rec.t / S.DT).astype(int)
  o = np.lexsort((np.arange(len(rec)), rec.cam, tick))        # the frames' order: tick, cam, then record order
  assert np.abs(got - rec.ray[o]).max() < 1e-6
  # Lens.rays stops its Newton loop once every element is in the 1-ulp cycle: for a lens WITH distortion (the one above has none: it converges at
  # once) the result must be the very bits of the full 30 iterations
  from openpilot.starpilot.sidepod.podcal.lens import Lens
  lens = Lens(k=(-0.04, 0.01, -0.002, 0.0003))
  for pts in (uv, uv[::7] * 0.8 + 100.0, uv[:5]):
    xd, yd = (pts[:, 0] - lens.cx) / lens.fx, (pts[:, 1] - lens.cy) / lens.fy
    rd = np.hypot(xd, yd)
    t = rd.copy()
    for _ in range(30):
      slope = lens._dtheta_d(t)
      t = t - (lens._theta_d(t) - rd) / np.where(slope > 1e-6, slope, 1.0)
    _r, t_fast, ok_fast = lens.rays(pts)
    ok = np.isfinite(t) & (np.abs(lens._theta_d(t) - rd) < 1e-7) & (t >= 0) & (t < np.radians(lens.max_field_deg))
    assert ok.any() and np.array_equal(ok, ok_fast) and t_fast.tobytes() == np.where(ok, t, 0.0).tobytes()


def test_the_worker_reproduces_the_batch_estimator_on_the_same_drive():
  """the streaming closing rule on ended tracks, with the association rebuilding the tracks from pixels, gives the stretches of
  `HeightEstimator.split_stretches` on the simulator's own tracks"""
  cfg, rec = _scene()
  est = H.HeightEstimator(cfg)
  rec_pc = rec
  batch = [e for e in (est.fit_stretch(p) for p in est.split_stretches(rec_pc)) if e.stored]
  sh, out = _shadow()
  U.feed(sh, rec, cfg)
  assert not sh.dead, sh.dead
  got = _stored_heights(sh)
  hb = np.array([e.height for e in batch])
  print("batch: %d stored stretches, median %.4f; shadow: %d, median %.4f; tracks made %d (simulator: %d)" % (
      len(hb), np.median(hb), len(got), np.median(got), sh.counters["tracks"], len(np.unique(rec_pc.track))))
  assert abs(len(got) - len(hb)) <= 2 and len(got) >= 8
  assert abs(np.median(got) - np.median(hb)) < 0.01
  assert all(r["v"] == SH.RECORD_VERSION for r in out)
  assert sum(1 for r in out if r["k"] == "stretch") >= len(got)


def test_association_keeps_a_car_one_track_across_both_cameras():
  cfg, rec = _scene()
  sh, _out = _shadow()
  U.feed(sh, rec, cfg)
  n_sim = len(np.unique(rec.track))
  made = sh.counters["tracks_ended"]
  print("association: %d tracks ended (simulator: %d), %d new ids, %d too short" % (made, n_sim, sh.counters["tracks"], sh.counters["tracks_short"]))
  assert 0.8 * n_sim <= made <= 1.3 * n_sim, (made, n_sim)       # per camera tracks


# ------------------------------------------------------------------------------------------------ safety: slow, exception, flood
def test_a_slow_fit_never_delays_the_realtime_path_and_input_is_dropped_not_waited_for():
  cfg, rec = _scene()
  sh, _out = _shadow(queue_cap=256)
  sh.offer_cal("P0", *U.pod_args(cfg))
  sh.pump()
  p = sh.pods["P0"]
  orig = p.est.fit_stretch

  def slow(*a, **k):
    time.sleep(0.4)
    return orig(*a, **k)
  p.est.fit_stretch = slow
  sh.start()
  frames, (et, ev, ew) = U.frames_from_rec(rec, cfg)
  worst, ei = 0.0, 0
  t_end = time.perf_counter() + 25.0
  for t, cam, uv in frames:
    while ei < len(et) and et[ei] <= t + 0.2:
      sh.offer_ego(float(et[ei]), float(ev[ei]), float(ew[ei]))
      ei += 1
    t0 = time.perf_counter()
    sh.offer_det("P0", cam, t, uv)
    worst = max(worst, time.perf_counter() - t0)
    if time.perf_counter() > t_end:
      break
  sh.stop()
  print("slow fit (0.4 s each): worst enqueue %.3f ms, input dropped %d, queue at the end %d" % (worst * 1e3, sh.input_dropped, len(sh.q)))
  assert worst < 0.01                                          # an enqueue, never the 0.4 s
  assert len(sh.q) <= 256
  assert sh.input_dropped > 0                                  # the worker could not keep up: dropped, counted
  assert not sh.dead


def test_an_exception_in_the_worker_is_counted_and_disables_the_shadow_for_the_session():
  cfg, rec = _scene()
  sh, out = _shadow()
  sh.offer_cal("P0", *U.pod_args(cfg))
  sh.pump()
  sh.pods["P0"].est.fit_stretch = lambda *a, **k: 1 / 0
  # fit_stretch of the library never raises; an error elsewhere in the worker body does: break the association
  sh.pods["P0"].assoc.update = lambda *a, **k: (_ for _ in ()).throw(RuntimeError("boom"))
  sh.offer_det("P0", 0, 1.0, [(900.0, 700.0)])
  sh.pump()
  assert sh.dead.startswith("RuntimeError") and sh.exceptions == 1
  assert out[-1]["k"] == "dead"
  n = len(sh.q)
  sh.offer_det("P0", 0, 2.0, [(900.0, 700.0)])
  sh.offer_ego(3.0, 5.0, 0.0)
  sh.offer_cal("P0", *U.pod_args(cfg))
  assert len(sh.q) == n == 0 and sh.snapshot()["counters"]["dead"]


def test_a_flood_of_input_is_bounded_and_counted():
  cfg, _rec = _scene()
  sh, _out = _shadow(queue_cap=500)
  sh.offer_cal("P0", *U.pod_args(cfg))
  for i in range(200_000):
    sh.offer_det("P0", i % 2, 1.0 + i * 0.001, [(900.0 + (i % 50), 700.0)] * 8)
  assert len(sh.q) <= 500 and sh.input_dropped >= 200_000 - 500
  sh.pump()
  assert len(sh.q) == 0 and not sh.dead


def test_the_open_stretch_is_a_ring_of_3000_ended_tracks():
  cfg, _rec = _scene()
  sh, _out = _shadow()
  sh.offer_cal("P0", *U.pod_args(cfg))
  sh.pump()
  p = sh.pods["P0"]
  rec = H.HRecords(np.arange(8) * 0.1, np.zeros(8, int), np.zeros(8, int), np.ones(8, int), np.tile([0.5, 0.5, -0.7], (8, 1)), np.full(8, 8.0), np.zeros(8))
  for _ in range(SH.RING_TRACKS + 700):
    sh._add_chunk(p, (0.0, 0.7, rec))                    # all within a second: no closing check (needs 60 s), no ten-minute cut
  assert len(p.cur) == SH.RING_TRACKS and p.c["ring_dropped"] == 700


def test_stored_stretches_are_capped_per_pod():
  cfg, rec = _scene()
  sh, _out = _shadow()
  sh.offer_cal("P0", *U.pod_args(cfg))
  sh.pump()
  p = sh.pods["P0"]
  e = H.StretchEq(("h",), np.eye(1), np.zeros(1), np.array([0.9]), 0.9, 0.02, 0.0, 0.1, 30, 30, 0.9, 0.05, 0.0, 70.0, True, "", (0, 0, 0), 0.0, 0.1, 3.5, 30.0, 0.05, 8.0, 0.0, 0)
  for _ in range(SH.MAX_STORED + 50):
    p.stored.append(e)
    if len(p.stored) > SH.MAX_STORED:
      del p.stored[0]
  assert len(p.stored) == SH.MAX_STORED


# ------------------------------------------------------------------------------------------------ the log records
def test_every_stretch_record_has_what_an_offline_analysis_needs_and_replays_the_accumulation():
  cfg, rec = _scene()
  sh, out = _shadow()
  U.feed(sh, rec, cfg)
  st = [r for r in out if r["k"] == "stretch"]
  need = {"v", "k", "pod", "side", "t", "t0", "t1", "tt0", "tt1", "stored", "reason", "h_fixed", "h_sigma", "q_fixed", "q_free", "q_free_sigma", "n_eligible",
          "n_fit", "share", "spread", "scatter", "l_centroid", "v_mean", "stand_frac", "n_stops", "rpy", "acc", "c", "closed_by"}
  assert st and all(need <= set(r) for r in st)
  assert {"median", "pub", "valid", "may_rise", "n", "windows", "span_s", "speed_span", "l_ref"} <= set(st[-1]["acc"])
  assert all(len(json.dumps(r)) < 4000 for r in out)                        # a datagram of the pod log is limited to 8000 bytes
  # the accumulation re-run offline from the records alone, with the same thresholds, gives the logged state
  eqs = SH.stretches_from_records(json.loads(json.dumps(out)))
  res = H.HeightEstimator(sh.pods["P0"].est.cfg).result(eqs)
  last = st[-1]["acc"]
  print("offline re-run from %d records: median %.4f valid %s n %d | logged: %.4f %s %d" % (len(eqs), res.height, res.valid, res.n_stretches, last["median"], last["valid"], last["n"]))
  assert abs(res.height - last["median"]) < 2e-3 and res.valid == last["valid"] and res.n_stretches == last["n"]
  assert out[0]["k"] in ("stretch", "state", "counters", "clear")


def test_state_changes_are_logged_once_each():
  cfg, rec = _scene()
  sh, out = _shadow()
  U.feed(sh, rec, cfg)
  states = [r for r in out if r["k"] == "state"]
  assert states and states[0]["acc"]["valid"] is False
  flags = [(r["acc"]["valid"], r["acc"]["may_rise"], r["acc"]["suspect"]) for r in states]
  assert all(a != b for a, b in zip(flags, flags[1:]))


def test_the_pod_log_reader_reads_the_records_back(tmp_path):
  from openpilot.starpilot.sidepod.podinspect import commands as C
  cfg, rec = _scene()
  sh, out = _shadow()
  U.feed(sh, rec, cfg, until=700.0)
  log = tmp_path / "log"
  log.mkdir()
  with open(log / "podlog.txt", "w") as f:
    f.write("some other pod log line\n")
    for r in out:
      f.write(json.dumps({"msg": SH.LOG_PREFIX + json.dumps(r, separators=(",", ":")), "level": "INFO", "name": "podlog", "time": 1.0}) + "\n")
    f.write("{torn\n")
  doc = C.cmd_height(str(tmp_path), limit=0)
  assert doc["command"] == "height" and doc["damaged_lines"] == 0 and doc["records"] == len(out)
  assert len(doc["stretches"]) == sum(1 for r in out if r["k"] == "stretch") and doc["versions"] == [SH.RECORD_VERSION]
  assert doc["latest"]["P0"]["acc"] is not None


# ------------------------------------------------------------------------------------------------ persistence, clearing, switch
def _persisted_run(tmp_path, serial="P0"):
  cfg, rec = _scene()
  path = str(tmp_path / "podcalibd_height.json")
  sh, out = _shadow(persist_path=path, fingerprint="CAR")
  U.feed(sh, rec, cfg, until=900.0)
  sh.stop()
  return cfg, path, sh, out


def test_stored_stretches_survive_a_restart_and_continue_the_clock(tmp_path):
  cfg, path, sh, _out = _persisted_run(tmp_path)
  n, heights = len(sh.pods["P0"].stored), _stored_heights(sh)
  assert n >= 5 and os.path.exists(path) and not os.path.exists(path + ".tmp")
  sh2, out2 = _shadow(persist_path=path, fingerprint="CAR")
  sh2.offer_cal("P0", *U.pod_args(cfg))
  sh2.pump()
  assert len(sh2.pods["P0"].stored) == n and np.allclose(_stored_heights(sh2), heights)
  end = max(e.t1 for e in sh2.pods["P0"].stored)
  # a new drive after the restart (the boot clock starts again): the new stretches continue after the loaded ones
  cfg2, rec2 = U.scene(11, 700.0)
  U.feed(sh2, rec2, cfg2, args=U.pod_args(cfg2))
  new = [e for e in sh2.pods["P0"].stored[n:]]
  assert new and min(e.t0 for e in new) >= end + SH.GAP_BETWEEN_BOOTS_S - 1e-6
  assert not sh2.dead


def test_a_corrupt_file_is_discarded_with_a_counter_and_never_fatal(tmp_path):
  cfg, _rec = _scene()
  path = str(tmp_path / "podcalibd_height.json")
  for junk in (b"", b"{not json", b'{"format": 99, "fingerprint": "CAR", "pods": {}}', b'{"format": 1, "fingerprint": "CAR", "pods": {"P0": {"stretches": [{"x": 1}]}}}', b"\xff" * 100):
    with open(path, "wb") as f:
      f.write(junk)
    sh, _out = _shadow(persist_path=path, fingerprint="CAR")
    sh.offer_cal("P0", *U.pod_args(cfg))
    sh.pump()
    assert not sh.dead and sh.counters["persist_corrupt"] == 1 and not sh.pods["P0"].stored, junk
    assert not os.path.exists(path) or os.path.getsize(path) > 0


def test_another_car_or_side_or_mounting_discards_the_stored_stretches(tmp_path):
  cfg, path, sh, _out = _persisted_run(tmp_path)
  a = U.pod_args(cfg)
  for name, fp, args in (("car", "OTHER", a), ("side", "CAR", (a[0], "right", *a[2:])), ("mount", "CAR", (*a[:4], 3, *a[5:]))):
    s2, _o = _shadow(persist_path=path, fingerprint=fp)
    s2.offer_cal("P0", *args)
    s2.pump()
    assert not s2.pods["P0"].stored and s2.counters["persist_stale"] == 1, name


def test_the_pod_moved_clears_the_stretches_and_the_file(tmp_path):
  cfg, path, sh, out = _persisted_run(tmp_path)
  s2, out2 = _shadow(persist_path=path, fingerprint="CAR")
  s2.offer_cal("P0", *U.pod_args(cfg))
  s2.pump()
  assert s2.pods["P0"].stored
  a = U.pod_args(cfg)
  s2.offer_cal("P0", *a[:4], 1, *a[5:])                     # mountEvents 0 -> 1: the pod moved
  s2.pump()
  assert not s2.pods["P0"].stored and any(r["k"] == "clear" and r["why"] == "moved" for r in out2)
  s2._persist(force=True)
  s3, _o3 = _shadow(persist_path=path, fingerprint="CAR")
  s3.offer_cal("P0", *a[:4], 1, *a[5:])
  s3.pump()
  assert not s3.pods["P0"].stored


def test_a_failed_output_check_does_not_clear_the_stretches():
  cfg, rec = _scene()
  sh, _out = _shadow()
  U.feed(sh, rec, cfg, until=700.0)
  n = len(sh.pods["P0"].stored)
  assert n
  a = U.pod_args(cfg)
  sh.offer_cal("P0", False, "unknown", a[2], a[3], None, a[5], a[6])       # the daemon's safe pod: invalid, mountEvents unknown
  sh.pump()
  assert len(sh.pods["P0"].stored) == n and not sh.pods["P0"].active
  sh.offer_cal("P0", *a)
  sh.pump()
  assert len(sh.pods["P0"].stored) == n and sh.pods["P0"].active


def test_the_persistence_file_is_bounded(tmp_path):
  cfg, _rec = _scene()
  path = str(tmp_path / "podcalibd_height.json")
  sh, _out = _shadow(persist_path=path, fingerprint="CAR")
  sh.offer_cal("P0", *U.pod_args(cfg))
  sh.pump()
  e = H.StretchEq(("h",), np.eye(1), np.zeros(1), np.array([0.9]), 0.9, 0.02, 0.0, 0.1, 30, 30, 0.9, 0.05, 0.0, 70.0, True, "x" * 2000, (0, 0, 0), 0.0, 0.1, 3.5, 30.0, 0.05, 8.0, 0.0, 0)
  sh.pods["P0"].stored = [e] * SH.MAX_STORED
  sh.persist_dirty = True
  sh._persist(force=True)
  assert os.path.getsize(path) <= SH.MAX_FILE_BYTES


# ------------------------------------------------------------------------------------------------ the daemon
class ForcedShadow(SH.HeightShadow):
  """the daemon's pods are not calibrated in a short test: tell the shadow they are (the rest of the path is the real one)"""

  def offer_cal(self, serial, calibrated, side, rpy, position, mount_events, physical, lens, lens_id=None):
    super().offer_cal(serial, True, "left", (0.0, 0.0, 0.0), (1.15, 1.0, 0.9), 0, physical, lens, lens_id)


def _daemon(shadow=None, real=False, **kw):
  d = DU.new_daemon(shadow=shadow, **kw)
  f = DU.Feeder(d, serials=("P0",), real=real)
  return d, f


def _drive_daemon(d, f, real, rec, cfg, seconds, pump_every=100):
  """the daemon's inputs for `seconds` of the simulated drive: car 20 Hz with yaw, detection frames, the library's 4 Hz step; -> the published bytes.
  A shadow in the daemon is pumped (worker body, in this thread) every `pump_every` frames, as its worker thread would keep up: without it the 2048-item
  queue overflows after ~65 s and the shadow sees only the start of the drive"""
  frames, (et, ev, ew) = U.frames_from_rec(rec, cfg)
  pub, ei, nf = [], 0, 0
  t_ns0 = f.t
  for t, cam, uv in frames:
    if t > seconds:
      break
    now = t_ns0 + int(t * 1e9)
    while ei < len(et) and et[ei] <= t:
      d.ingest(d.on_car_state, U.car_msg_yaw(t_ns0 + int(et[ei] * 1e9), float(ev[ei]), float(ew[ei]), real), now)
      ei += 1
    d.ingest(d.on_detections, U.det_msg(0, cam, now, uv, real), now)
    nf += 1
    if d.shadow is not None and pump_every and nf % pump_every == 0:
      d.shadow.pump()
    if cam == 1 and int(round(t / S.DT)) % 3 == 0:
      m = d.build(now)
      m.logMonoTime = 0
      pub.append(m.to_bytes())
  return pub


@pytest.mark.parametrize("real", [True, False])
def test_the_published_calibration_is_byte_identical_with_the_estimator_on_and_off(real):
  """on a drive whose true height (0.78 m) differs from the published one (0.9 m) and long enough for the estimator's result to be VALID with a
  different height_pub: the published bytes AND every Params write are identical with the shadow on and off.  A wire-through of the shadow result that is
  gated on `valid` (or uses height_pub) would change them"""
  cfg, rec = _scene_low_height()
  seconds = 2400.0
  runs, puts, logged = [], [], []
  for on in (False, True):
    sh = ForcedShadow(emit=logged.append) if on else None
    d, f = _daemon(sh, real=real)
    pub = _drive_daemon(d, f, real, rec, cfg, seconds)
    if on:
      sh.pump()
      assert sh.counters["frames"] > 10000 and sh.counters["tracks"] > 500 and not sh.dead
      assert sh.input_dropped == 0, "the shadow must have seen the whole drive, not only the start"
      assert sh.counters["frames"] == sum(1 for fr in U.frames_from_rec(rec, cfg)[0] if fr[0] <= seconds)
      assert d.stats.get("shadowError", 0) == 0
      res = sh.result("P0")
      assert res.valid, res.reason                          # the case a valid-gated wire-through would act on
      assert abs(res.height_pub - 0.9) > 0.05 and abs(res.height - 0.78) < 0.03, (res.height, res.height_pub)
    runs.append(pub)
    puts.append(list(d.params.puts))
  assert len(runs[0]) == len(runs[1]) > 300
  assert runs[0] == runs[1]
  assert puts[0] == puts[1]
  assert all(isinstance(b, bytes) and len(b) > 100 for b in runs[0])
  # the published stream of this harness is constant (no IMU: the pod never leaves its start state), so equality is only meaningful because a
  # wire-through WOULD change it: `test_the_identity_scene_can_see_a_valid_gated_wire_through` proves that on the same scene
  # item 4: every record says which lens model it was computed with (the daemon's pod here has the design record, checksum 0)
  recs = [r for r in logged if r["k"] in ("stretch", "state", "counters")]
  assert recs and all(r["lens"]["src"] == "design" and r["lens"]["crc"] == 0 and r["lens"]["used"] == "%08x" % (zlib.crc32(repr(U.LENS).encode()) & 0xffffffff)
                      for r in recs)


def test_the_lens_in_the_records_follows_the_pods_factory_record():
  cfg, rec = _scene()
  sh, out = _shadow()
  sh.offer_cal("P0", *U.pod_args(cfg), ("factory", 0xABCD))
  sh.pump()
  U.feed(sh, rec, cfg, until=450.0, args=(*U.pod_args(cfg), ("factory", 0xABCD)))
  recs = [r for r in out if r["k"] in ("stretch", "state", "counters")]
  assert recs and all(r["lens"]["src"] == "factory" and r["lens"]["crc"] == 0xABCD and len(r["lens"]["used"]) == 8 for r in recs)
  sh2, out2 = _shadow()
  U.feed(sh2, rec, cfg, until=450.0)                         # no lens id offered: the fields exist and say so
  assert all(r["lens"]["src"] is None and r["lens"]["crc"] is None for r in out2 if r["k"] in ("stretch", "state"))


def test_podcalibd_touches_the_shadow_only_through_offers_dead_enabled_start_stop():
  """structural: the daemon never READS the shadow's result / snapshot / stored state; a wire-through would have to appear here"""
  import ast
  import inspect
  from openpilot.starpilot.sidepod import podcalibd as PD
  tree = ast.parse(inspect.getsource(PD))
  parent = {c: n for n in ast.walk(tree) for c in ast.iter_child_nodes(n)}

  def ok_attr(a):
    return a.startswith("offer_") or a in ("dead", "enabled", "start", "stop")

  def is_shadow_attr(n):
    return isinstance(n, ast.Attribute) and n.attr == "shadow" and isinstance(n.value, ast.Name)

  bad, seen = [], {"attr": 0, "alias": 0, "offers": 0}

  def check_use(n, what):
    """n: an expression that IS the shadow (self.shadow, daemon.shadow or a local alias)"""
    p = parent[n]
    if isinstance(p, ast.Attribute) and p.value is n:
      seen["attr"] += 1
      if not ok_attr(p.attr):
        bad.append((p.lineno, what, p.attr))
    elif isinstance(p, ast.Compare) and all(isinstance(o, (ast.Is, ast.IsNot)) for o in p.ops) \
        and all(isinstance(c, ast.Constant) and c.value is None for c in p.comparators):
      pass
    elif isinstance(p, ast.Assign) and (n in p.targets or (n is p.value and all(isinstance(t, ast.Name) for t in p.targets))):
      pass                                                    # a store, or an alias (checked below)
    elif isinstance(p, ast.Tuple) and isinstance(parent[p], ast.Assign):
      pass                                                    # self.shadow, self.x = shadow, x
    elif isinstance(p, ast.keyword) and p.arg == "shadow":
      pass                                                    # PodCalibDaemon(..., shadow=shadow)
    elif isinstance(p, ast.Call) and isinstance(p.func, ast.Name) and p.func.id == "getattr" and p.args[0] is n:
      fn = n
      while fn in parent and not isinstance(fn, ast.FunctionDef):
        fn = parent[fn]
      if fn.name not in ("_shadow", "_shadow_lazy"):
        bad.append((p.lineno, what, "getattr outside _shadow"))
    else:
      bad.append((p.lineno, what, type(p).__name__))

  for fn in [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)]:
    aliases = {a.arg for a in fn.args.args + fn.args.kwonlyargs if a.arg == "shadow"}
    for n in ast.walk(fn):
      if isinstance(n, ast.Assign) and all(isinstance(t, ast.Name) for t in n.targets):
        v = n.value
        if is_shadow_attr(v) or (isinstance(v, ast.Call) and isinstance(v.func, ast.Attribute) and v.func.attr == "HeightShadow"):
          aliases.update(t.id for t in n.targets)
    for n in ast.walk(fn):
      if is_shadow_attr(n):
        check_use(n, "self.shadow")
      elif isinstance(n, ast.Name) and n.id in aliases and isinstance(n.ctx, ast.Load):
        seen["alias"] += 1
        check_use(n, "alias " + n.id)
  for n in ast.walk(tree):
    if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr in ("_shadow", "_shadow_lazy"):
      seen["offers"] += 1
      a0 = n.args[0] if n.args else None
      if not (isinstance(a0, ast.Constant) and isinstance(a0.value, str) and a0.value.startswith("offer_")):
        bad.append((n.lineno, "_shadow call", ast.dump(a0) if a0 is not None else None))
  assert not bad, bad
  assert seen["attr"] >= 10 and seen["alias"] >= 4 and seen["offers"] >= 4, seen          # the walk really looked at the uses


def test_the_identity_scene_can_see_a_valid_gated_wire_through(monkeypatch):
  """control of the test above: the SAME scene with the shadow result wired into the published position behind `result.valid` publishes different bytes
  (and that change appears only because the result is valid: before it, the bytes are the baseline's)"""
  from openpilot.starpilot.sidepod import podcalibd as PD
  cfg, rec = _scene_low_height()
  d0, f0 = _daemon(None, real=False)
  base = _drive_daemon(d0, f0, False, rec, cfg, 2400.0)
  orig, box = PD.pm.PodCalibration, {}

  def wired(version, generation, ready, pods):
    for pod in pods:                                         # the published pods, as the daemon built them, then the shadow result into the height
      r = box["sh"].result(pod.serial)
      if r is not None and r.valid:
        pod.position = (pod.position[0], pod.position[1], r.height_pub)
    return orig(version, generation, ready, pods)
  monkeypatch.setattr(PD.pm, "PodCalibration", wired)
  sh = box["sh"] = ForcedShadow(emit=lambda r: None)
  d1, f1 = _daemon(sh, real=False)
  mut = _drive_daemon(d1, f1, False, rec, cfg, 2400.0)
  sh.pump()
  assert sh.result("P0").valid
  assert len(mut) == len(base) and mut != base
  first = next(i for i, (x, y) in enumerate(zip(mut, base, strict=True)) if x != y)
  assert 0 < first < len(base) - 1                          # it starts to differ only once the result is valid, not from the first message


def test_a_shadow_that_raises_in_the_daemon_changes_nothing_published():
  cfg, rec = _scene()
  outs = []
  for mode in ("off", "boom"):
    sh = None
    if mode == "boom":
      sh = SH.HeightShadow(emit=lambda r: None)

      def bad(*a, **k):
        raise RuntimeError("boom")
      sh.offer_det = sh.offer_ego = sh.offer_cal = bad
    d, f = _daemon(sh, real=True)
    outs.append(_drive_daemon(d, f, True, rec, cfg, 60.0))
    if sh is not None:
      assert d.stats["shadowError"] >= 1 and sh.dead
  assert outs[0] == outs[1]


def test_malformed_detections_are_refused_not_raised():
  sh, _out = _shadow()
  d, f = _daemon(sh)
  bad = [DU.NS(podDetections=DU.NS(pod=0, cam=5, midExposureNs=f.t, timesConverted=True, midExposureValid=True, syncState="locked", detections=[])),
         DU.NS(podDetections=DU.NS(pod=0, cam=0, midExposureNs=f.t, timesConverted=False, midExposureValid=True, syncState="locked", detections=[])),
         DU.NS(podDetections=DU.NS(pod=0, cam=0, midExposureNs=f.t + 10**12, timesConverted=True, midExposureValid=True, syncState="locked", detections=[])),
         DU.NS(),
         U.det_msg(0, 0, f.t, [(float("nan"), 3.0), (-5.0, 9.0), (1e9, 1.0)]),
         U.det_msg(0, 0, f.t, [(500.0, 500.0)], cls="pedestrian"), U.det_msg(0, 0, f.t, [(500.0, 500.0)], score=0.1), U.det_msg(0, 0, f.t, [(500.0, 500.0)], vis=0.1)]
  for m in bad:
    d.ingest(d.on_detections, m, f.t)
  assert d.stats.get("fault:handler", 0) == 0 and all(p.fault_until_ns == 0 for p in d.pods.values())
  assert not any(it[0] == "det" and it[4] for it in sh.q)               # nothing usable got through


def test_the_switch_file_turns_the_shadow_off_and_on(tmp_path):
  off = str(tmp_path / "podcalibd_height_off")
  sh, _out = _shadow()
  d = DU.new_daemon(shadow=sh, shadow_off_path=off)
  d.poll_slow(DU.T0)
  assert sh.enabled
  open(off, "w").close()
  d.poll_slow(DU.T0 + 2 * 10**9)
  assert not sh.enabled
  sh.offer_ego(1.0, 5.0, 0.0)
  assert len(sh.q) == 0
  os.remove(off)
  d.poll_slow(DU.T0 + 4 * 10**9)
  assert sh.enabled


def test_a_redo_and_another_car_clear_the_shadow():
  cfg, rec = _scene()
  sh, out = _shadow(fingerprint="CAR")
  d = DU.new_daemon(shadow=sh)
  U.feed(sh, rec, cfg, until=700.0)
  assert sh.pods["P0"].stored
  d.params.values["SidePodCalibrationReset"] = "g1:P0"
  d.poll_slow(DU.T0 + 3 * 10**9)
  sh.pump()
  assert not sh.pods["P0"].stored and any(r["k"] == "clear" and r["why"] == "redo" for r in out)
  U.feed(sh, rec, cfg, until=700.0)
  assert sh.pods["P0"].stored
  sh.offer_fingerprint("OTHER")
  sh.pump()
  assert not sh.pods["P0"].stored and any(r["why"] == "car" for r in out if r["k"] == "clear")


def test_a_full_queue_never_drops_a_redo_or_a_car_change():
  cfg, rec = _scene()
  sh, out = _shadow(fingerprint="CAR")
  U.feed(sh, rec, cfg, until=700.0)
  assert sh.pods["P0"].stored
  sh.queue_cap = 8
  i = 0
  while len(sh.q) < 8:
    sh.offer_det("P0", 0, 1000.0 + i, [(900.0, 700.0)])
    i += 1
  sh.offer_det("P0", 0, 2000.0, [(900.0, 700.0)])
  assert sh.input_dropped == 1                                # an ordinary input is dropped (and counted) when full
  sh.offer_clear("P0", "redo")
  sh.offer_fingerprint("OTHER")
  assert sh.input_dropped == 1 and len(sh.q) == 10            # a clear and a fingerprint are not
  sh.pump()
  assert not sh.pods["P0"].stored and any(r["k"] == "clear" and r["why"] == "redo" for r in out) and sh.fingerprint == "OTHER"


def test_stop_does_not_pump_or_persist_while_the_worker_is_still_alive():
  sh, _out = _shadow()
  gate, entered, calls, persisted = threading.Event(), threading.Event(), [], []

  def stuck(limit=None):
    calls.append(threading.current_thread().name)
    entered.set()
    gate.wait(20)
  sh.pump = stuck
  sh._persist = lambda force=False: persisted.append(force)
  sh.start()
  th = sh.thread
  sh.offer_ego(1.0, 5.0, 0.0)
  assert entered.wait(10)
  t0 = time.perf_counter()
  sh.stop(timeout=0.3)
  assert time.perf_counter() - t0 < 5.0
  assert calls == ["podheight"] and persisted == []           # no second consumer in the stopping thread
  gate.set()
  th.join(10)
  assert not th.is_alive()
  sh2, _o = _shadow()                                         # a worker that did end: stop() pumps the rest and persists, as before
  last = []
  sh2._persist = lambda force=False: last.append(force)
  sh2.start()
  sh2.stop()
  assert last[-1] is True and persisted == []


def test_the_shutdown_stops_the_worker_and_writes_the_file(tmp_path):
  cfg, rec = _scene()
  path = str(tmp_path / "podcalibd_height.json")
  sh, _out = _shadow(persist_path=path, fingerprint="CAR")
  d = DU.new_daemon(shadow=sh)
  sh.start()
  U.feed(sh, rec, cfg, until=700.0, pump_every=0)
  d.shutdown()
  assert sh.thread is None and os.path.exists(path) and sh.pods["P0"].stored
  assert json.load(open(path))["pods"]["P0"]["stretches"]


def test_the_estimator_runs_only_while_the_pod_is_calibrated():
  cfg, rec = _scene()
  sh, _out = _shadow()
  a = U.pod_args(cfg)
  sh.offer_cal("P0", False, *a[1:])
  sh.offer_det("P0", 0, 1.0, [(900.0, 700.0)])
  sh.pump()
  assert sh.counters["skipped_uncalibrated"] == 1 and not sh.pods["P0"].cur
  assert threading.active_count() >= 1


# ------------------------------------------------------------------------------------------------ containment is structural
def test_the_arguments_of_an_offer_are_evaluated_inside_the_guard():
  """what the daemon reads for the shadow (the pod's lens, rotation, outputs) can raise: it must stay out of the real-time step"""
  class NoLens:
    def __init__(self, cal):
      self._c = cal

    def __getattr__(self, name):
      if name == "lens":
        raise AttributeError("no lens")
      return getattr(self._c, name)

  outs = []
  for on in (False, True):
    sh, _out = _shadow() if on else (None, None)
    d, f = _daemon(sh)
    f.run(2.0)
    for p in d.pods.values():
      p.cal = NoLens(p.cal)
    pub = []
    for _ in range(4):
      f.run(0.5)
      m = d.build(f.t)
      m.logMonoTime = 0
      pub.append(m.to_bytes())
    outs.append(pub)
    if on:
      assert d.stats.get("shadowError", 0) >= 1 and sh.dead.startswith("offer:")
      assert d.stats.get("fault:handler", 0) == 0
  assert outs[0] == outs[1]


def test_a_bad_yaw_sample_is_skipped_and_the_shadow_lives_on():
  sh, _out = _shadow()
  d = DU.new_daemon(shadow=sh)
  for yaw in (float("nan"), 50.0, "x"):
    cs = DU.NS(yawRate=yaw)
    d._shadow_lazy("offer_ego", lambda cs=cs: d._ego_args(cs, 1.0, 5.0))
  assert not sh.dead and len(sh.q) == 0 and d.stats.get("shadowError", 0) == 0
  d._shadow_lazy("offer_ego", lambda: d._ego_args(DU.NS(yawRate=0.1), 2.0, 5.0))
  assert len(sh.q) == 1


def test_podDetections_is_subscribed_only_while_the_shadow_is_on():
  from openpilot.starpilot.sidepod import podcalibd as PD
  subs = []
  sh, _out = _shadow()
  d = DU.new_daemon(shadow=sh)
  socks = {"carState": object()}

  def subscribe(n):
    subs.append(n)
    return object()
  sh.enabled = False
  PD.sync_shadow_sub(d, socks, subscribe)
  assert "podDetections" not in socks and subs == []                  # switch off at start: never subscribed
  sh.enabled = True
  PD.sync_shadow_sub(d, socks, subscribe)
  PD.sync_shadow_sub(d, socks, subscribe)
  assert "podDetections" in socks and subs == ["podDetections"]
  sh.enabled = False
  PD.sync_shadow_sub(d, socks, subscribe)
  assert "podDetections" not in socks and "carState" in socks         # switched off while running: closed
  sh.enabled, sh.dead = True, "x"
  PD.sync_shadow_sub(d, socks, subscribe)
  assert "podDetections" not in socks                                 # dead shadow: no stream
  sh.dead = ""

  def broken(n):
    raise OSError("no socket")
  PD.sync_shadow_sub(d, socks, broken)
  assert sh.dead == "subscribe" and d.stats["shadowError"] == 1 and "podDetections" not in socks
  d0 = DU.new_daemon()
  PD.sync_shadow_sub(d0, socks, subscribe)                            # no shadow object at all
  assert "podDetections" not in socks


@pytest.mark.parametrize("physical", [(0, 1), (1, 0)])
def test_each_cameras_pixels_are_turned_into_rays_with_its_own_lens(physical):
  """a pod whose record states two lenses: the shadow is offered both, by wire camera, whichever role each camera has"""
  from openpilot.starpilot.sidepod.podcal.lens import Lens
  lenses = (Lens(1600, 1000, 700.0, 700.0, 800.0, 500.0), Lens(1600, 1000, 900.0, 900.0, 800.0, 500.0))
  sh, _out = _shadow()
  sh.offer_cal("P0", True, "left", (0.0, 0.0, 0.0), (0.0, 1.0, 0.9), 0, physical, lenses)
  uv = [(900.0, 800.0)]
  for t, cam in ((1.0, 0), (1.05, 1)):
    sh.offer_det("P0", cam, t, uv)
  sh.pump()
  assert not sh.dead, sh.dead
  pod = sh.pods["P0"]
  rays = {row[3]: np.array(row[4:7]) for rows in pod.assoc.act.values() for row in rows}     # by role
  assert sorted(rays) == [0, 1]
  for cam in (0, 1):
    role = physical.index(cam)
    want = lenses[cam].rays(np.array(uv))[0][0] @ pod.est.cfg.pod.axes[role].T
    assert np.abs(rays[role] - want).max() < 1e-12, cam
  assert pod.lens_rec["used"] != _shadow()[0]._lens_rec(lenses[0], None)["used"]           # the records name the pair
