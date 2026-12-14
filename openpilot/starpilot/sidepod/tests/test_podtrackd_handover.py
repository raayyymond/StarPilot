"""podtrackd follows the seamless hand-over design (docs/POD_TRACKER_HANDOVER.md, H4): ONE tracker for the whole drive, its cameras set / refined /
re-seated / removed live from `podCalibration` messages and the calibration files; no drop-and-recreate; link loss = stop feeding (tracks coast,
never `remove_camera`); a side whose calibration is not usable reads unknown, never free.

Real cores (Python and native) behind the daemon, in the cycle mode and in the per-frame mode, with cars rendered through the TRUE mounting
(tests/handover_rig.py); FakeCore where only the daemon's own logic is under test.  `pytest -rP` prints the measured numbers.
"""
# ruff: noqa: C408
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calsnap, podtrackd
from openpilot.starpilot.sidepod.tests import handover_rig as H
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests import test_track_scene as S

try:
  from openpilot.starpilot.sidepod.track import native as N
  NATIVE = hasattr(N.NativePodTracker, "set_camera") and N.NativePodTracker.has_timing()
except Exception:
  N, NATIVE = None, False

MS = U.MS
T0 = U.T0
SEC = 1_000_000_000
COMBOS = [pytest.param(c, pf, id=f"{c}-{'frame' if pf else 'cycle'}", marks=[pytest.mark.skipif(c == "native" and not NATIVE, reason="no native library")])
          for c in ("python", "native") for pf in (False, True)]
STAND_L = S.Car(0.0, 3.2, 0.0, -1.0)       # standing in the left zone
FAR_L = S.Car(0.0, 3.2, 0.0, -7.7)         # 8.0 m from the rear camera of the left pod
STAND_R = S.Car(0.0, -3.2, 0.0, -2.0)      # standing in the right zone
CARS = [STAND_L, FAR_L, STAND_R]


def at(t_s):
  return int(t_s * SEC)


def side_ids(rec, side):
  sgn = 1 if side == "left" else -1
  return sorted(i for i, (_, y) in rec["tracks"].items() if sgn * y > 0)


def steps(recs, ids=None):
  """largest position change of any track between two consecutive publications (m)."""
  worst = 0.0
  for a, b in zip(recs, recs[1:], strict=False):
    for i, (x, y) in b["tracks"].items():
      if i in a["tracks"] and (ids is None or i in ids):
        worst = max(worst, math.hypot(x - a["tracks"][i][0], y - a["tracks"][i][1]))
  return worst


def session(core, pf, cars=CARS, **kw):
  d = H.make_daemon(core, pf, **kw)
  return d, H.Session(d, cars)


# ======================================================================================================== 1: one core, cameras from messages
def test_the_core_is_created_once_with_no_camera_and_never_dropped_and_recreated():
  d = U.new_daemon()
  seen = []
  orig = d.make_core

  def spy(config, calibs, which=None):
    seen.append(list(calibs))
    return orig(config, calibs, which)
  d.make_core = spy
  t = U.feed_stream(d, T0, T0 + 1_000 * MS, dets=lambda c, m: [])
  core = d.core
  assert len(seen) == 1 and seen[0] == [] and sorted(c[1] for c in core.cal_calls) == ["l0", "l1", "r0", "r1"]
  for _ in range(5):                                   # files re-read, a big file edit, pods swapped between the sides: the same core object, never rebuilt
    d.reload_calibrations()
  d.set_preferences(U.prefs(left="RSER", right="LSER"))
  t = U.feed_stream(d, t, t + 500 * MS, dets=lambda c, m: [])
  assert d.core is core and d.gen == 0 and len(seen) == 1
  assert not hasattr(d, "core_cams") and not hasattr(d, "cal_key")


def test_cameras_appear_from_the_stored_calibration_at_start_and_from_podcalibration():
  d = U.new_daemon()
  d.on_pod_calibration(H.cal_message([H.true_pod("left", "LSER", status="calibrating")]), T0)
  assert d.snap.side["left"] == "uncalibrated" and not d.snap.cams["l0"].usable      # not trusted yet: not fed
  t = U.feed_stream(d, T0, T0 + 600 * MS, dets=lambda c, m: [], on_tick=lambda t: d.on_pod_calibration(H.cal_message([H.true_pod("left", "LSER", status="calibrating")]), t))
  assert sorted(d.applied) == ["r0", "r1"]               # the right pod has only the stored (file) calibration: usable from the start
  d.on_pod_calibration(H.cal_message([H.true_pod("left", "LSER")]), t)
  U.feed_stream(d, t, t + 300 * MS, dets=lambda c, m: [])
  assert sorted(d.applied) == ["l0", "l1", "r0", "r1"] and d.core.cal_calls[-2:] == [("set", "l0", "reseat"), ("set", "l1", "reseat")]


# ======================================================================================================== 2: refine / reseat
@pytest.mark.parametrize("core,pf", COMBOS)
def test_a_one_degree_refinement_keeps_every_id_every_verdict_and_stays_inside_the_design_bound(core, pf):
  d, s = session(core, pf)
  s.pods[0] = H.true_pod("left", "LSER", dw={1: [("yaw", 1.0)]})            # the daemon believes camera l1 is yawed by 1 deg ...
  s.events[at(5.0)] = lambda ss: ss.pods.__setitem__(0, H.true_pod("left", "LSER"))     # ... and at 5 s learns the truth
  obj = []
  s.events[at(1.0)] = lambda ss: obj.append(ss.d.core)
  s.run(T0, 9.0)
  before, after = s.between(3.0, 5.0), s.between(5.0, 9.0)
  ids0 = set(before[-1]["tracks"])
  assert len(ids0) == 3 and all(set(r["tracks"]) == ids0 for r in s.between(1.5, 9.0))      # no track id changes, no new id, none lost
  for r in s.between(1.2, 9.0):                                             # no zone verdict flips, never unknown
    assert r["left"] == ("occupied", "none") and r["right"] == ("occupied", "none"), r["t"]
  assert d.core is obj[0] and d.gen == 0 and d.counters.refine_count == 1 and d.counters.reseat_count == 0 and d.counters.calib_seq == 5
  far = [i for i, (x, y) in before[-1]["tracks"].items() if x < -6.0][0]
  step = steps(s.between(4.9, 6.5), {far})
  r = 8.0
  bound = r * math.radians(1.0) + 0.02                                      # design A2: r theta_yaw + 0.02 m
  print(f"[{core}-{'frame' if pf else 'cycle'}] largest position step of the track at 8 m between publications: {step * 100:.1f} cm (bound {bound * 100:.1f} cm); "
        f"settled shift {np.hypot(*(np.array(after[-1]['tracks'][far]) - before[-1]['tracks'][far])) * 100:.1f} cm")
  assert step <= bound
  m = d.build(s.t)
  h = m.podTracks.health
  assert h.calibrationSeq == 5 and h.refineCount == 1 and h.reseatCount == 0 and h.lastCalibMode == 2 and h.calibRejected == 0 and h.refusedCalibration == 0


@pytest.mark.parametrize("core,pf", COMBOS)
def test_a_reseat_of_one_side_retires_its_tracks_and_leaves_the_other_side_untouched(core, pf):
  def build(event):
    d, s = session(core, pf)
    if event:
      def knock(ss):                      # the left pod was knocked: 5 deg, a mount event, recalibrating, then calibrated again at the new seat
        ss.pods[0] = H.true_pod("left", "LSER", status="recalibrating", mount_events=1)
        ss.events[at(6.0)] = lambda s2: (s2.true.update({n: S.moved(S.make_calib(n), "pitch", 5.0) for n in ("L0", "L1")}),
                                         s2.pods.__setitem__(0, H.true_pod("left", "LSER", mount_events=1, dw={0: [("pitch", 5.0)], 1: [("pitch", 5.0)]})))
      s.events[at(5.0)] = knock
    s.run(T0, 10.0)
    return d, s
  d0, ref = build(False)
  d1, run = build(True)
  assert d1.counters.reseat_count == 2 and d1.counters.refine_count == 0
  old_ids = set(ref.between(4.0, 4.9)[-1]["tracks"])
  # the OTHER (right) side: discrete outputs identical to the run without the event, every publication
  right = [(side_ids(a, "right"), a["right"]) for a in ref.rec]
  assert right == [(side_ids(b, "right"), b["right"]) for b in run.rec]
  dpos = max(abs(np.array(a["tracks"][i]) - b["tracks"][i]).max() for a, b in zip(ref.rec, run.rec, strict=True) for i in side_ids(a, "right"))
  print(f"[{core}-{'frame' if pf else 'cycle'}] right-side position difference through the left re-seat: {dpos * 1000:.2f} mm")
  assert dpos < 0.005
  # the left side: unknown from the knock until the pod is trusted again + warm-up, never free / occupied in between; retired ids never come back
  left_old = {i for i in old_ids if i in side_ids(ref.between(4.0, 4.9)[-1], "left")}
  gap = run.between(5.4, 6.0)          # podcalibd announces the knock with its next message (4 Hz): until then nobody can know
  assert gap and all(r["left"] == ("unknown", "uncalibrated") for r in gap)
  assert all(r["left"][0] == "unknown" for r in run.between(5.4, 6.4))
  unk_end = min(r["t"] for r in run.between(6.0, 10.0) if r["left"][0] != "unknown")
  print(f"[{core}-{'frame' if pf else 'cycle'}] the re-seated side read unknown for {(unk_end - (T0 + at(5.0))) * 1e-9:.2f} s from the knock (trusted again at 6.0 s)")
  assert all(not (set(r["tracks"]) & left_old) for r in run.between(6.3, 10.0))       # retired when the camera is re-seated (6.0 s), not before: until then it coasts
  new = [i for r in run.between(7.0, 10.0) for i in side_ids(r, "left")]
  assert new and min(new) > max(left_old)
  assert run.between(9.0, 10.0)[-1]["left"] == ("occupied", "none")


@pytest.mark.parametrize("core,pf", [c for c in COMBOS if c.id.startswith("python") or NATIVE][:2])
def test_the_two_pods_swapped_between_the_sides_while_running(core, pf):
  d, s = session(core, pf)
  frame_ids = {}

  def swap(ss):
    ss.pods[:] = [H.true_pod("right", "LSER", mount_events=1), H.true_pod("left", "RSER", mount_events=1)]
  s.run(T0, 5.0, frame_ids=frame_ids)
  old_ids = set(s.rec[-1]["tracks"])
  swap(s)
  s.run(s.t, 6.0, frame_ids=frame_ids, link_pods=[dict(serial="RSER"), dict(serial="LSER")])
  after = [r for r in s.rec if r["t"] > s.t - 5 * SEC]
  assert d.counters.reseat_count == 4 and d.counters.calib_rejected == 0 and d.gen == 0
  assert all(not (set(r["tracks"]) & old_ids) for r in s.rec if r["t"] > T0 + at(5.0) + 300 * MS)       # no track of a pod before the swap survives it
  assert after[-1]["left"] == ("occupied", "none") and after[-1]["right"] == ("occupied", "none")
  assert min(side_ids(after[-1], "left") + side_ids(after[-1], "right")) > max(old_ids)


# ======================================================================================================== 3: link loss
def gap_of(t_from, t_to, cams=(("left", 0), ("left", 1))):
  return lambda c, fid, mid: not (c in cams and T0 + at(t_from) <= mid < T0 + at(t_to))


@pytest.mark.parametrize("outage", [0.5, 3.0, 30.0])
@pytest.mark.parametrize("core,pf", [COMBOS[0], COMBOS[1]])
def test_a_link_drop_stops_the_feeding_and_never_resets(core, pf, outage):
  d, s = session(core, pf, cars=[STAND_L, STAND_R])
  t_end = 6.0 + outage + 3.0
  s.run(T0, t_end, keep=gap_of(6.0, 6.0 + outage))
  car = [i for i in side_ids(s.between(5.0, 5.9)[-1], "left")]
  assert d.core is not None and d.gen == 0 and d.counters.reseat_count == 0 and d.counters.calib_seq == 4 and sorted(d.applied) == ["l0", "l1", "r0", "r1"]
  during = s.between(6.0 + 0.8, 6.0 + outage)
  assert all(r["left"][0] != "free" for r in s.between(5.9, t_end))         # never free from stale data: occupied, or unknown
  if outage >= 1.0:
    assert during and all(r["left"] == ("unknown", "stale") for r in during)
  assert all(r["right"] == ("occupied", "none") for r in s.between(1.5, t_end))     # the other side does not notice
  assert s.rec[-1]["left"] == ("occupied", "none")
  if outage < 1.0:
    assert side_ids(s.rec[-1], "left") == car                              # the same car, the same id: nothing was reset
  back = [r for r in s.between(6.0 + outage, t_end) if r["left"][0] == "occupied"]
  print(f"[{core}-{'frame' if pf else 'cycle'}] outage {outage} s: occupied again {(back[0]['t'] - T0 - at(6.0 + outage)) * 1e-9:.2f} s after the frames returned, same id {side_ids(s.rec[-1], 'left') == car}")


@pytest.mark.parametrize("outage,warm", [(0.5, False), (3.0, False), (30.0, True)])
def test_after_a_link_drop_free_is_withheld_for_the_confirmation_and_the_warmup_only_after_a_long_outage(outage, warm):
  d, s = session("python", False, cars=[])
  t_end = 6.0 + outage + 3.0
  s.run(T0, t_end, keep=gap_of(6.0, 6.0 + outage))
  assert all(r["left"][0] == "free" for r in s.between(2.0, 6.2))
  assert all(r["left"][0] != "free" for r in s.between(6.5, 6.0 + outage))
  ret = T0 + at(6.0 + outage)
  free_at = min(r["t"] for r in s.rec if r["t"] > ret and r["left"][0] == "free")
  delay = (free_at - ret) * 1e-9
  print(f"outage {outage} s: free again {delay:.2f} s after the frames returned")
  # measured 0.52 s (outage up to LINK_HOLD_S: free withheld 0.3 s after the frames returned, no 0.5 s warm-up) and 0.72 s (beyond it: the warm-up runs)
  assert (0.65 <= delay <= 1.2) if warm else (0.25 <= delay <= 0.6)
  assert d.counters.calib_seq == 4 and d.counters.reseat_count == 0     # in no case a core call


def test_link_loss_never_removes_a_camera_even_after_a_long_silence():
  d = U.new_daemon()
  t = U.feed_stream(d, T0, T0 + 1_000 * MS, dets=lambda c, m: [])
  n = len(d.core.cal_calls)
  t = U.feed_stream(d, t, t + 20_000 * MS, dets=lambda c, m: [], keep=lambda c, f, m: c[0] != "left", step_ns=20 * MS)
  assert d.core.cal_calls[n:] == [] and sorted(d.applied) == ["l0", "l1", "r0", "r1"]


# ======================================================================================================== 4: status sequence, zones and the hook input
def zone_msg(d, t):
  m = d.build(t)
  z = m.podTracks.left
  return str(z.state), str(z.reason), bool(z.calibrationMeasured)


def test_status_sequence_calibrating_calibrated_recalibrating_invalid():
  d = U.new_daemon(prefs=U.prefs())
  d.load_calibration = lambda name, serial: U.example_calibration(serial, provenance="measured")
  d.set_preferences(d.prefs)
  cal = [dict(status="calibrating")]
  stage = []

  def tick(t):
    d.on_pod_calibration(H.cal_message([H.true_pod("left", "LSER", **cal[0]), H.true_pod("right", "RSER")]), t)
    if t % (50 * MS) < 5 * MS:
      stage.append((t, zone_msg(d, t)))
  t = T0
  out = {}
  for name, seconds, kw in (("calibrating", 1.5, dict(status="calibrating")), ("calibrated", 2.0, dict(status="calibrated")),
                            ("recalibrating", 1.0, dict(status="recalibrating")), ("invalid", 1.0, dict(status="invalid")),
                            ("calibrated again", 2.0, dict(status="calibrated"))):
    cal[0] = kw
    stage.clear()
    t = U.feed_stream(d, t, t + int(seconds * SEC), dets=lambda c, m: [], on_tick=tick)
    out[name] = [z for _, z in stage]
  assert all(z == ("unknown", "uncalibrated", False) for z in out["calibrating"][3:])
  assert out["calibrated"][-1] == ("free", "none", True)
  assert any(z[0] == "unknown" and z[1] == "warmup" for z in out["calibrated"])           # 0.5 s warm-up after the pod became trusted
  for name in ("recalibrating", "invalid"):             # zones AND the hook input (calibrationMeasured) fall at once and stay down
    assert all(z == ("unknown", "uncalibrated", False) for z in out[name][2:]), (name, out[name][:4])
  assert out["calibrated again"][-1][0] == "free" and out["calibrated again"][-1][2] is True
  assert any(z[1] == "warmup" for z in out["calibrated again"])                         # re-proved + 0.5 s
  assert d.counters.calib_seq == 4 and d.counters.reseat_count == 0 and d.counters.refine_count == 0       # the same seat again: no core call, only the warm-up
  assert d.gen == 0


def test_an_unconfirmed_side_or_the_other_sides_message_or_a_silent_podcalibd_is_unknown_never_free():
  d = U.new_daemon()
  state = {"pod": H.true_pod("left", "LSER")}
  send = [True]

  def tick(t):
    if send[0]:
      d.on_pod_calibration(H.cal_message([state["pod"]]), t)
  t = U.feed_stream(d, T0, T0 + 2_000 * MS, dets=lambda c, m: [], on_tick=tick)
  assert zone_msg(d, t)[0] == "free"
  state["pod"] = H.true_pod("left", "LSER", confirmed=False)
  t = U.feed_stream(d, t, t + 300 * MS, dets=lambda c, m: [], on_tick=tick)
  assert zone_msg(d, t)[:2] == ("unknown", "uncalibrated")
  state["pod"] = H.true_pod("left", "LSER")
  t = U.feed_stream(d, t, t + 1_500 * MS, dets=lambda c, m: [], on_tick=tick)
  assert zone_msg(d, t)[0] == "free"
  send[0] = False                                        # podcalibd goes silent: stale evidence of trust, cameras stay
  n = len(d.core.cal_calls)
  t = U.feed_stream(d, t, t + 2_500 * MS, dets=lambda c, m: [], on_tick=tick)
  assert zone_msg(d, t)[:2] == ("unknown", "stale") and len(d.core.cal_calls) == n
  send[0] = True                                         # back with the same seat: usable at once, no warm-up
  t = U.feed_stream(d, t, t + 400 * MS, dets=lambda c, m: [], on_tick=tick)
  assert zone_msg(d, t)[0] == "free"


# ======================================================================================================== 5: trusted range, coverage, flags
def test_trusted_range_limits_the_zone_free_needs_the_range_occupied_needs_a_track_inside_it():
  pods = {"left": H.true_pod("left", "LSER", trusted=15.0)}
  d = U.new_daemon(core_factory=U.fake_factory(zones={"left": "free", "right": "free"}))

  def tick(t):
    d.on_pod_calibration(H.cal_message([pods["left"]]), t)
  t = U.feed_stream(d, T0, T0 + 2_000 * MS, dets=lambda c, m: [], on_tick=tick)
  assert zone_msg(d, t)[0] == "free"
  reach = max(sp.reach_m for sp in d.snap.cams.values() if sp.side == "left")
  assert 3.0 < reach < 12.0
  pods["left"] = H.true_pod("left", "LSER", trusted=reach - 1.0)             # the range no longer reaches the far end of the zone: never `free`
  t = U.feed_stream(d, t, t + 300 * MS, dets=lambda c, m: [], on_tick=tick)
  assert zone_msg(d, t)[:2] == ("unknown", "uncalibrated") and d.build(t).podTracks.health.refineCount == 0       # a range alone is no core call
  pods["left"] = H.true_pod("left", "LSER", trusted=reach + 0.5)
  t = U.feed_stream(d, t, t + 300 * MS, dets=lambda c, m: [], on_tick=tick)
  assert zone_msg(d, t)[0] == "free"


@pytest.mark.parametrize("core", ["python", pytest.param("native", marks=pytest.mark.skipif(not NATIVE, reason="no native library"))])
def test_occupied_by_a_track_beyond_the_trusted_range_is_unknown_and_the_track_is_flagged(core):
  d, s = session(core, False, cars=[STAND_L, FAR_L])
  s.pods[0] = H.true_pod("left", "LSER", trusted=3.0)                       # the car in the zone is 3.75 m from the rear camera
  s.run(T0, 4.0)
  last = s.rec[-1]
  assert last["left"] == ("unknown", "uncalibrated")
  assert all(f & 16 for f in last["flags"].values() if True) or any(f & 16 for f in last["flags"].values())
  s.pods[0] = H.true_pod("left", "LSER", trusted=15.0)
  s.run(s.t, 2.0)
  assert s.rec[-1]["left"] == ("occupied", "none") and not any(f & 16 for f in s.rec[-1]["flags"].values())


def test_fields_that_do_not_cover_the_zone_make_that_side_unknown():
  d = U.new_daemon()
  up = H.true_pod("left", "LSER")
  for cam, nm in enumerate(H.SCENE["left"]):
    up["cams"][cam] = (S.moved(S.make_calib(nm), "pitch", -50.0).T_cam_to_vehicle[:, :3].copy(), 15.0)      # both cameras look at the sky
  t = U.feed_stream(d, T0, T0 + 1_500 * MS, dets=lambda c, m: [], on_tick=lambda t: d.on_pod_calibration(H.cal_message([up]), t))
  m = d.build(t)
  assert d.snap.cov_fail == {"left"} and zone_msg(d, t)[:2] == ("unknown", "uncalibrated") and m.podTracks.health.coverageFailMask == 1
  assert m.podTracks.right.state == "free"
  ok = U.new_daemon()
  U.feed_stream(ok, T0, T0 + 300 * MS, dets=lambda c, m: [])
  assert ok.snap.cov_fail == frozenset()


# ======================================================================================================== 6: a late frame across a calibration change
@pytest.mark.parametrize("core", ["python", pytest.param("native", marks=pytest.mark.skipif(not NATIVE, reason="no native library"))])
def test_a_late_frame_across_a_calibration_change_is_refused_and_counted_not_replayed(core):
  def run(change):
    d = H.make_daemon(core, True)
    s = H.Session(d, CARS)
    s.run(T0, 3.0)
    now = s.t
    d.on_detections(U.det_msg("left", 0, 90_001, now - 8 * MS, []), now)            # in order
    d.process_one()
    if change:                                                                          # a refinement arrives and is applied between two frames
      s.pods[0] = H.true_pod("left", "LSER", dw={1: [("yaw", 0.5)]})
      d.on_pod_calibration(H.cal_message(s.pods), now)
      d.process_one()
    runs = d.core.replay.get("runs", 0)
    d.on_detections(U.det_msg("left", 1, 90_002, now - 30 * MS, []), now)           # older than the newest frame: out of sequence
    while d.process_one():
      pass
    return d, d.core.replay.get("runs", 0) - runs
  d0, replays0 = run(False)
  d1, replays1 = run(True)
  assert replays0 == 1 and d0.counters.refused_calibration == 0              # without the change the late frame is replayed exactly (the existing behaviour)
  assert replays1 == 0 and d1.counters.refused_calibration == 1 and d1.counters.refine_count == 1     # across it: refused, counted, never replayed


# ======================================================================================================== 7: hostile messages
def test_a_hostile_or_malformed_calibration_message_changes_no_camera_and_does_not_kill_the_daemon():
  d = U.new_daemon()
  t = U.feed_stream(d, T0, T0 + 1_500 * MS, dets=lambda c, m: [], on_tick=lambda t: d.on_pod_calibration(H.cal_message([H.true_pod("left", "LSER")]), t))
  snap, applied, calls = d.snap, dict(d.applied), list(d.core.cal_calls)
  good = H.true_pod("left", "LSER")
  nan_r = H.true_pod("left", "LSER")
  nan_r["cams"][0] = (np.full((3, 3), np.nan), 10.0)
  skew = H.true_pod("left", "LSER")
  skew["cams"][1] = (np.diag([2.0, 1.0, 1.0]), 10.0)
  far = H.true_pod("left", "LSER")
  far["position"] = (1e9, 0.0, 0.0)
  nan_range = H.true_pod("left", "LSER")
  nan_range["cams"][0] = (good["cams"][0][0], float("nan"))
  neg_range = H.true_pod("left", "LSER")
  neg_range["cams"][0] = (good["cams"][0][0], -3.0)
  empty = dict(good, serial="")
  hostile = [nan_r, skew, far, nan_range, neg_range, empty, dict(good, serial="L" * 200)]
  before = d.counters.calib_rejected
  for p in hostile:
    d.dispatch("podCalibration", H.cal_message([p]), t)
  d.dispatch("podCalibration", H.cal_message([good] * 20), t)                      # more pods than the protocol has
  d.dispatch("podCalibration", H.cal_message([]), t)
  assert d.counters.calib_rejected - before == len(hostile) and d.ingest_error_ns is None
  assert d.snap is snap and dict(d.applied) == applied and d.core.cal_calls == calls          # the cameras did not change
  t = U.feed_stream(d, t, t + 500 * MS, dets=lambda c, m: [], on_tick=lambda t: d.on_pod_calibration(H.cal_message([good]), t))
  assert zone_msg(d, t)[0] == "free" and d.core.cal_calls == calls and not d.worker_dead()
  m = d.build(t)
  assert m.valid and m.podTracks.health.calibRejected == d.counters.calib_rejected


def test_the_classification_thresholds_are_the_designs():
  d = U.new_daemon()
  base = d.snap.cams["l0"]

  def spec(dw=None, dx=0.0, events=None):
    pod = H.true_pod("left", "LSER", mount_events=0 if events is None else events, dw={0: dw} if dw else None)
    pod["position"] = (pod["position"][0] + dx, pod["position"][1], pod["position"][2])
    s = calsnap.build(None, {"left": ("LSER", d.cals["left"][1])}, {"LSER": calsnap.PodRec("LSER", "calibrated", "left", True, pod["mount_events"], pod["position"],
                                                                                              {k: (tuple(v[0].ravel()), v[1], 0) for k, v in pod["cams"].items()}, 0)},
                      d.config.zone, 0)
    return s.cams["l0"]
  ref = spec()
  assert calsnap.classify(None, ref) == ("add", False)
  assert calsnap.classify(ref, spec([("yaw", 0.9)])) == ("refine", False)
  assert calsnap.classify(ref, spec([("pitch", 0.9)], dx=0.04)) == ("refine", False)
  assert calsnap.classify(ref, spec([("yaw", 1.1)])) == ("reseat", True)               # above 1.0 deg without a mount event: counted as unannounced
  assert calsnap.classify(ref, spec(dx=0.06)) == ("reseat", True)                      # above 5 cm
  assert calsnap.classify(ref, spec(events=1)) == ("reseat", False)                    # a mount event: announced
  assert base is not None
