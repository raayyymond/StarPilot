"""The knock watches of the calibration (design "Problem 1": a knock noticed late, or never).  Simulated drives and made-up bins only.

The watches may only LOWER the trusted range: they never correct an angle, raise an event or change the status."""
import copy
import functools
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import facade, frames, fusion, rot
from openpilot.starpilot.sidepod.tests import podcal_odd as odd
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests.test_podcal_odd_pod import TRUE

D = np.pi / 180.0


# Not a product setting: the product runs with facade.LANE_BLOCKS_USE_COMMA off; this exercises the switch turned on.
@pytest.fixture(autouse=True, scope="module")
def comma_lane_blocks():
  """these drives were made with the lane blocks using the comma's lines (off in the product: facade.LANE_BLOCKS_USE_COMMA); module-wide
  because the drives are cached"""
  with pytest.MonkeyPatch.context() as m:
    m.setattr(facade, "LANE_BLOCKS_USE_COMMA", True)
    yield


def one_pod(inject, duration_s=20.0, seed=1):
  return ps.Scenario(profile="town", duration_s=duration_s, seed=seed, pods=(ps.PodSpec("P0", "left"),), inject=inject)


@pytest.mark.parametrize("axis", [0, 1, 2], ids=["roll", "pitch", "yaw"])
def test_a_knock_pulse_carries_the_knock_angle_on_the_pod_gyro(axis):
  """the simulator: with `knock_pulse_s` the gyro of the knocked pod reads the turn; its sum over the pulse is the knock angle"""
  knock = [0.0, 0.0, 0.0]
  knock[axis] = 4.0
  streams = {}
  for name, inject in (("none", ps.Inject()), ("pulse", ps.Inject(knocks=((10.0, tuple(knock)),), knock_pulse_s=0.15))):
    scn = one_pod(inject)
    streams[name] = ps.World(scn).pod_stream(scn.pods[0])
  (t, _, plain), (_, _, knocked) = streams["none"], streams["pulse"]
  near = (t >= 9.9) & (t < 10.4)
  turned = np.sum(knocked[near] - plain[near], axis=0) * float(np.median(np.diff(t)))
  assert np.linalg.norm(turned) / D == pytest.approx(4.0, abs=0.2)


def test_without_a_pulse_a_knock_is_the_step_it_was():
  scn = one_pod(ps.Inject(knocks=((10.0, (4.0, 0.0, 0.0)),)))
  assert ps._dynamic_windows(scn.inject) == []


# ---------------------------------------------------------------------------------------- simulated drives
NO_WATCHES = dict(W1_OPEN_DEG=np.inf, W2_DEG=np.inf, W3_STALE_S=np.inf)          # the library with every watch out of the way
ROLL, PITCH, YAW = (4.0, 0.0, 0.0), (0.0, 4.0, 0.0), (0.0, 0.0, 4.0)


ERASING_OR_NOT = fusion.Fusion.disturb


def disturb_keeping_the_steps(self, phi, **kw):
  steps = [ring.disagree for ring in (self.a1, self.a2, self.bp)]
  ERASING_OR_NOT(self, phi, **kw)
  for ring, step in zip((self.a1, self.a2, self.bp), steps, strict=True):
    ring.disagree = step


@functools.cache
def drive(seed, knock=None, pulse=0.15, tk=235.0, duration_s=300.0, limit_s=None, profile="town", bump=1.0, watches=True, creep=None, stops=(), keep=False):
  """-> ([(t, msg.Pod)], calibrator) of one pod (a side pod with its own lens and IMU axes) on a simulated drive, knocked at `tk`"""
  scn = ps.Scenario(profile=profile, duration_s=duration_s, seed=seed, pods=(odd.spec("left", dev_deg=(0.0, 2.0, 3.0)),),
                    inject=ps.Inject(knocks=((tk, knock),) if knock else (), knock_pulse_s=pulse, bump_scale=bump,
                                     creeps=(ps.Creep(*creep),) if creep else (), stops=stops))
  with pytest.MonkeyPatch.context() as patch:
    if not watches:
      for name, value in NO_WATCHES.items():
        patch.setattr(facade, name, value, raising=False)
    if keep:                                                                     # no call may erase a measured disagreement
      patch.setattr(fusion.Fusion, "disturb", disturb_keeping_the_steps)
    cal = facade.PodCalibrator("P0", **TRUE)
    res = ps.drive(scn, {"P0": cal}, limit_s=limit_s)
  return [(t, out["P0"]) for t, out in res.steps], cal


def claim(p):
  return max(c.trustedRangeM for c in p.cameras)


def seconds_to_fall(rows, tk, to_m=3.5):
  """seconds after the knock until the published range is at most `to_m` (None: never)"""
  return next((round(t - tk, 2) for t, p in rows if t >= tk and claim(p) <= to_m), None)


# seed 4: the car moves at 0.15 m/s at the knock (the standstill flag is off, so S1 does not run): W1 has no lower speed limit
@pytest.mark.parametrize("seed", [1, 4])
@pytest.mark.parametrize("knock", [ROLL, PITCH, YAW], ids=["roll", "pitch", "yaw"])
def test_a_knock_lowers_the_range_within_a_second(seed, knock):
  rows, cal = drive(seed, knock, limit_s=237.0)
  assert max(claim(p) for t, p in rows if 234.0 < t < 235.0) > 5.0
  took = seconds_to_fall(rows, 235.0)
  print(f"\nseed {seed} knock {knock}: range at most 3.5 m after {took} s; opened {getattr(cal, 'w1_log', None)}")
  assert took is not None and took <= 1.0


@pytest.mark.parametrize("profile,bump", [("town", 1.0), ("stopgo", 1.0), ("town", 3.0)], ids=["town", "stop-and-go", "rough road"])
def test_without_a_knock_the_watches_stay_shut(profile, bump):
  """no W1 opening (the simulator makes a false turn in its last 0.4 s: not counted), no moved event, and the range costs nothing"""
  rows, cal = drive(11, profile=profile, bump=bump)
  plain, plain_cal = drive(11, profile=profile, bump=bump, watches=False)
  assert [x for x in cal.w1_log if x[0] < 299.0] == []
  assert cal.moved_log == plain_cal.moved_log == []

  def mean_range(rr):
    return float(np.mean([claim(p) for t, p in rr if p.status.name == "calibrated" and t < 299.0]))

  with_, without = mean_range(rows), mean_range(plain)
  print(f"\n{profile} bump {bump}: mean range with the watches {with_:.3f} m, without {without:.3f} m")
  assert with_ <= without + 1e-9
  if bump == 1.0:
    assert without - with_ <= 0.1


@pytest.mark.parametrize("knock", [ROLL, YAW], ids=["roll", "yaw"])
def test_the_watches_only_lower_the_range(knock):
  """the same drive with and without them: the same status, mount events and moved events in every message, the same attitude for 2.5 s after the
  knock, and a range that is never above"""
  rows, cal = drive(1, knock, limit_s=280.0)
  plain, plain_cal = drive(1, knock, limit_s=280.0, watches=False)
  assert len(rows) == len(plain)
  for (t, p), (_, q) in zip(rows, plain):
    assert (p.status, p.mountEvents) == (q.status, q.mountEvents), t
    if t < 237.5:
      assert p.rpy == q.rpy, t
      assert claim(p) <= claim(q) + 1e-9, t
  assert cal.moved_log == plain_cal.moved_log


@pytest.mark.parametrize("turn", [2.5, -2.5], ids=["left", "right"])
def test_a_turn_while_the_sources_disagree_never_raises_the_range(turn, monkeypatch):
  """a slow yaw creep no watch sees, until a measured yaw step holds the range down; then a quick turn that opens W1.  When W1 closes, the step
  must still hold the range: no new heading has been measured"""
  monkeypatch.setattr(ps, "pod_phase", lambda *a: 0)      # the moment the sources disagree at was found with the pods' pictures in phase
  kw = dict(tk=295.95, duration_s=340.95, limit_s=320.0, creep=(200.0, 8.0, (0.0, 0.0, -4.0)))
  rows, cal = drive(4, (0.0, 0.0, turn), **kw)
  plain, _ = drive(4, (0.0, 0.0, turn), watches=False, **kw)
  assert any(r.name == "sourcesDisagree" for t, p in rows if 295.0 < t < 295.9 for r in p.reasons) and cal.w1_log
  above = [(t, claim(p), claim(q)) for (t, p), (_, q) in zip(rows, plain, strict=True) if claim(p) > claim(q) + 1e-9]
  print(f"\nturn {turn}: steps above the range without the watches: {len(above)} {above[:3]}")
  assert not above


@pytest.mark.parametrize("turn", [1.5, -1.5], ids=["left", "right"])
def test_a_turn_at_rest_while_the_sources_disagree_never_raises_the_range(turn):
  """S1: a slow yaw creep, a measured yaw step that holds the range down, the car stops, the pod turns a little (too little for W1).  When S1
  closes the step must still hold the range; status, mount events, the angles, "Pod moved" and the stored record are those of a calibrator that
  never erases a step"""
  kw = dict(tk=278.0, duration_s=302.0, limit_s=300.0, creep=(200.0, 8.0, (0.0, 0.0, -4.0)), stops=((262.0, 25.0),))
  rows, cal = drive(1, (0.0, 0.0, turn), **kw)
  kept, kept_cal = drive(1, (0.0, 0.0, turn), keep=True, **kw)
  assert any(r.name == "sourcesDisagree" for t, p in rows if 277.0 < t < 278.0 for r in p.reasons)
  assert [t for t, _ in cal.disturbance_log if 278.0 < t < 290.0] and cal.w1_log == []       # S1, not W1
  above = [(t, claim(p), claim(q)) for (t, p), (_, q) in zip(rows, kept, strict=True) if claim(p) > claim(q) + 1e-9]
  print(f"\nturn {turn}: steps above the range that keeps the step: {len(above)} {above[:3]} {above[-1:]}")
  for (t, p), (_, q) in zip(rows, kept, strict=True):
    assert (p.status, p.mountEvents, p.rpy) == (q.status, q.mountEvents, q.rpy), t
  assert cal.moved_log == kept_cal.moved_log and cal.export() == kept_cal.export()
  assert not above


def test_a_knock_with_no_turn_rate_is_seen_by_the_gravity_watch_alone():
  rows, cal = drive(1, ROLL, pulse=0.0, limit_s=242.0)
  assert cal.w1_log == []
  took = seconds_to_fall(rows, 235.0)
  print(f"\nroll knock without a gyro pulse: range at most 3.5 m after {took} s")
  assert took is not None and took <= 4.0


def test_the_90_s_drive_claims_little_after_the_knock():
  """the drive of the limits review on which the exact check never gets its quiet stretch: without the watches the claim stays up to 2.6 m"""
  rows, _ = drive(3, ROLL, tk=60.0, duration_s=90.0)
  after = max(claim(p) for t, p in rows if t > 61.0)
  print(f"\nlargest claim from 1 s after the knock: {after:.2f} m")
  assert after <= 2.0


@functools.cache
def calibrated_cal():
  """a calibrated pod at 200 s of the town drive; tests work on a copy"""
  rows, cal = drive(1, None, limit_s=200.0)
  assert rows[-1][1].status.name == "calibrated" and claim(rows[-1][1]) > 0.0 and cal.tilt.ref is not None
  return cal, rows[-1][0]


def heading_bin(cal, turn_deg, accel=1.0, turning=0.0):
  """one made-up 0.5 s bin of a car that accelerates at `accel`, the pod turned by `turn_deg` about the car's forward axis since the reference"""
  r_ref, _, _, e_ref = cal.tilt.ref
  up = rot.unit(cal.r_vw.T @ np.array([0.0, 0.0, 1.0]))
  c = up * frames.G + cal.r_vw.T @ np.array([accel, 0.0, 0.0])
  q = rot.from_rotvec(cal.r_vw.T @ np.array([turn_deg * D, 0.0, 0.0]))
  a = r_ref.T @ (q.T @ rot.unit(rot.unit(c) - e_ref)) * np.linalg.norm(c)
  return NS(a_b=a, a_w=c, w_w=np.array([0.0, 0.0, turning]), dw_w=np.zeros(3), v=10.0)


def test_the_gravity_watch_while_the_car_accelerates_only_raises_the_sigmas():
  cal, t = copy.deepcopy(calibrated_cal())
  cal._steady = lambda *a, **k: False                        # the speed is never constant: the exact check gets no window
  before = (cal.fusion.counts(), list(cal.moved_log), cal.fusion.mount_events, cal.stats.get("tiltApplied", 0), cal._estimate().r_wb.copy())
  ref = cal.tilt.ref
  for i in range(8):
    cal._on_heading_bin(heading_bin(cal, 4.0), t + 0.5 * (i + 1))
  est = cal._estimate()
  added = np.degrees(np.sqrt(np.maximum(est.sigma ** 2 - est.sigma_unwatched ** 2, 0.0)))
  print(f"\nadded to roll / pitch / yaw sigma: {np.round(added, 2)} deg")
  assert np.all((added > 3.5) & (added < 4.5))
  assert (cal.fusion.counts(), list(cal.moved_log), cal.fusion.mount_events, cal.stats.get("tiltApplied", 0)) == before[:4]
  assert cal.tilt.ref is ref and np.array_equal(est.r_wb, before[4])
  for i in range(8, 16):                                     # the change is gone: so is the addition
    cal._on_heading_bin(heading_bin(cal, 0.0), t + 0.5 * (i + 1))
  est = cal._estimate()
  assert np.array_equal(est.sigma, est.sigma_unwatched)


def test_thirty_seconds_of_moving_without_a_window_take_the_range():
  """W3: bins that are never quiet (a car turning all the time).  Standing time does not count; the next window gives the range back"""
  cal, t = copy.deepcopy(calibrated_cal())
  cal.w3_s = 0.0
  feed_t = [t]

  def run(secs, v, turning):
    """`secs` of carState at 10 Hz, heading bins and messages at 2 Hz -> the range after it"""
    for i in range(int(round(secs * 10))):
      feed_t[0] += 0.1
      cal.feed_car(feed_t[0], v, v == 0.0, True, 0.0, False)
      if i % 5 == 4:
        cal._on_heading_bin(heading_bin(cal, 0.0, accel=0.0, turning=turning), feed_t[0])
        cal.last_pod_imu_t = feed_t[0]                       # the made-up pod IMU is alive
        cal.step(feed_t[0])                                  # the calibrator's clock moves only here
    cal.last_pod_imu_t = feed_t[0]
    return max(c.trustedRangeM for c in cal.step(feed_t[0]).cameras)

  assert run(29.5, 10.0, 0.5) > 0.0
  assert run(60.0, 0.0, 0.5) > 0.0                           # standing: not counted
  assert run(1.0, 10.0, 0.5) == 0.0                          # 30 s of moving (the first step after the stop is at most 0.5 s)
  assert cal.status.name == "calibrated" and cal.moved_log == []
  assert run(2.0, 10.0, 0.0) > 0.0                           # four quiet bins: a window


def test_after_a_yaw_knock_the_range_stays_down_until_a_ring_is_learned_again():
  """gravity does not see a yaw: once the gyro sum is gone only the stale rings (W1 marks them when it closes) keep the range down"""
  rows, _ = drive(1, YAW, limit_s=248.0)
  held = max(claim(p) for t, p in rows if t > 240.0)
  print(f"\nlargest claim 5 to 13 s after the yaw knock: {held:.2f} m")
  assert held <= 5.5


def test_a_closed_w1_keeps_its_angle_until_the_gravity_watch_has_a_window():
  cal, t = copy.deepcopy(calibrated_cal())
  cal.w1_win.clear()
  cal.w1_open, cal.w1_phi, cal.w1_t, cal.w2.win = False, 4.0 * D, t, []          # W1 has just closed: no window made after the turn yet

  def still(at):
    return NS(t=at, g_b=cal._rest_bias(cal.bias_p), g_w=cal._rest_bias(cal.bias_c))

  cal._gyro_watch(still(t + 60.0))                                                # long after `W1_HOLD_S`
  assert cal.w1_phi == cal.fusion.watch_phi == 4.0 * D
  for i in range(8):
    cal._on_heading_bin(heading_bin(cal, 0.0), t + 60.0 + 0.5 * (i + 1))
  cal._gyro_watch(still(t + 65.0))
  assert cal.w1_phi == cal.fusion.watch_phi == 0.0


def watched_step(cal, t, turn_deg):
  """one message with W1 seeing `turn_deg` -> msg.Pod"""
  cal.w1_phi = turn_deg * D
  cal._watch_apply()
  cal.last_pod_imu_t = t
  return cal.step(t)


def test_the_stored_record_the_mount_bands_and_the_settled_sigmas_do_not_read_a_watch():
  cal, t = copy.deepcopy(calibrated_cal())
  before, record, est = watched_step(cal, t, 0.0), cal.export(), cal._estimate()
  out = watched_step(cal, t, 30.0)
  for name in ("sigma_settled", "sigma_settled_rss"):                             # nor the settled sigmas (the ceiling's)
    assert np.array_equal(getattr(cal._estimate(), name), getattr(est, name)), name
  assert claim(out) < claim(before)                                               # the watch is in the range
  assert cal.export() == record
  assert [c.mountBand for c in out.cameras] == [c.mountBand for c in before.cameras]


def test_the_ceiling_neither_falls_with_a_watch_nor_is_skipped_after_it():
  cal, t = copy.deepcopy(calibrated_cal())
  full = claim(watched_step(cal, t, 0.0))
  assert claim(watched_step(cal, t + 0.25, 4.0)) < full - 1.0
  assert claim(watched_step(cal, t + 0.5, 0.0)) == pytest.approx(full, abs=0.1)   # back at once
  for limiter in cal.limiter.values():
    limiter.reset(1.0)                                                            # a ceiling far below what the sigmas allow
  watched_step(cal, t + 0.75, 4.0)
  assert 0.0 < claim(watched_step(cal, t + 1.0, 0.0)) <= 1.1
