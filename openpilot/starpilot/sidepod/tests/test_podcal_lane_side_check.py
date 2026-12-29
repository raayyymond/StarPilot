"""The left / right check from lane lines (design 6.4 form 1) as a real drive delivers it: the comma's lines and the pod's pictures are
matched by the time the PICTURES were taken, although both arrive late, and only lines near the car are compared.  All drives made up."""
import functools

import numpy as np
import pytest

from openpilot.starpilot.sidepod import podcalibd
from openpilot.starpilot.sidepod.podcal import facade, frames, lane_direction as ld, side as sd
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u


class Watch(facade.PodCalibrator):
  """records what the side check was given.  drop_own: share of forward pictures without our own lane's line; wrong: the pod's line is
  mirrored and compared with the comma's line of the OTHER side (what a pod on the other side than decided would give); mirror_from:
  from this time the pod's line is mirrored (moves against the comma's); unrelated: the pod's line moves slowly on its own, whatever
  the comma's does (lines drawn on something else)"""

  def __init__(self, *a, drop_own=0.0, wrong=False, mirror_from=None, unrelated=False, **kw):
    super().__init__(*a, **kw)
    self.drop_own, self.wrong, self.mirror_from, self.unrelated = drop_own, wrong, mirror_from, unrelated
    self.matched, self.gaps, self.fed = 0, [], []
    self.rng, self.slow = np.random.default_rng(5), 0.0

  def _side_check_frame(self, t, side, lines, r_vc, pos, cl, lens):
    self.gaps.append(None if cl is None else abs(cl[0] - t))
    if self.drop_own and self.rng.random() < self.drop_own:
      lines = lines[1:]                                   # the sim's first line is our own lane's; what is left starts a lane further out
    feed = self.check.feed

    def spy(tt, pod, comma):
      self.fed.append((pod, comma))
      if self.wrong and pod is not None:
        other = cl[3] if side == frames.LEFT else cl[1]
        pod, comma = -pod, other
      if self.mirror_from is not None and tt >= self.mirror_from and pod is not None:
        pod = -pod
      if self.unrelated and pod is not None:
        self.slow = 0.984 * self.slow + 0.018 * self.rng.normal()           # 0.1 m rms, changing over about 3 s
        pod = (1.8 if side == frames.LEFT else -1.8) + self.slow
      feed(tt, pod, comma)
    self.check.feed = spy
    try:
      super()._side_check_frame(t, side, lines, r_vc, pos, cl, lens)
    finally:
      self.check.feed = feed


@functools.cache
def drive(drop_own=0.0, wrong=False, form2=True, mirror_from=None, unrelated=False, invalidates=None, form2_from=0.0, duration=360, phase=None):
  scn = ps.Scenario(profile="straight", duration_s=duration, seed=1, pods=(ps.PodSpec("P0", "right", dev_deg=(2.0, -3.0, 4.0)),))
  cal = Watch("P0", drop_own=drop_own, wrong=wrong, mirror_from=mirror_from, unrelated=unrelated)
  add, switch, pod_phase = sd.LeverFitFast.add_bin, facade.LANE_CONTRADICTION_INVALIDATES, ps.pod_phase
  if not form2:
    sd.LeverFitFast.add_bin = lambda self, *a: None
  elif form2_from:
    sd.LeverFitFast.add_bin = lambda self, t, *a: add(self, t, *a) if t >= form2_from else None
  if invalidates is not None:                                   # None: as the product has it
    facade.LANE_CONTRADICTION_INVALIDATES = invalidates
  if phase is not None:
    ps.pod_phase = lambda seed, index: phase
  try:
    res = ps.drive(scn, {"P0": cal})
  finally:
    sd.LeverFitFast.add_bin, facade.LANE_CONTRADICTION_INVALIDATES, ps.pod_phase = add, switch, pod_phase
  return cal, res


def published(res):
  return [(t, o["P0"].status, o["P0"].progress, o["P0"].side, o["P0"].sideConfirmed, [r.name for r in o["P0"].reasons],
           [c.trustedRangeM for c in o["P0"].cameras]) for t, o in res.steps]


@pytest.mark.parametrize("phase", [None, 3, 9])                                          # physics steps of 4.8 ms after the comma's picture
def test_pictures_that_arrive_late_are_matched_by_the_time_they_were_taken(phase):
  cal, _ = drive(phase=phase)
  hit = [g for g in cal.gaps if g is not None]
  assert len(cal.gaps) > 1000 and len(hit) > 0.95 * len(cal.gaps)
  assert max(hit) <= 0.05              # the nearest of those that have arrived: the next one may not have yet, but never one older than that


def test_the_lane_check_passes_alone_without_the_motion_sensor_form():
  cal, res = drive(form2=False)
  assert not cal.lever.passed and cal.check.passed and not cal.check.contradicted
  assert res.steps[-1][1]["P0"].side == "right" and res.steps[-1][1]["P0"].sideConfirmed


def test_a_line_a_lane_further_out_is_never_compared():
  cal, _ = drive(drop_own=0.4, form2=False)
  pods = np.array([p for p, _ in cal.fed if p is not None])
  assert len(pods) > 500 and np.abs(pods).max() <= ld.NEAR_LINE_MAX_SIDE_M
  assert sum(p is None for p, _ in cal.fed) > 0.2 * len(cal.fed)                          # those pictures give nothing
  assert cal.check.passed and not cal.check.contradicted


def test_a_pod_on_the_wrong_side_never_passes():
  cal, res = drive(wrong=True, form2=False)
  assert not cal.check.passed and cal.check.contradicted
  assert not any(out["P0"].sideConfirmed for _, out in res.steps)
  end = res.steps[-1][1]["P0"]                                # no confirmation by the motion sensors: the contradiction blocks
  assert end.status.name == "invalid" and "sideContradicted" in [r.name for r in end.reasons]
  assert cal.lane_disagrees and cal.stats["laneContradiction"] >= 1


def calibrated_from(res, t0):
  return all(o["P0"].status.name == "calibrated" and min(c.trustedRangeM for c in o["P0"].cameras) > 0 for t, o in res.steps if t >= t0)


def test_a_contradiction_after_the_motion_sensors_confirmed_changes_nothing_published():
  _, clean = drive()
  cal, res = drive(mirror_from=250.0)
  assert calibrated_from(clean, 250.0) and cal.lever.passed              # the motion sensors had confirmed it before
  assert cal.check.contradicted and cal.lane_disagrees and cal.stats["laneContradiction"] == 1
  assert cal.take_lane_contradictions() == 1 and cal.take_lane_contradictions() == 0
  assert published(res) == published(clean)


def test_the_switch_brings_back_the_latched_invalidation():
  cal, res = drive(mirror_from=250.0, invalidates=True)
  assert cal.lever.passed
  end = res.steps[-1][1]["P0"]
  assert end.status.name == "invalid" and "sideContradicted" in [r.name for r in end.reasons] and not end.sideConfirmed
  assert all(c.trustedRangeM == 0 for c in end.cameras)


def test_a_contradiction_before_the_motion_sensors_blocks_until_they_confirm():
  cal, res = drive(mirror_from=0.0, form2_from=200.0)
  early = [o["P0"] for t, o in res.steps if t < 200.0]
  assert any("sideContradicted" in [r.name for r in p.reasons] for p in early) and not any(p.sideConfirmed for p in early)
  assert cal.lever.passed and calibrated_from(res, 340.0) and res.steps[-1][1]["P0"].side == "right"
  assert cal.check.contradicted and cal.stats["laneContradiction"] >= 1


def test_pod_lines_that_wander_on_their_own_for_ten_minutes_keep_the_calibration():
  cal, res = drive(unrelated=True, duration=600)
  assert cal.stats.get("laneContradiction", 0) >= 1                       # the case really occurs
  t_cal = next(t for t, o in res.steps if o["P0"].status.name == "calibrated")
  assert t_cal < 300.0 and calibrated_from(res, t_cal)


def test_a_contradiction_is_counted_once_however_long_it_lasts():
  chk = sd.SideCheck()

  def feed(t0, n, sign):
    for k in range(n):
      w = 0.3 * np.sin(2 * np.pi * 0.1 * 0.5 * (t0 + k))
      chk.feed(0.5 * (t0 + k), sign * w, w)

  feed(0, 200, -1.0)
  assert chk.contradictions == 1 and chk.against
  feed(200, 200, 1.0)
  assert chk.contradictions == 1 and not chk.against and chk.contradicted
  feed(400, 200, -1.0)
  assert chk.contradictions == 2 and chk.against


def test_the_daemon_warns_once_for_a_lane_contradiction():
  warned = []
  d = u.new_daemon(t0=0)
  d.warn = warned.append
  d.ingest(d.on_link_state, u.link_msg([{"serial": "P0", "slot": 0, "connected": True, "up": 0, "applied": None}]), 0)
  (pod,) = d.pods.values()
  d._report_lane_check(pod)
  pod.cal._lane_new = 1
  d._report_lane_check(pod)
  d._report_lane_check(pod)
  assert len(warned) == 1 and d.stats["laneContradiction"] == 1


def test_a_clock_restart_forgets_the_commas_lines():
  cal = facade.PodCalibrator("P0")
  cal.step(1000.0)
  cal.feed_comma_lanes(1000.0, 1.8, 0.9, -1.8, 0.9, 0.0)
  assert cal._comma_at(1000.0) is not None
  cal.step(100.0)                                             # the clock starts again, far back
  assert not cal.comma_lanes and cal._comma_at(1000.0) is None


def test_a_missed_own_line_leaves_no_near_line(monkeypatch):
  """the function itself, camera 0.9 m right of the middle: the own line at 1.8 m is taken; with only the next one (5.4 m) there is none"""
  x = np.linspace(3.0, 14.0, 20)
  monkeypatch.setattr(ld, "fit_line", lambda lens, line: (None, line))               # a line is given here as its lateral offset (m, V)
  monkeypatch.setattr(ld, "_ground_xy", lambda y, r_vc, height: np.stack([x, np.full(len(x), y + 0.9)], 1))
  assert ld.near_line_offset(None, [-5.4, -1.8], None, -0.9, 0.9) == pytest.approx(-1.8)
  assert ld.near_line_offset(None, [-5.4], None, -0.9, 0.9) is None


@pytest.mark.parametrize("y_comma,used", [(1.8, True), (3.4, False)])
def test_a_comma_line_far_to_the_side_is_not_compared(monkeypatch, y_comma, used):
  fed = []
  monkeypatch.setattr(ld, "near_line_offset", lambda *a: 1.8)
  cal = facade.PodCalibrator("P0")
  monkeypatch.setattr(cal.check, "feed", lambda t, pod, comma: fed.append((pod, comma)))
  cal.v, cal.gear_forward = 15.0, True
  cal._side_check_frame(10.0, frames.LEFT, [], np.eye(3), (0.0, 0.9, 0.9), (10.0, y_comma, 0.9, -1.8, 0.9, 0.0), None)
  assert fed == [(1.8, y_comma) if used else (None, None)]


@pytest.mark.parametrize("gap,found", [(0.0, True), (0.09, True), (0.11, False)])
def test_the_comma_line_nearest_in_time_is_used_within_the_largest_gap(gap, found):
  cal = facade.PodCalibrator("P0")
  for t, y in ((9.90, 1.0), (10.00, 2.0), (10.05, 3.0)):
    cal.feed_comma_lanes(t, y, 0.9, -y, 0.9, 0.0)
  assert cal._comma_at(9.99)[1] == 2.0
  got = cal._comma_at(10.05 + gap)
  assert (got is not None) == found and (not found or got[1] == 3.0)


@pytest.mark.parametrize("age_ms,stated", [(0, True), (55, True), (500, True), (501, False), (-1, False), (None, False)])
def test_the_daemon_stamps_the_comma_lines_with_the_time_of_their_picture(age_ms, stated):
  d = u.new_daemon(t0=0)
  d.ingest(d.on_link_state, u.link_msg([{"serial": "P0", "slot": 0, "connected": True, "up": 0, "applied": None}]), 0)
  sent = 100_000_000_000
  eof = 0 if age_ms is None else sent - age_ms * 1_000_000
  d.ingest(d.on_model, u.model_msg(sent, eof_ns=eof), sent)
  (cal,) = [p.cal for p in d.pods.values()]
  assert cal.comma_lanes[-1][0] == pytest.approx((eof if stated else sent - podcalibd.MODEL_DELAY_NS) / 1e9, abs=1e-6)
  assert bool(d.stats.get("modelPictureTimeAssumed")) == (not stated)


def test_the_lane_blocks_do_not_use_the_commas_lines():
  """the switch is off: had it never run on a real drive; turning it on is a decision of its own, not a side effect of the side check"""
  assert facade.LANE_BLOCKS_USE_COMMA is False
  cal, _ = drive()
  assert all(acc.sub_frames == 2 * ld.SUB_FRAMES for acc in cal.acc.values())


@pytest.mark.parametrize("seed", range(5))
def test_noisy_lines_and_a_slow_wander_still_correlate_over_the_longer_step(seed):
  """a 0.2 m wander over 10 s under 0.06 m of noise per sample: over 0.5 s the noise is larger than the wander, over 1.5 s it is not"""
  chk, rng = sd.SideCheck(), np.random.default_rng(seed)
  for k in range(100):
    w = 0.2 * np.sin(2 * np.pi * 0.1 * 0.5 * k)
    for dt in (0.0, 0.1):
      chk.feed(0.5 * k + dt, 1.8 + w + rng.normal(0, 0.06), 1.8 + w + rng.normal(0, 0.06))
  assert chk.passed and not chk.contradicted


def test_no_change_is_taken_across_missing_time():
  chk = sd.SideCheck()
  for t, y in ((0.0, 1.0), (0.5, 1.1), (1.0, 1.2), (60.0, 1.7), (60.5, 1.8), (61.0, 1.9), (61.5, 2.0), (62.0, 2.1)):
    chk.feed(t, y, y)
  assert [round(dp, 6) for dp, _ in chk.samples] == [0.3]            # 61.5 against 60.0 only
