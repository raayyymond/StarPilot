"""No detections from a camera for 250 ms on arrival: the side is `stale`, and that is published at once.  Simulated clock, made-up pods."""
# ruff: noqa: C408
import numpy as np
import pytest

from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U

MS, T0 = U.MS, U.T0
FREE_ZONES = dict(left="free", right="free")


def run(end_ns, keep=None, latency_ns=60 * MS, period_ns=50 * MS, per_frame=False, publish_at_once=True, zones=FREE_ZONES):
  """-> (daemon, [(t, left, right, stale mask)]) of every publication: the 50 ms grid, and at once when the daemon asks for it."""
  def real(config, calibs, which=None):       # the per-frame path needs a real core
    return podtrackd.make_core(config, calibs, "python")
  d = U.new_daemon(core_factory=real if per_frame else U.fake_factory(zones=dict(zones)), per_frame=per_frame)
  out, nxt = [], [T0]

  def tick(t):
    due = t >= nxt[0]
    if due:
      nxt[0] += 50 * MS
    if due or (publish_at_once and d.publish_now):
      m = d.build(t)
      out.append((t, U.zone(m, "left"), U.zone(m, "right"), m.podTracks.health.staleCameraMask))
  U.feed_stream(d, T0, end_ns, step_ns=MS, keep=keep, on_tick=tick, latency_ns=latency_ns, period_ns=period_ns)
  return d, out


def stops(camera, at_ns):
  """keep-function: the cameras in `camera` deliver nothing exposed after at_ns; also records the first picture that was withheld"""
  first = []

  def keep(c, fid, mid):
    dead = c in camera and mid > at_ns
    if dead:
      first.append(mid)
    return not dead
  return keep, first


def first_not_free(out, after_ns, side=1):
  return next(t for t, *zones in out if t > after_ns and zones[side - 1][0] != "free")


@pytest.mark.parametrize("cameras", [{("left", 0), ("left", 1)}, {("left", 1)}], ids=["whole pod", "one camera"])
@pytest.mark.parametrize("per_frame", [False, True], ids=["window", "per frame"])
def test_unknown_within_300_ms_of_the_first_missing_picture(cameras, per_frame):
  worst = 0.0
  for k in range(6):                                                   # phases of the stop against the 50 ms grids
    keep, missing = stops(cameras, T0 + 1500 * MS + k * 9 * MS)
    def latency(c, mid, k=k):
      return (61 + (mid // MS + 7 * k) % 26) * MS                      # 61 .. 86 ms
    _, out = run(T0 + 2200 * MS, keep, latency, per_frame=per_frame)
    assert any(left[0] == "free" for _, left, _, _ in out)
    t, left, right, mask = next(x for x in out if x[0] > min(missing) and x[1][0] != "free")
    assert left == ("unknown", "stale") and right[0] == "free" and mask
    assert out[-1][3] == sum(1 << cam for _, cam in cameras)
    worst = max(worst, (t - min(missing)) / MS)
  assert worst <= 300.0, worst


def test_it_is_published_at_once_and_only_once():
  keep, missing = stops({("left", 0), ("left", 1)}, T0 + 1500 * MS)
  _, out = run(T0 + 2400 * MS, keep)
  change = first_not_free(out, T0 + 1500 * MS)
  assert change % (50 * MS) != 0                                        # off the grid: it did not wait for the next publication
  off_grid = [t for t, *_ in out if t > T0 + 1500 * MS and t % (50 * MS)]
  assert off_grid == [change]
  _, slow = run(T0 + 2400 * MS, stops({("left", 0), ("left", 1)}, T0 + 1500 * MS)[0], publish_at_once=False)
  assert first_not_free(slow, T0 + 1500 * MS) > change


def test_a_side_that_reads_occupied_says_at_once_that_it_went_silent():
  keep, _ = stops({("left", 0), ("left", 1)}, T0 + 1500 * MS)
  _, out = run(T0 + 2400 * MS, keep, zones=dict(left="occupied", right="free"))
  assert any(left == ("occupied", "none") for _, left, _, _ in out)
  change = next(t for t, left, _, _ in out if t > T0 + 1500 * MS and left != ("occupied", "none"))
  assert change % (50 * MS) != 0 and [t for t, *_ in out if t > T0 + 1500 * MS and t % (50 * MS)] == [change]


def test_lane_messages_do_not_stand_in_for_detections():
  """a dead detector whose lane head still delivers is a dead detector."""
  end = T0 + 1500 * MS
  d, _ = run(end)
  assert d.silent_cameras("left", end) == []
  for k in range(1, 11):
    for cam in (0, 1):
      d.on_lanes(U.lane_msg("left", cam, 1000 + k, end + k * 50 * MS - 60 * MS, (), "locked", 100_000), end + k * 50 * MS)
  assert d.silent_cameras("left", end + 500 * MS) == [0, 1]


@pytest.mark.parametrize("per_frame", [False, True], ids=["window", "per frame"])
def test_four_lost_messages_are_tolerated_and_five_are_not(per_frame):
  rng = np.random.default_rng(3)
  jitter = {}

  def latency(c, mid):
    return jitter.setdefault((c, mid), int(rng.integers(61, 71)) * MS)
  for n, stale in ((4, False), (5, True), (8, True)):
    lost = range(40, 40 + n)                                          # frame numbers of one camera
    _, out = run(T0 + 3400 * MS, lambda c, fid, mid, lost=lost: not (c == ("left", 1) and fid in lost), latency, per_frame=per_frame)
    seen = {left for t, left, _, _ in out if t > T0 + 1500 * MS}
    assert (("unknown", "stale") in seen) == stale, (n, seen)


def test_a_camera_that_reports_every_other_picture_is_not_silent():
  d, out = run(T0 + 2500 * MS, period_ns=100 * MS)
  assert {left for t, left, _, _ in out if t > T0 + 1500 * MS} == {("free", "none")}
  limit = int(podtrackd.SILENT_PERIODS * 100 * MS) + podtrackd.SILENT_JITTER_NS
  first, last = sorted(d.det_arrival[("left", cam)][0] for cam in (0, 1))
  assert d.silent_cameras("left", first + limit) == [] and d.silent_cameras("left", last + limit + 1) == [0, 1]


def test_the_rule_runs_on_arrival_not_on_picture_time():
  d, _ = run(T0 + 1500 * MS, latency_ns=60 * MS)
  arrival, mid = d.det_arrival[("left", 0)]
  assert arrival - mid >= 60 * MS
  assert d.silent_cameras("left", arrival + 250 * MS + podtrackd.SILENT_JITTER_NS) == []
  assert 0 in d.silent_cameras("left", arrival + 250 * MS + podtrackd.SILENT_JITTER_NS + 1)


def test_a_loss_does_not_stretch_the_limit_of_the_next_silence():
  d = U.new_daemon()
  for frame in (0, 1, 2, 3, 7):                                      # three messages lost just before the last one
    d._note_arrival(("left", 0), T0 + frame * 50 * MS + 60 * MS, T0 + frame * 50 * MS)
  assert d.silent_cameras("left", d.det_arrival[("left", 0)][0] + 261 * MS) == [0]
