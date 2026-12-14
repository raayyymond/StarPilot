"""The publish-time gate P (package S1' of docs/POD_TRACKER_LATENCY_ONE_STATE.md, 6.1): a rectangle farther than max(4 m, 0.3 x range) from its own
track's point state is not published and not read by the zone; the track is published from its point state (class-size footprint) with
`rect_withheld`; no filter is touched.

  T-P1  a planted runaway rectangle (4.001 m ... 3.7 km from its track, planted between two steps) is never published, in both cores, and the zone of a car
        standing in it reads occupied (without the gate the zone reads free: the premise); one hair under the threshold it IS published
  T-P2  the published track is the point state: position, heading rule, class-size footprint, covariance, speed (no rectangle fields)
  T-P3  nothing in the tracker state depends on the gate: with the gate switched off the point and rectangle states of every track are bit-identical
        after every cycle (Python; the native core is compared by the cross-core tests)
  T-P4  the decision is identical in both cores on the fixtures, with the margin report (`gate_margins`): how close to the threshold the decisions sit and
        how far the two cores' distances and thresholds differ (test_track_native_replay.test_native_vs_python_live)
  T-P5  the daemon marks a withheld track with Track.flags bit 3
"""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import PodTracker
from openpilot.starpilot.sidepod.track import pod_tracker as PT
from openpilot.starpilot.sidepod.track.geometry import point_state

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = hasattr(N, 'NativePodTracker')
except ImportError:
  N, NATIVE = None, False

CORES = ['python', pytest.param('native', marks=pytest.mark.skipif(not NATIVE, reason='libpodtrack.so not built'))]
needs_plant = pytest.mark.skipif(not NATIVE or not hasattr(N.lib(), 'pt_test_plant_rect'), reason='libpodtrack.so (with the test API) not built')
PLANT_CYCLE = 26                  # the car is lost at t = 2 s (cycle 20); by cycle 26 the tie of K2 is long done


class Gone(S.Car):
  """a car standing in the left zone, detected only while t < t_end."""

  def __init__(self, t_end=2.0):
    super().__init__(0.0, 3.2, 0.0, -1.0)
    self.t_end = t_end

  def alive(self, t, x_lo=-16.0, x_hi=30.0):
    return t < self.t_end and super().alive(t, x_lo, x_hi)


def make_core(core, cfg, calibs):
  return PodTracker(cfg, calibs) if core == 'python' else N.NativePodTracker(cfg, calibs)


def plant(core, drive_core, tid, dx, dy):
  """move the rectangle centre of track tid by (dx, dy) between two steps; True when the track has a rectangle."""
  if core == 'python':
    for tr in drive_core.tracker.tracks:
      if tr.id == tid and getattr(tr, 'rect', None) is not None:
        tr.rect.x[0] += dx
        tr.rect.x[1] += dy
        return True
    return False
  import ctypes as C
  f = N.lib().pt_test_plant_rect
  f.argtypes = [C.c_void_p, C.c_int, C.c_double, C.c_double]
  f.restype = C.c_int
  return bool(f(drive_core._h, tid, dx, dy))


def run_planted(core, dy, dx=0.0, n_cycles=34, plant_cycle=PLANT_CYCLE, keep_cores=False):
  calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
  d = S.Drive(lambda cfg, cl: make_core(core, cfg, cl), calibs, duration=10.0, cars=[Gone()])
  outs, tid, planted_ok = [], None, None
  for k in range(n_cycles):
    if k == plant_cycle:
      assert tid is not None
      planted_ok = plant(core, d.core, tid, dx, dy)
    outs.append(d.run(1)[-1])
    if tid is None and outs[-1].tracks:
      tid = outs[-1].tracks[0].id
  assert planted_ok
  return (outs, tid, d) if keep_cores else (outs, tid)


def thr_of(o):
  return max(4.0, 0.3 * math.hypot(o.point[0], o.point[1]))


@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('dy', [4.002, 6.0, 20.0, 160.0, 3700.0])
def test_a_planted_runaway_rectangle_is_never_published(core, dy):
  if core == 'native' and not (NATIVE and hasattr(N.lib(), 'pt_test_plant_rect')):
    pytest.skip('no test API')
  outs, tid = run_planted(core, dy)
  for k in range(PLANT_CYCLE, len(outs)):
    tr = [t for t in outs[k].tracks if t.id == tid]
    assert tr, (k, 'the planted track must still be published')
    t = tr[0]
    assert thr_of(t) < dy and not t.has_rect and t.rect_withheld, (k, t.has_rect, t.rect_withheld)
    assert outs[k].debug['outs'][[o['id'] for o in outs[k].debug['outs']].index(tid)]['rect'] is None
    z = outs[k].debug['zone'][1]                                   # left side
    assert z['raw_on'] and tid in z['ids'], (k, z['p'])           # the car stands in the zone: read from the point state
  assert outs[-1].health.stats['rect_withheld'] >= len(outs) - PLANT_CYCLE


@pytest.mark.parametrize('core', CORES)
def test_just_under_the_threshold_the_rectangle_is_published_just_over_it_is_not(core):
  if core == 'native' and not (NATIVE and hasattr(N.lib(), 'pt_test_plant_rect')):
    pytest.skip('no test API')
  for dy, withheld in ((3.99, False), (4.01, True)):
    outs, tid = run_planted(core, dy, n_cycles=PLANT_CYCLE + 3)
    t = [t for t in outs[-1].tracks if t.id == tid][0]
    assert t.rect_withheld is withheld and t.has_rect is (not withheld), (dy, t.rect_withheld, t.has_rect)


def test_without_the_gate_the_planted_runaway_is_published_and_the_zone_reads_free(monkeypatch):
  """the premise of T-P1: a rectangle planted 160 m away IS what the gate withholds (the zone reads the rectangle and says free)."""
  monkeypatch.setattr(PT, 'RECT_GATE_M', math.inf)
  outs, tid = run_planted('python', 160.0)
  t = [t for t in outs[-1].tracks if t.id == tid][0]
  assert t.has_rect and not t.rect_withheld and abs(t.y - 3.2) > 100.0
  assert not outs[-1].debug['zone'][1]['raw_on']
  assert 'rect_withheld' not in outs[-1].health.stats


@pytest.mark.parametrize('core', CORES)
def test_the_withheld_track_is_the_point_state(core):
  if core == 'native' and not (NATIVE and hasattr(N.lib(), 'pt_test_plant_rect')):
    pytest.skip('no test API')
  outs, tid = run_planted(core, 50.0)
  for o in outs[PLANT_CYCLE:]:
    t = [t for t in o.tracks if t.id == tid][0]
    rec = [r for r in o.debug['outs'] if r['id'] == tid][0]
    s, _has = point_state(rec)
    assert (t.x, t.y) == (t.point[0], t.point[1]) and np.array_equal([t.x, t.y, t.heading, t.length, t.width], s)
    assert t.speed == math.hypot(t.point[2], t.point[3])
    assert np.array_equal(t.cov[:2, :2], np.asarray(t.point_cov)[:2, :2]) and not t.cov[2].any() and not t.cov[:, 2].any()
    assert rec['rect'] is None and rec['rect_P'] is None and rec['rect_withheld'] and rec['gate'][0] > rec['gate'][1]


def tracker_state(core):
  out = []
  for tr in core.tracker.tracks:
    r = getattr(tr, 'rect', None)
    out.append((tr.id, tr.state, tr.kf.x.copy(), tr.kf.P.copy(), None if r is None else (r.x.copy(), r.P.copy()), tr.p, getattr(tr, 'tied', False)))
  return out


def test_the_filters_do_not_depend_on_the_gate(monkeypatch):
  def run(gate_on):
    if not gate_on:
      monkeypatch.setattr(PT, 'RECT_GATE_M', math.inf)
    calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
    d = S.Drive(lambda cfg, cl: PodTracker(cfg, cl), calibs, duration=10.0, cars=[Gone(), S.Car(3.0, -3.2, 3.0, -14.0), S.Car(1.0, 3.2, -3.0, 14.0)])
    states = []
    for k in range(60):
      if k == PLANT_CYCLE:
        plant('python', d.core, 1, 0.0, 160.0)
      d.run(1)
      states.append(tracker_state(d.core))
    return states
  on = run(True)
  off = run(False)
  assert len(on) == len(off) == 60
  n_tracks = 0
  for a, b in zip(on, off, strict=True):
    assert len(a) == len(b)
    for ta, tb in zip(a, b, strict=True):
      n_tracks += 1
      assert ta[0] == tb[0] and ta[1] == tb[1] and ta[5] == tb[5] and ta[6] == tb[6]
      assert np.array_equal(ta[2], tb[2]) and np.array_equal(ta[3], tb[3])
      assert (ta[4] is None) == (tb[4] is None)
      if ta[4] is not None:
        assert np.array_equal(ta[4][0], tb[4][0]) and np.array_equal(ta[4][1], tb[4][1])
  assert n_tracks > 100


@pytest.mark.skipif(not NATIVE, reason='libpodtrack.so not built')
def test_native_filters_do_not_depend_on_the_gate():
  """T-S1e for the native core: with the gate switched off by the test hook (pt_test_switch) every filter-derived output of every track is bit-identical
  to the run with the gate on; where the gate on publishes a rectangle it is the same rectangle, where it withholds it the gate-off run publishes one that
  lies beyond the threshold."""
  import ctypes as C
  if not hasattr(N.lib(), 'pt_test_switch'):
    pytest.skip('no test API')

  def run(gate_off):
    calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
    d = S.Drive(lambda cfg, cl: N.NativePodTracker(cfg, cl), calibs, duration=10.0, cars=[Gone(), S.Car(3.0, -3.2, 3.0, -14.0), S.Car(1.0, 3.2, -3.0, 14.0)])
    f = N.lib().pt_test_switch
    f.argtypes = [C.c_void_p, C.c_int, C.c_int]
    f.restype = C.c_int
    assert f(d.core._h, 0, int(gate_off)) == 1
    outs = []
    for k in range(60):
      if k == PLANT_CYCLE:
        assert plant('native', d.core, 1, 0.0, 160.0)
      outs.append(d.run(1)[-1])
    return outs
  on, off = run(False), run(True)
  n_withheld = n_same_rect = 0
  for a, b in zip(on, off, strict=True):
    assert [t.id for t in a.tracks] == [t.id for t in b.tracks]
    for ta, tb in zip(a.tracks, b.tracks, strict=True):
      assert np.array_equal(ta.point, tb.point) and np.array_equal(ta.point_cov, tb.point_cov) and ta.p_exist == tb.p_exist and ta.state == tb.state
      assert (ta.age, ta.hits, ta.miss, ta.n_meas, ta.seen_by) == (tb.age, tb.hits, tb.miss, tb.n_meas, tb.seen_by)
    for ra, rb in zip(a.debug['outs'], b.debug['outs'], strict=True):
      assert np.array_equal(ra['x'], rb['x']) and np.array_equal(ra['P2'], rb['P2']) and ra['p_exist'] == rb['p_exist']
      assert not rb['rect_withheld']
      if ra['rect_withheld']:
        n_withheld += 1
        assert rb['rect'] is not None and ra['rect'] is None and rb['gate'][0] > rb['gate'][1]
      else:
        assert (ra['rect'] is None) == (rb['rect'] is None)
        if ra['rect'] is not None:
          n_same_rect += 1
          assert np.array_equal(ra['rect'], rb['rect']) and np.array_equal(ra['rect_P'], rb['rect_P'])
  assert n_withheld >= 5 and n_same_rect > 100


# ------------------------------------------------------------------------------------------------ the margin report (used by the cross-core replay test)
class Margins:
  """collects, for every published track that owns a rectangle, the gate numbers (distance d, threshold thr) of both cores."""

  def __init__(self):
    self.n = self.n_withheld = 0
    self.min_margin = math.inf
    self.max_dd = self.max_dthr = 0.0
    self.differ = []
    self.min_margin_at = None

  def add(self, where, a, b):
    """a, b: the debug records of the same published track in the Python and the native core."""
    ga, gb = a.get('gate'), b.get('gate')
    assert (ga is None) == (gb is None), where
    if ga is None:
      return
    self.n += 1
    if a['rect_withheld'] != b['rect_withheld']:
      self.differ.append(where)
    self.n_withheld += int(bool(a['rect_withheld']))
    m = abs(ga[0] - ga[1])
    if m < self.min_margin:
      self.min_margin, self.min_margin_at = m, where
    self.max_dd = max(self.max_dd, abs(ga[0] - gb[0]))
    self.max_dthr = max(self.max_dthr, abs(ga[1] - gb[1]))

  def check(self):
    """no differing decision, and the between-core difference of both gate quantities at least 100 times smaller than the smallest margin."""
    assert not self.differ, self.differ[:5]
    assert self.n > 0
    assert 100.0 * max(self.max_dd, self.max_dthr) <= self.min_margin, self.text()

  def text(self):
    return (f'publish-time gate P: {self.n} decisions ({self.n_withheld} withheld), differing decisions between the cores {len(self.differ)}; smallest margin '
            f'|d - thr| = {self.min_margin:.3g} m at {self.min_margin_at}; largest between-core difference of d {self.max_dd:.3g} m, of thr {self.max_dthr:.3g} m '
            f'(ratio smallest margin / largest difference {self.min_margin / max(self.max_dd, self.max_dthr, 1e-300):.3g}; required >= 100)')


@pytest.mark.skipif(not NATIVE, reason='libpodtrack.so not built')
def test_gate_decisions_and_margins_agree_across_cores_on_traffic():
  """both cores through the same traffic scene (cars from 14 m ahead to 16 m behind, both sides, detections up to the edge of the cameras' range,
  keypoint-noise-free so the far fits are as ill-conditioned as the scene makes them), a rectangle planted at 3.9 m / 4.1 m / 160 m from three
  different tracks: identical decisions, and the margin report."""
  calibs = {n: S.make_calib(n) for n in S.CAM_NAMES}
  cars = S.traffic(40.0)
  runs = {}
  for core in ('python', 'native'):
    d = S.Drive(lambda cfg, cl, c=core: make_core(c, cfg, cl), calibs, duration=40.0, cars=cars)
    outs = []
    planted = []
    for k in range(400):
      # the cameras are blocked for 7 cycles around a planting (the tracks coast: the tie of K2 is done at the first miss, a detection would pull
      # the planted rectangle back before it is published)
      d.blocked = set(S.CAM_NAMES) if any(p - 3 <= k <= p + 3 for p in (150, 250, 330)) else set()
      if k in (150, 250, 330):
        near = min((t for t in outs[-1].tracks if t.has_rect), key=lambda t: math.hypot(t.point[0], t.point[1]))   # range < 13 m: threshold 4 m
        assert math.hypot(near.point[0], near.point[1]) < 13.0
        dy = {150: 3.9, 250: 4.1, 330: 160.0}[k]
        planted.append(plant(core, d.core, near.id, 0.0, dy))
      outs.append(d.run(1)[-1])
    assert planted == [True, True, True]
    runs[core] = outs
  m = Margins()
  for k, (a, b) in enumerate(zip(runs['python'], runs['native'], strict=True)):
    assert [o['id'] for o in a.debug['outs']] == [o['id'] for o in b.debug['outs']], k
    for ra, rb in zip(a.debug['outs'], b.debug['outs'], strict=True):
      assert ra['rect_withheld'] == rb['rect_withheld'] and (ra['rect'] is None) == (rb['rect'] is None), (k, ra['id'])
      m.add((k, ra['id']), ra, rb)
  print(m.text())
  assert m.n > 300 and m.n_withheld >= 3
  m.check()


# ------------------------------------------------------------------------------------------------ daemon flag
def test_daemon_sets_flag_bit_3_for_a_withheld_rectangle():
  from openpilot.starpilot.sidepod.tests.test_podtrackd_util import MS, T0, new_daemon      # needs cereal: not part of the tracker-only archive
  d = new_daemon()
  m = d.build(T0 + 10_000 * MS)

  def tr(i, x, y, point, withheld=False):
    return SimpleNamespace(id=i, class_probs={0: 1.0}, p_exist=0.9, x=x, y=y, heading=0.0, length=4.5, width=1.8, speed=5.0, cov=np.eye(3),
                           point_cov=np.eye(4), point=np.array(point, float), nearest=(x, y), state="confirmed", cls=0, age=10, seen_by=("l0",),
                           rect_withheld=withheld)
  out = SimpleNamespace(tracks=[tr(1, -1.0, 2.8, (-1.0, 2.8, 0.0, 0.0)),                     # consistent
                                tr(2, -1.0, 2.8, (-1.0, 2.8, 0.0, 0.0), withheld=True),        # published from the point state, its rectangle withheld
                                tr(3, -1.0, 4.5, (-1.0, 2.8, 0.0, 0.0))])                      # 1.7 m: inside max(2 m, 15 %)
  d._fill_tracks(m.podTracks, out)
  assert [int(t.flags) >> 3 & 1 for t in m.podTracks.tracks] == [0, 1, 0]
