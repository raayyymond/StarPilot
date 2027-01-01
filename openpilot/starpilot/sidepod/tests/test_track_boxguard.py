"""The raw-box guard of the default tracker (zone.boxes_block, TrackerConfig.box_guard_n), both cores.

Vehicle boxes that reach into a side's zone keep it from reading `free`, whatever the tracks say.  It only ever turns `free` into `unknown`
(reason noEvidence).  The made-up scenes use a tracker that never confirms a track, so that the tracks say "empty" while the pictures show a car.

  rule     3 boxes of score 0.45 or more within 0.5 s, an outline 4.2 x 1.8 m around the ground point at least 0.3 m inside the zone
  paths    the cycle path, the per-frame path (with late frames, which are replayed), the delay-compensated snapshot
  parity   Python = native, guard on and off; with the guard off, or a zone the tracks already hold, nothing differs
"""
import pytest

from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import PodTracker, TrackerConfig
from openpilot.starpilot.sidepod.track import zone as ZN
from openpilot.starpilot.sidepod.track.tracker import Params

try:
  from openpilot.starpilot.sidepod.track import native as N
  N.lib()
  NATIVE = True
except ImportError:
  N, NATIVE = None, False

needs_native = pytest.mark.skipif(not NATIVE, reason='libpodtrack.so not built')
CORES = ['python', pytest.param('native', marks=needs_native)]
BEHIND = -5.0                       # x of a car beside our rear corner: the backward camera sees it
N_CYCLES = 22
WARM = 8                            # cycles after which warm-up and dwell are over


def config(guard=3, confirm=True):
  p = Params()
  if not confirm:
    p.N_CONFIRM = p.N_CONFIRM_VEH = 10000
  return TrackerConfig(params=p, box_guard_n=guard)


def make(core, cfg, calibs):
  return PodTracker(cfg, calibs) if core == 'python' else N.NativePodTracker(cfg, calibs)


CALIBS = {n: S.make_calib(n) for n in S.CAM_NAMES}


def drive(core, cfg, y=3.2, score=0.9, cls=0, x=BEHIND, monkey=None):
  real = S.render

  def render(*a):
    frames = real(*a)
    for f in frames:
      for d in f.detections:
        d.score, d.cls = score, cls
    return frames

  monkey.setattr(S, 'render', render)
  d = S.Drive(lambda c, cs: make(core, c, cs), CALIBS, cars=[S.Car(0.0, y, 0.0, x)], config=cfg)
  return [(o.zones['left'].state, o.zones['left'].unknown_reason, o.zones['right'].state) for o in d.run(N_CYCLES)]


@pytest.mark.parametrize('core', CORES)
def test_boxes_in_the_zone_keep_it_from_reading_free(core, monkeypatch):
  off = drive(core, config(guard=0, confirm=False), monkey=monkeypatch)
  assert all(s == 'free' for s, _, _ in off[WARM:])            # the tracks say nothing is there: the defect the guard is for
  on = drive(core, config(confirm=False), monkey=monkeypatch)
  assert all(s == 'unknown' and r == 'noEvidence' for s, r, _ in on[WARM:])
  assert [r for _, _, r in on] == [r for _, _, r in off]       # the other side is not concerned
  assert all(s != 'free' or o == 'free' for (s, _, _), (o, _, _) in zip(on, off, strict=True))


@pytest.mark.parametrize('core', CORES)
def test_it_lets_go_when_fewer_than_three_boxes_are_half_a_second_old(core):
  d = S.Drive(lambda c, cs: make(core, c, cs), CALIBS, cars=[S.Car(0.0, 3.2, 0.0, BEHIND)], config=config(confirm=False))
  d.events = {14: lambda d: d.cars.clear()}
  got = [o.zones['left'].state for o in d.run(N_CYCLES)]
  # the boxes of cycles 11, 12 and 13 are within 0.5 s at cycle 15 (t = 1.6 s); at cycle 16 the oldest is not
  assert got[WARM:16] == ['unknown'] * (16 - WARM) and got[16:] == ['free'] * (N_CYCLES - 16)


@pytest.mark.parametrize('core', CORES)
def test_the_guard_never_touches_occupied(core, monkeypatch):
  on, off = (drive(core, config(guard=g), monkey=monkeypatch) for g in (3, 0))
  assert on == off and any(s == 'occupied' for s, _, _ in on)


@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('kw,guarded', [(dict(score=0.46), True), (dict(score=0.44), False), (dict(cls=1), True), (dict(cls=3), False),
                                        (dict(y=4.5), True), (dict(y=4.7), False)])         # the zone ends at y 4.0: 0.4 m / 0.2 m inside
def test_which_boxes_count(core, kw, guarded, monkeypatch):
  got = drive(core, config(confirm=False), monkey=monkeypatch, **kw)
  assert all(s == ('unknown' if guarded else 'free') for s, _, _ in got[WARM:])


def test_the_rule_itself():
  z = ZN.ZoneConfig()                                            # x -5.6 .. 2.6, |y| 1.5 .. 4.0
  inside = [(1.0, -3.0, 2.5)] * 3
  assert ZN.boxes_block(inside, 1.0, z, 1, 3) and ZN.boxes_block(inside, 1.5, z, 1, 3)
  assert not ZN.boxes_block(inside[:2], 1.0, z, 1, 3)            # two are not enough
  assert not ZN.boxes_block(inside, 1.51, z, 1, 3)               # older than 0.5 s
  assert not ZN.boxes_block(inside, 0.9, z, 1, 3)                # from after the time asked about
  assert not ZN.boxes_block(inside, 1.0, z, -1, 3)               # the other side
  assert ZN.boxes_block([(1.0, -3.0, -2.5)] * 3, 1.0, z, -1, 3)
  assert not ZN.boxes_block(inside, 1.0, z, 1, 0)                # off
  for x, y, hit in ((-7.39, 2.5, True), (-7.41, 2.5, False), (4.39, 2.5, True), (4.41, 2.5, False),
                    (-3.0, 0.91, True), (-3.0, 0.89, False), (-3.0, 4.59, True), (-3.0, 4.61, False)):
    assert ZN.boxes_block([(1.0, x, y)] * 3, 1.0, z, 1, 3) is hit, (x, y)


N_EMPTY = 8                         # empty pictures that carry the tracker over its warm-up
T0 = (N_EMPTY + 1) * S.DT           # the time after the lead-in


def frame(cam, t):
  """the picture of camera `cam` at time t: the car stands relative to us, so it looks the same at every time."""
  f = next(f for f in S.render([S.Car(0.0, 3.2, 0.0, BEHIND)], CALIBS, lambda j: t, t) if f.cam == cam)
  f.t = t
  return f


def per_frame(core, cfg, arrivals, comp=False):
  """after the empty lead-in, feed `arrivals` [(camera, s after T0)] in this order -> [(late, state, reason, snapshot state)] of the left side."""
  tr = make(core, cfg, list(CALIBS.values()))
  for k in range(N_EMPTY + 8):
    tr.add_ego(S.ego_samples(k))
  now, rows = 0.0, []
  for n, (cam, t) in enumerate([('L1', (k + 1) * S.DT) for k in range(N_EMPTY)] + [(c, T0 + dt) for c, dt in arrivals]):
    f = frame(cam, t)
    if n < N_EMPTY:
      f.detections = []
    now = max(now, f.t + 0.005)
    r = tr.frame(f, now)
    assert r.accepted, r.reason
    if n < N_EMPTY:
      tr.tick(now)
      continue
    snap = None
    if comp:
      tr.set_out_ref(now + 0.01)
      snap = tr.snapshot().zones['left'].state
    rows.append((r.oos, r.zone.state, r.zone.unknown_reason, snap))
  return rows


@pytest.mark.parametrize('core', CORES)
def test_the_per_frame_path_and_its_compensated_snapshot(core):
  rows = per_frame(core, config(confirm=False), [('L1', 0.1 * k) for k in range(4)], comp=True)
  assert [s for _, s, _, _ in rows] == ['free', 'free', 'unknown', 'unknown'] and rows[2][2] == 'noEvidence'
  assert [s for _, _, _, s in rows] == ['free', 'free', 'unknown', 'unknown']


@pytest.mark.parametrize('core', CORES)
def test_a_replayed_late_frame_does_not_count_twice(core):
  """two boxes, then an older picture of the other camera: the state before them is restored and both are applied again.  Still two boxes."""
  rows = per_frame(core, config(confirm=False), [('L1', 0.02), ('L1', 0.04), ('L0', 0.01), ('L0', 0.05)])
  assert rows[2][0] is True                                      # the third arrival was out of sequence: the two boxes were replayed
  assert [s for _, s, _, _ in rows] == ['free', 'free', 'free', 'free']
  three = per_frame(core, config(confirm=False), [('L1', 0.02), ('L1', 0.04), ('L1', 0.06), ('L0', 0.01), ('L0', 0.07)])
  assert three[3][0] is True and three[4][1] == 'unknown'        # three boxes are still there after the replay


@needs_native
@pytest.mark.parametrize('guard', [3, 0])
@pytest.mark.parametrize('confirm', [True, False])
def test_the_cores_agree_on_traffic(guard, confirm):
  got = []
  for core in ('python', 'native'):
    d = S.Drive(lambda c, cs, core=core: make(core, c, cs), CALIBS, duration=12, config=config(guard, confirm))
    got.append([[(z.state, z.unknown_reason, tuple(z.occupying_ids)) for z in (o.zones['left'], o.zones['right'])] for o in d.run(120)])
  assert got[0] == got[1]
  if guard and not confirm:
    assert sum(s == 'unknown' and r == 'noEvidence' for row in got[0] for s, r, _ in row) > 20


# ---------------------------------------------------------------- when it acts in ordinary made-up scenes (tracks confirm as usual)
def scene(core, cfg, cars, monkey, keep=None, n=90):
  """-> per cycle (state, reason) of the left side.  keep(cycle, frames) -> the frames to feed."""
  real = S.render
  k = [0]

  def render(*a):
    frames = real(*a)
    for f in frames:
      for d in f.detections:
        d.score, d.cls = 0.9, 0
    out = frames if keep is None else keep(k[0], frames)
    k[0] += 1
    return out

  monkey.setattr(S, 'render', render)
  d = S.Drive(lambda c, cs: make(core, c, cs), CALIBS, cars=cars, config=cfg)
  got = [(o.zones['left'].state, o.zones['left'].unknown_reason) for o in d.run(n)]
  monkey.setattr(S, 'render', real)
  return got


@pytest.mark.parametrize('core', CORES)
@pytest.mark.parametrize('x0, v', [(-12.0, 3.0), (-12.0, 6.0), (14.0, -3.0), (14.0, -8.0)])
def test_a_car_passing_with_a_confirmed_track_is_left_alone(core, x0, v, monkeypatch):
  cars = [S.Car(0.0, 3.2, v, x0)]
  on, off = (scene(core, config(guard=g), cars, monkeypatch) for g in (3, 0))
  assert on == off and ('occupied', None) in on and on[-1] == ('free', None)


@pytest.mark.parametrize('core', CORES)
def test_a_car_whose_track_is_not_confirmed_yet_reads_unknown_then_occupied(core, monkeypatch):
  """a car appears beside us and its track takes 8 pictures to confirm."""
  def cfg(guard):
    c = config(guard)
    c.params.N_CONFIRM = c.params.N_CONFIRM_VEH = 8
    return c
  on, off = (scene(core, cfg(g), [S.Car(1.5, 3.2, 0.0, -3.0)], monkeypatch, n=40) for g in (3, 0))
  changed = [i for i, (a, b) in enumerate(zip(on, off, strict=True)) if a != b]
  assert changed and all(off[i][0] == 'free' and on[i] == ('unknown', 'noEvidence') for i in changed)
  assert on[-1][0] == 'occupied' and changed == list(range(changed[0], changed[-1] + 1)) and on[changed[-1] + 1][0] == 'occupied'


@pytest.mark.parametrize('core', CORES)
def test_single_stray_boxes_do_nothing(core, monkeypatch):
  """one box every third cycle: never three within half a second."""
  def every_third(k, frames):
    first = [f for f in frames if f.detections][:1] if k % 3 == 0 else []
    for f in frames:
      f.detections = f.detections[:1] if f in first else []
    return frames
  cars = [S.Car(0.0, 3.2, 0.0, BEHIND)]
  got = scene(core, config(confirm=False), cars, monkeypatch, keep=every_third, n=30)
  assert all(g == ('free', None) for g in got[WARM:])
  assert all(g[0] == 'unknown' for g in scene(core, config(confirm=False), cars, monkeypatch, n=30)[WARM:])     # the same boxes every cycle


@pytest.mark.parametrize('core', CORES)
def test_a_box_that_stays_at_the_zone_edge_without_a_track_keeps_the_side_unknown(core, monkeypatch):
  """the price of the rule, stated: boxes of something that never becomes a track, just outside the zone's outer edge (4.0 m), keep the side
  unknown for as long as they last.  Nothing ends it but the boxes ending."""
  got = scene(core, config(confirm=False), [S.Car(0.0, 4.4, 0.0, BEHIND)], monkeypatch, n=120)
  assert all(g == ('unknown', 'noEvidence') for g in got[WARM:])


# ---------------------------------------------------------------- the order against the daemon's own reasons
@pytest.mark.parametrize('which', [pytest.param('python'), pytest.param('auto', marks=needs_native)])
def test_the_daemons_reasons_come_before_the_guards(which, monkeypatch):
  from openpilot.starpilot.sidepod.tests import test_podtrackd_frame_comp as FC
  d, end = FC.stream(True, True, which=which)
  assert all(z.state == 'unknown' and z.guarded for z in d.output.zones.values())

  def published():
    m = d.build(end).podTracks
    return {(str(z.state), str(z.reason)) for z in (m.left, m.right)}

  assert published() == {('unknown', 'unconfirmed')}                                           # the daemon would have said `free`
  monkeypatch.setattr(d, '_withheld_block', lambda s: True)
  assert published() == {('unknown', 'occluded')}                                              # its own-car block
  monkeypatch.setattr(d, '_trust_gate', lambda s, state, *a: 'uncalibrated' if state == 'free' else None)
  assert published() == {('unknown', 'uncalibrated')}                                          # a range short of the zone
  monkeypatch.setattr(d, 'side_reason', lambda s, now: 'stale')
  assert published() == {('unknown', 'stale')}


@pytest.mark.parametrize('which', ['python', 'native'])
def test_a_restart_of_the_tracker_remembers_what_the_guard_held(which):
  """the new core has seen no picture: a zone the dropped one held by its boxes alone is remembered like a vanished road user."""
  from openpilot.starpilot.sidepod.tests import test_podtrackd_frame_comp as FC
  d, end = FC.stream(True, True, which=which)
  assert all(z.state == 'unknown' and z.guarded for z in d.output.zones.values()) and not d.carried_ns
  for s in ('left', 'right'):
    assert d._sight_gate(s, 'free', None, None, end, d.valid_ns)[1:] == ('free', None)              # the control: nothing remembered yet
  d._drop_core(clear_input=False)
  assert d.carried_ns == {'left': d.valid_ns, 'right': d.valid_ns}
  for s in ('left', 'right'):
    assert d._sight_gate(s, 'free', None, None, end, d.valid_ns)[1:] == ('unknown', 'noView')       # not `free` so soon after

