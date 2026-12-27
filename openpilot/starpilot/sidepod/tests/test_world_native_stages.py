"""The real C++ of packages W1 (front end), W2 (motion and shape) and W3 (zone and edge) run through the parity harness (world_state, world_compare),
before the tracker code around it (W4 / W5) exists:

  stage tests   the reference's state is loaded into the native tracker, ONE package's code runs on both (pt_test_world_state_part), the states are
                compared; a difference is named with its step, stage and field (WS.Difference)
  whole runs    a reference tracker whose leaf functions are the native ones, against the untouched reference (world_compare): zone answers equal,
                the same tracks, positions within 5 cm; a fault put into a native result gives the first-difference report

Every scene is the made-up one of world_scenes."""
import ctypes as C
import dataclasses
import math
from collections import Counter
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import test_world_native_filters as W2
from openpilot.starpilot.sidepod.tests import test_world_native_front as W1
from openpilot.starpilot.sidepod.tests import test_world_native_zone as W3
from openpilot.starpilot.sidepod.tests import world_compare as WC
from openpilot.starpilot.sidepod.tests import world_scenes as S
from openpilot.starpilot.sidepod.tests import world_state as WS
from openpilot.starpilot.sidepod.tests.native_api import needs_test_api
from openpilot.starpilot.sidepod.track import measure as ME
from openpilot.starpilot.sidepod.track.world import WorldTracker, filters, shape, wiring, zone
from openpilot.starpilot.sidepod.track.world import tracker as T
from openpilot.starpilot.sidepod.track.world.adapter import PodFrontEnd
from openpilot.starpilot.sidepod.track.world.config import WorldConfig
from openpilot.starpilot.sidepod.track.world.edge import NearEdge
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules

pytestmark = needs_test_api("pt_test_world_state_part", "pt_test_world_front_new", "pt_test_world_filters_update", "pt_test_world_zone_overlap")

SCENE_NAMES = ["on_body", "edge", "right_pod", "both_pods"]


@pytest.fixture(autouse=True, params=list(WS.PRESETS))
def preset(request, monkeypatch):
  """every test of this file with every rule off and with the strict set."""
  return WS.use_rules(monkeypatch, request.param)


# ---------------------------------------------------------------- stage tests: state load, one package's code, state compare
def copy_of(trk):
  return WS.restore(WS.state_of(trk), trk.zone_cfg, trk.cfg, trk.sides, trk.meas_cfg)


def check_part(part, trk, nat, pic, work, args, reference, step, reason=None):
  """`trk` (a copy, it advances by `reference`) -> native; part on both; compare."""
  nat.set(WS.state_of(trk))
  nat.picture(pic, None, reason)
  nat.set_work(WS.work_state(work))
  native_ok = nat.part(part, args)
  reference()
  if native_ok and WS.close(WS.flat(WS.state_of(trk)), nat.get_flat(), 1e-9):
    return
  d = WS.differences(WS.state_of(trk), nat.get(), 1e-9)
  if not native_ok:
    d.insert(0, ("failed", False, True))
  if d:
    raise WS.Difference(part, d, step)


def run_stages(name, parts, predict_off=0.0):
  """the reference runs a scene; at its place in the frame order every part in `parts` is checked against it.  -> counts."""
  head, _ = S.scene(name)
  items, _ = S.pictures(S.scene(name))
  trk = WorldTracker(S.zone_of(head), None, tuple(head["calibration"]), rules=ZoneRules.as_ported())
  nat = WS.NativeWorld(S.zone_of(head), None, trk.sides)
  seen, step = Counter(), 0
  for item in items:
    if item[0] != "picture":
      if item[0] == "reset":
        trk.reset()
      else:
        getattr(trk, item[0])(*item[1:])
      continue
    pic, w = item[1], WS.new_work()
    step += 1
    if not WS.py_stage(trk, "time_guard", pic, w):
      continue
    if "predict" in parts and trk.t is not None and pic.t > trk.t and trk.tracks:
      c, dt = copy_of(trk), pic.t - trk.t
      check_part("predict", c, nat, pic, WS.new_work(), [dt + predict_off], lambda c=c, dt=dt: [filters.predict(k, dt, c.cfg) for k in c.tracks], step)
      seen["predict"] += len(trk.tracks)
    for stage in WS.FRAME_ORDER:
      if w.lag and stage in WS.NOT_ON_LATE:
        continue
      if stage == "update" and "motion" in parts and w.pairs:
        c = copy_of(trk)
        by_id = {k.id: k for k in c.tracks}

        def motion(c=c, by_id=by_id, w=w):
          for k, b in w.pairs:
            k = by_id[k.id]
            i_stand, i_move = c._innov(k, b, w.O, w.lag)
            filters.update(k.xS, k.PS, i_stand, c.cfg.gate)
            filters.update(k.xM, k.PM, i_move, c.cfg.gate)
            shape.update(k, b, w.O, w.psi, c.cfg, None)
        check_part("motion", c, nat, pic, w, [], motion, step)
        seen["motion"] += len(w.pairs)
      if stage == "zones" and "zones" in parts:
        check_zones(trk, nat, pic, w, step, seen)
      else:
        WS.py_stage(trk, stage, pic, w)
  return seen


def check_zones(trk, nat, pic, w, step, seen):
  """W3 on the reference's state just before its zone stage; the reference's own stage must then give the same answers."""
  az, rng = list(pic.rays[0]), list(pic.rays[1])
  for b in w.boxes:                               # the box rays tracker._zones adds (package 5)
    if b.own == T.CLEAR and b.score >= trk.cfg.cell_box_score and b.pok.all():
      a = np.unwrap(b.paz - pic.pose[2])
      for x in np.linspace(a.min(), a.max(), max(1, int(math.ceil((a.max() - a.min()) / trk.cfg.ray_box_step - 1e-9))) + 1):
        az.append(x)
        rng.append(float(b.pR.min()))
  full = dataclasses.replace(pic, rays=(np.array(az), np.array(rng)))
  c = copy_of(trk)
  tracks = c._zone_tracks(c.pose)
  args = [len(tracks)]
  for k in tracks:
    args += [k.id, k.cls, k.x, k.y, k.heading, k.length, k.width, *np.asarray(k.cov, float).ravel(), k.age, k.p_exist, k.t_body, k.both]

  def reference():
    for side in c.sides:
      e = (pic.edges or {}).get(side)
      if not hasattr(e, "valid"):
        e = c.edge_filters[side].update(c.t) if e is None else c.edge_filters[side].update(c.t, *e)
      c.edges[side] = e
      c.zones[side].add_view(c.t, pic.origin, az, rng, pic.cam)
      c.answers[side] = c.zones[side].step(c.t, tracks, c.edges[side], c.reason.get(side))
  check_part("zones", c, nat, full, w, args, reference, step, c.reason)
  WS.py_stage(trk, "zones", pic, w)
  assert c.answers == trk.answers, step           # the part is the reference's own zone stage
  for a in trk.answers.values():
    seen[a.state] += 1


@pytest.mark.parametrize("name", SCENE_NAMES)
def test_w2_motion_and_shape_on_injected_states(name, preset):
  seen = run_stages(name, ("predict", "motion"))
  assert seen["predict"] > 50 and seen["motion"] > 50, seen


@pytest.mark.parametrize("name", SCENE_NAMES)
def test_w3_zone_answers_on_injected_states(name, preset):
  if preset != ZoneRules.as_ported():
    pytest.skip("the leaf part is add_view + step without tentative tracks and box counts; the whole zone stage runs in the step and life files")
  seen = run_stages(name, ("zones",))
  assert seen["free"] > 0 and seen["occupied"] > 0, seen


def test_w2_a_difference_is_named_with_step_stage_and_field():
  with pytest.raises(WS.Difference) as e:
    run_stages("on_body", ("predict",), predict_off=0.01)          # the native side predicts 10 ms too far
  assert e.value.stage == "predict" and e.value.step > 0 and "tracks[id=" in e.value.diffs[0][0], e.value
  assert f"step {e.value.step}, stage predict" in str(e.value)


def test_shared_row_equals_reference():
  """World::row (written at integration, used by packages 4 and 5): the neighbours' axis while we stand still."""
  seen = Counter()
  for name in ("parked_row", "stop_and_go"):
    head, _ = S.scene(name)
    items, _ = S.pictures(S.scene(name))
    trk = WorldTracker(S.zone_of(head), None, tuple(head["calibration"]), rules=WS.RULES)
    nat = WS.NativeWorld(S.zone_of(head), None, trk.sides)
    for n, item in enumerate(items):
      if item[0] != "picture":
        getattr(trk, item[0])(*item[1:])
        continue
      trk.frame(item[1])
      if n % 4 or not trk.tracks:
        continue
      nat.set(WS.state_of(trk))
      for k in trk.tracks:
        want, got = trk._row(k), nat.row(k.id)
        assert (want is None) == (got is None) and (want is None or abs(want - got) <= 1e-9), (name, n, k.id, want, got)
        seen[want is not None] += 1
  assert seen[True] > 10 and seen[False] > 10, seen


@pytest.mark.parametrize("name", SCENE_NAMES)
def test_shared_helpers_equal_reference(name):
  """find, zone_track and near_zone (written at integration, used by packages 4 and 5) on the reference's states along a scene."""
  head, _ = S.scene(name)
  items, _ = S.pictures(S.scene(name))
  trk = WorldTracker(S.zone_of(head), None, tuple(head["calibration"]), rules=WS.RULES)
  nat = WS.NativeWorld(S.zone_of(head), None, trk.sides)
  seen = Counter()
  for n, item in enumerate(items):
    if item[0] != "picture":
      getattr(trk, item[0])(*item[1:])
      continue
    trk.frame(item[1])
    if n % 5 or not trk.tracks:
      continue
    nat.set(WS.state_of(trk))
    for k in trk.tracks:
      for age, ahead in ((0.0, 0.0), (0.4, 0.2)):
        z = trk._zone_track(k, trk.pose, age, ahead)
        want = [z.id, z.cls, z.x, z.y, z.heading, z.length, z.width, *np.asarray(z.cov, float).ravel(), z.age, z.p_exist, z.t_body, z.both]
        near, got = nat.near(k.id, age, ahead)
        assert not WS.differences([float(v) for v in want], got.tolist(), 1e-9, "zone_track"), (n, k.id)
        assert near == trk._near_zone(k), (n, k.id)
        seen[near] += 1
  assert seen[True] > 20 and seen[False] > 20, seen


# ---------------------------------------------------------------- whole runs: the native leaves inside the reference tracker
def records(name, pipe=None):
  return list(WC.run(S.scene(name), pipe or wiring.WorldPipe(rules=WS.RULES)))


def meas_of(got):
  """the native BoxMeas struct -> measure.BoxMeas."""
  has = bool(got.has_az)
  m = ME.BoxMeas(got.cls, got.score, got.own, np.array(got.origin[:]), got.lens_h, got.az if has else None, got.lr if has else None,
                 got.s_az if has else None, got.s_lr if has else None, got.s_b if has else None, bool(got.from_corners), np.array(got.pt_az[:]),
                 np.array(got.pt_R[:]), np.array(got.pt_th[:]), np.array(got.pt_ok[:], bool), np.array(got.pt_cut[:], bool))
  m.native = got
  return m


def patch_front(monkeypatch, seen, az_off=0.0):
  class NativeFront(PodFrontEnd):
    def __init__(self, models, zone_cfg, outlines, side, cfg=None, world_cfg=None, rules=None):
      super().__init__(models, zone_cfg, outlines, side, cfg, world_cfg, rules)
      self.nat = [None if m is None else W1.Nat(m, outlines.view(side, view), side, k, zone_cfg)
                  for k, (view, m) in enumerate(zip(("front", "rear"), self.models, strict=True))]
      self.views = [None if n is None else (lambda az, r, n=n: W1.api().view_pd(n.h, az, r, None)) for n in self.nat]
      # a second handle of each camera for the count of withheld boxes: it sees the same pictures, so its own-car memory stays the same
      self.again = [None if m is None else W1.Nat(m, outlines.view(side, view), side, k, zone_cfg)
                    for k, (view, m) in enumerate(zip(("front", "rear"), self.models, strict=True))]

    def boxes(self, k, t, detections, speed, yaw_rate):
      dets = (W1.PwDet * len(detections))(*[W1.det(*d) for d in detections])
      out = (W1.Meas * 64)()
      n = W1.api().boxes(self.nat[k].h, t, dets, len(detections), None, out)
      self.withheld[k] = W1.api().withheld(self.again[k].h, t, dets, len(detections), None, self.rules.withheld_score)
      seen["boxes"] += n
      made = [meas_of(W1.Meas.from_buffer_copy(out[i])) for i in range(n)]
      for m in made:
        if m.az is not None:
          m.az += az_off
      return made

    def rays(self, k, lines):
      az, rng = self.nat[k].line_rays([(np.asarray(u, float), np.asarray(v, float)) for u, v in lines])
      seen["rays"] += len(az)
      return az, rng

    def placer(self, m, heading, length, width):
      out = W1.Meas()
      seen["placed"] += 1
      return meas_of(out) if W1.api().corners(C.byref(m.native), heading, length, width, None, C.byref(out)) else None

  monkeypatch.setattr(wiring, "PodFrontEnd", NativeFront)


def patch_filters(monkeypatch, seen):
  def predict(k, dt, cfg):
    seen["predict"] += 1
    W2.c_predict(k, dt)

  def forget_bias(k, keep, sb):
    W2.c_forget(k, keep, sb)

  def innovation(x, P, ib, az, lr, sa, sr, O, lag=0.0):
    return SimpleNamespace(meas=(az, lr, sa, sr, O, lag), **W2.c_innovation(x, P, az, lr, sa, sr, O, lag))

  def update(x, P, n, gate):
    seen["update"] += 1
    x[:], P[:] = W2.c_update(x, P, *n.meas, gate)

  def update_scalar(x, P, i, y, var, outlier):
    r, x[:], P[:] = W2.c_scalar(x, P, i, y, var, outlier)
    return r

  def shape_init(k, psi):
    k.hist, (k.L, k.vL, k.W, k.vW, k.h), k.n_shape = W2.c_shape_init(k.cls, psi)

  def shape_update(k, box, O, psi, cfg, row_heading=None):
    seen["shape"] += 1
    W2.c_shape_update(k, box, O, psi, row_heading)

  for name, f in (("start_states", lambda O, az, R, sa, sr, sb, psi, cfg: W2.c_start(O, az, R, sa, sr, sb, psi)), ("predict", predict),
                  ("forget_bias", forget_bias), ("innovation", innovation), ("update", update), ("update_scalar", update_scalar)):
    monkeypatch.setattr(filters, name, f)
  for name, f in (("init", shape_init), ("update", shape_update), ("keep_off_ego", W2.c_keep),
                  ("overlap", lambda pa, ha, La, Wa, pb, hb, Lb, Wb: W2.c_overlap([*pa, ha, La, Wa], [*pb, hb, Lb, Wb]))):
    monkeypatch.setattr(shape, name, f)


def patch_zone(monkeypatch, seen):
  values = W3.cfg_values(WorldConfig())

  def overlap_p(tk, cfg_zone, side):
    seen["overlap"] += 1
    ids, cls, vals = W3.track_arrays([tk])
    return W3.native("overlap")(ids, cls, vals, W3.zone_values(cfg_zone), side)

  def seen_through(points, origin, az, rng, cfg):
    seen["seen_through"] += 1
    bits = W3.native("seen_through")(W3.arr(W3.D, np.ravel(points)), W3.arr(W3.D, origin), len(az), W3.arr(W3.D, az), W3.arr(W3.D, rng), values)
    return np.array([bits >> i & 1 for i in range(len(points))], bool)

  monkeypatch.setattr(zone, "overlap_p", overlap_p)
  monkeypatch.setattr(T, "overlap_p", overlap_p)
  monkeypatch.setattr(zone, "seen_through", seen_through)


@pytest.mark.parametrize("name", SCENE_NAMES)
def test_w1_native_pictures_equal_the_reference_pictures(name, monkeypatch):
  want, _ = S.pictures(S.scene(name))
  seen = Counter()
  patch_front(monkeypatch, seen)
  got, _ = S.pictures(S.scene(name))
  assert [x[0] for x in want] == [x[0] for x in got]
  for step, (a, b) in enumerate(zip(want, got, strict=True)):
    if a[0] == "picture":
      d = WS.differences(WS.flat_picture(a[1], 0).tolist(), WS.flat_picture(b[1], 0).tolist(), 1e-9, "picture")
      assert not d, WS.Difference("front end", d, step)
  assert seen["boxes"] > 50 and seen["rays"] > 1000, seen


@pytest.mark.parametrize("patch,counted", [(patch_front, "boxes"), (patch_filters, "update"), (patch_zone, "seen_through")], ids=["w1", "w2", "w3"])
@pytest.mark.parametrize("name", ["on_body", "both_pods"])
def test_whole_run_with_native_leaves(name, patch, counted, monkeypatch):
  want = records(name)
  seen = Counter()
  patch(monkeypatch, seen)
  report = WC.compare(want, records(name), "exact")
  assert report.ok and report.worst <= WC.POS_TOL and "occupied" in report.states, str(report)
  assert seen[counted] > 100, seen


def test_w1_a_fault_in_a_native_result_gives_the_first_difference(monkeypatch):
  want = records("on_body")
  patch_front(monkeypatch, Counter(), az_off=0.02)                # about 12 cm at 6 m
  report = WC.compare(want, records("on_body"), "recording")
  assert not report.ok and report.first[2] == "tracks" and "position of track" in report.first[3], str(report)
  assert f"first difference: step {report.first[0]}" in str(report)
