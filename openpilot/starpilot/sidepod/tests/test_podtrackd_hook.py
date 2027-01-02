"""The lane-change hook: the pod can only ADD a block; preference off is bit-identical to the unmodified function."""
# ruff: noqa: C408
import itertools
import random
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
from openpilot.starpilot.sidepod import blindspot, calsnap, podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U

NOW = 5_000_000_000_000
ZONES = ("free", "occupied", "unknown", "stale", "absent")


def car(**changes):
  values = {"vEgo": 30 * CV.MPH_TO_MS, "leftBlinker": False, "rightBlinker": False, "steeringPressed": False, "steeringTorque": 0.0,
            "leftBlindspot": False, "rightBlindspot": False}
  values.update(changes)
  return SimpleNamespace(**values)


class FakeSM:
  def __init__(self, left, right, age_ns, measured=True, now=NOW):
    stamp = blindspot.boot_ns()                  # a current verdict time, as podtrackd states it for a `free` / `occupied`
    zone = lambda state: SimpleNamespace(state=state, calibrationMeasured=measured, verdictTimeNs=stamp, sight="alive")   # noqa: E731
    self.data = {"podTracks": SimpleNamespace(left=zone(left), right=zone(right))}
    self.logMonoTime = {"podTracks": 0 if age_ns is None else now - age_ns}

  def __getitem__(self, k):
    return self.data[k]


def sm_for(zone_left, zone_right):
  """zone: free / occupied / unknown (fresh message), stale (message 400 ms old, occupied), absent (no message at all)."""
  def one(z):
    return "occupied" if z == "stale" else ("unknown" if z == "absent" else z)
  if zone_left == "absent" and zone_right == "absent":
    return FakeSM("unknown", "unknown", None)
  age = 400_000_000 if "stale" in (zone_left, zone_right) else 20_000_000
  return FakeSM(one(zone_left), one(zone_right), age)


def attempt(direction_left, car_flag, pod):
  """one lane-change attempt with the driver's torque applied in preLaneChange; -> (blocked, helper state tuple)."""
  h = DesireHelper(LaneChangePolicy())
  flags = {"leftBlinker": direction_left, "rightBlinker": not direction_left,
           ("leftBlindspot" if direction_left else "rightBlindspot"): car_flag}
  h.update(car(**flags), True, 1.0, pod_blindspot=pod)
  assert h.lane_change_state == log.LaneChangeState.preLaneChange
  torque = 1.0 if direction_left else -1.0
  h.update(car(**flags, steeringPressed=True, steeringTorque=torque), True, 1.0, pod_blindspot=pod)
  return h.lane_change_state != log.LaneChangeState.laneChangeStarting, (h.lane_change_state, h.lane_change_direction, h.desire, h.auto_status)


AUTO = LaneChangePolicy(auto_lane_change=True, auto_delay_s=0.1)


def attempt_auto(direction_left, car_flag, pod):
  """one AUTOMATIC lane change: blinker on, never any steering torque; -> (blocked, helper state tuple)."""
  h = DesireHelper(AUTO)
  flags = {"leftBlinker": direction_left, "rightBlinker": not direction_left,
           ("leftBlindspot" if direction_left else "rightBlindspot"): car_flag}
  for _ in range(10):
    h.update(car(**flags), True, 1.0, pod_blindspot=pod, engaged=True, auto_evidence=True)
    if h.lane_change_state == log.LaneChangeState.laneChangeStarting:
      break
  return h.lane_change_state != log.LaneChangeState.laneChangeStarting, (h.lane_change_state, h.lane_change_direction, h.desire, h.auto_status)


def test_truth_table_pod_never_less_restrictive_and_off_is_identical():
  for direction_left, car_flag, zl, zr, pref in itertools.product((True, False), (False, True), ZONES, ZONES, (False, True)):
    pb = blindspot.PodBlindspot(None, read=lambda _p, pref=pref: pref)
    pod = pb.sample(sm_for(zl, zr), NOW)
    without_blocked, without_state = attempt(direction_left, car_flag, None)
    with_blocked, with_state = attempt(direction_left, car_flag, pod)
    case = (direction_left, car_flag, zl, zr, pref)
    assert (not without_blocked) or with_blocked, case                       # never less restrictive
    assert without_blocked == car_flag, case                                 # the car's own flag decides without the pod
    if not pref:
      assert pod is None and with_state == without_state, case              # preference off: identical, not just equivalent
    else:
      side_zone = zl if direction_left else zr
      fresh = "stale" not in (zl, zr)                       # one stale flag makes the whole message stale
      message = not (zl == "absent" and zr == "absent")
      seen = fresh and message and side_zone == "occupied"
      assert with_blocked == (car_flag or seen), case                       # the driver's own steering: only a seen car blocks
      expected = car_flag or not (fresh and message) or side_zone in ("occupied", "unknown", "absent")   # automatic: only a current `free` allows
      assert attempt_auto(direction_left, car_flag, pod)[0] == expected, case
      assert pod is not None


def test_free_adds_no_block_unknown_blocks_without_claiming_a_car():
  pb = blindspot.PodBlindspot(None, read=lambda _p: True)
  for z in ("stale", "absent"):                                   # nothing usable has ever arrived: neither side is known to be free
    assert pb.sample(sm_for(z, z), NOW) == (blindspot.NO_VIEW, blindspot.NO_VIEW)
  assert pb.sample(sm_for("free", "free"), NOW) == (False, False)
  assert pb.sample(sm_for("unknown", "free"), NOW) == (blindspot.NO_VIEW, False)
  assert pb.sample(sm_for("occupied", "free"), NOW) == (True, False)
  assert pb.sample(sm_for("free", "occupied"), NOW) == (False, True)
  # the pod says free while the car says blocked: still blocked
  assert attempt(True, True, (False, False))[0]


def test_freshness_boundary_is_300ms():
  pb = blindspot.PodBlindspot(None, read=lambda _p: True)
  assert pb.sample(FakeSM("occupied", "free", 299_000_000), NOW) == (True, False)
  nv = blindspot.NO_VIEW                                  # not usable: every side that was measured stays blocked
  assert pb.sample(FakeSM("occupied", "free", 301_000_000), NOW) == (nv, nv)
  assert pb.sample(FakeSM("occupied", "free", None), NOW) == (nv, nv)
  assert pb.sample(FakeSM("occupied", "free", -400_000_000), NOW) == (nv, nv)      # a timestamp from the future is not fresh


def test_preference_is_cached_and_an_unknown_preference_holds():
  calls = []

  def read(_p):
    calls.append(1)
    return True
  pb = blindspot.PodBlindspot(None, read=read)
  sm = sm_for("occupied", "free")
  pb.sample(sm, NOW)
  pb.sample(sm, NOW + 500_000_000)
  assert len(calls) == 1
  pb.sample(sm, NOW + 1_100_000_000)
  assert len(calls) == 2

  def boom(_p):
    raise OSError("x")
  assert blindspot.PodBlindspot(None, read=boom).sample(sm_for("free", "free"), NOW + 10_000_000_000) == (blindspot.NO_VIEW, blindspot.NO_VIEW)


def test_default_preference_is_off(tmp_path):
  from openpilot.starpilot.sidepod import preferences

  class P:
    def get_param_path(self, key):
      return str(tmp_path / "missing")
  assert preferences.block_lane_change(P()) is False


def test_random_sequences_with_hook_off_are_bit_identical_to_the_unhooked_call():
  rng = random.Random(7)
  for _ in range(40):
    policy = LaneChangePolicy(auto_lane_change=rng.random() < 0.5, auto_delay_s=0.3)
    a, b, c = DesireHelper(policy), DesireHelper(policy), DesireHelper(policy)
    for _ in range(80):
      cs = car(leftBlinker=rng.random() < 0.5, rightBlinker=rng.random() < 0.2, leftBlindspot=rng.random() < 0.3,
               rightBlindspot=rng.random() < 0.3, steeringPressed=rng.random() < 0.5, steeringTorque=rng.choice((-1.0, 1.0)))
      kw = dict(auto_evidence=rng.random() < 0.7, engaged=rng.random() < 0.9)
      prob = rng.choice((0.0, 1.0, 0.01))
      a.update(cs, True, prob, **kw)
      b.update(cs, True, prob, pod_blindspot=None, **kw)
      c.update(cs, True, prob, pod_blindspot=(False, False), **kw)
      keys = ("lane_change_state", "lane_change_direction", "lane_change_timer", "pre_lane_change_timer", "desire", "auto_status", "prev_one_blinker")
      assert [getattr(a, k) for k in keys] == [getattr(b, k) for k in keys] == [getattr(c, k) for k in keys]


# ---------------------------------------------------------------- review findings
def test_unmeasured_calibration_can_neither_add_nor_remove_a_block():
  # M6: nominal / example calibrations are published for inspection, the hook ignores their zones (before: no such flag, they blocked)
  pb = blindspot.PodBlindspot(None, read=lambda _p: True)
  assert pb.sample(FakeSM("occupied", "occupied", 20_000_000, measured=False), NOW) == (False, False)
  assert pb.sample(FakeSM("occupied", "occupied", 20_000_000, measured=True), NOW) == (True, True)
  assert attempt(True, True, pb.sample(FakeSM("free", "free", 20_000_000, measured=False), NOW))[0]    # the car's own flag still blocks
  assert not attempt(True, False, pb.sample(FakeSM("occupied", "free", 20_000_000, measured=False), NOW))[0]
  # an old message without the field reads false: not measured
  assert blindspot.pod_zone_blocks(SimpleNamespace(left=SimpleNamespace(state="occupied"), right=SimpleNamespace(state="occupied")),
                                   NOW - 10_000_000, NOW) == (False, False)


def test_age_is_compared_on_the_clock_the_message_was_stamped_with():
  # M2a: cereal Python stamps logMonoTime with CLOCK_MONOTONIC; the boot clock is ahead of it (here by 5 s).  modeld passes mono_now_ns.
  boot_offset = 5_000_000_000
  mono_now = NOW
  boot_now = NOW + boot_offset
  pb = blindspot.PodBlindspot(None, read=lambda _p: True)
  sm = FakeSM("occupied", "free", 20_000_000, now=mono_now)          # a message stamped 20 ms ago on the monotonic clock
  assert pb.sample(sm, mono_now) == (True, False)
  assert blindspot.pod_zone_blocks(sm["podTracks"], sm.logMonoTime["podTracks"], boot_now) == (False, False)   # the boot clock would age every message


def _modeld_tree():
  import ast
  from pathlib import Path
  path = Path(__file__).parents[3] / "selfdrive" / "modeld" / "modeld.py"
  return ast.parse(path.read_text())


def test_modeld_passes_the_monotonic_now_to_the_hook():
  import ast
  # since dae3f7a80c modeld resolves the hook ONCE at init (`pod_blindspot_sample = pod_isolation.resolve("blindspot_sample", ...)`) and calls the
  # bound name in the frame; the property is unchanged: the one call passes (sm, mono_now_ns).  Old matcher: `pod_blindspot.sample(...)` -> new:
  # a call of the name `pod_blindspot_sample`, plus a check that this name is bound to the resolve of "blindspot_sample".
  tree = _modeld_tree()
  calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "pod_blindspot_sample"]
  assert len(calls) == 1 and isinstance(calls[0].args[1], ast.Name) and calls[0].args[1].id == "mono_now_ns"
  binds = [n for n in ast.walk(tree) if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "pod_blindspot_sample" for t in n.targets)]
  assert len(binds) == 1 and isinstance(binds[0].value, ast.Call) and binds[0].value.func.attr == "resolve" \
    and binds[0].value.args[0].value == "blindspot_sample"


def test_modeld_submaster_keeps_podtracks_out_of_alive_valid_and_frequency_checks():
  import ast
  subs = [n for n in ast.walk(_modeld_tree()) if isinstance(n, ast.Call) and getattr(n.func, "id", None) == "SubMaster"]
  assert len(subs) == 1
  call = subs[0]
  names = lambda node: {e.value for e in node.elts if isinstance(e, ast.Constant)}   # noqa: E731
  assert "podTracks" in names(call.args[0])
  kw = {k.arg: names(k.value) for k in call.keywords}
  for check in ("ignore_alive", "ignore_avg_freq", "ignore_valid"):
    assert "podTracks" in kw[check], check


def test_losing_the_pod_never_releases_a_block():
  """the hazard of 2026-12-24: a camera stopping beside a car turned `occupied` into `unknown`, and `unknown` released the block."""
  pb = blindspot.PodBlindspot(None, read=lambda _p: True)
  assert pb.sample(sm_for("occupied", "free"), NOW) == (True, False)
  for sm in (sm_for("unknown", "free"), sm_for("stale", "stale"), sm_for("absent", "absent")):   # frames stop; the daemon goes silent
    pod = pb.sample(sm, NOW)
    assert pod[0] and attempt_auto(True, False, pod)[0]
  boom = SimpleNamespace(logMonoTime={})                                   # a reader that raises
  assert pb.sample(boom, NOW)[0]
  assert pb.sample(sm_for("free", "free"), NOW) == (False, False)          # only a fresh `free` releases


def test_a_block_without_a_view_is_not_worded_as_a_car():
  for pod, status in (((True, False), "blindspotBlocked"), ((blindspot.NO_VIEW, False), "laneUnavailable")):
    blocked, state = attempt_auto(True, False, pod)
    assert blocked and state[3] == status
  assert attempt(True, False, (True, False))[0]                                           # a seen car stops the driver's change too
  blocked, state = attempt(True, False, (blindspot.NO_VIEW, False))                      # "Steer to confirm when safe" is true
  assert not blocked and state[3] == "manualRequired"
  assert attempt(True, True, (blindspot.NO_VIEW, False))[1][3] == "blindspotBlocked"      # the car's own flag sees a car


# ---------------------------------------------------------------- the real daemon + the real hook: pods that cannot see (review of 6d2469b165)
def _measured_daemon():
  return podtrackd.PodTrackDaemon(U.prefs(), lambda name, serial: U.example_calibration(serial, provenance="measured"), core_factory=U.fake_factory())


def _check_no_view(msg, t):
  sm = type("SM", (dict,), {})(podTracks=msg.podTracks)
  sm.logMonoTime = {"podTracks": t}
  pod = blindspot.PodBlindspot(None, read=lambda _p: True, boot_clock=lambda: None).sample(sm, t)
  assert str(msg.podTracks.left.state) == "unknown" and msg.podTracks.left.calibrationMeasured and pod[0] == blindspot.NO_VIEW
  assert attempt_auto(True, False, pod)[0]                  # no automatic change into a side nobody can see
  assert not attempt(True, False, pod)[0]                   # the driver's own steering still starts one, as without pods


def test_a_configured_pod_that_is_unplugged_leaves_the_drivers_change():
  d = _measured_daemon()
  for k in range(0, 60_000, 500):
    t = U.T0 + k * U.MS
    d.on_link_state(U.link_msg([]), t)
    d.on_car_state(U.car_msg(t), t)
    d.tick(t)
  _check_no_view(d.build(t), t)


@pytest.mark.parametrize("trusted_m", [0.0, 3.0, 5.0, 6.0])      # warm-up of the range; a suspect height (5 m) and a reduced mount (6 m) cap it
def test_a_range_below_the_zone_leaves_the_drivers_change(trusted_m):
  d = _measured_daemon()

  def records(now):
    out = {}
    for side, (serial, c) in d.file_cals.items():
      cams = {k: (tuple(np.asarray(m.rotation()).ravel()), trusted_m, 0) for k, m in c.cameras.items()}
      out[serial] = calsnap.PodRec(serial, "calibrated", side, True, 1, tuple(next(iter(c.cameras.values())).position), cams, now)
    return out

  def keep_alive(t):
    with d.lock:
      for r in d.pcal.values():
        object.__setattr__(r, "rx_ns", t)
  d.pcal = records(U.T0)
  d._rekey(U.T0)
  t = U.feed_stream(d, U.T0, U.T0 + 3000 * U.MS, on_tick=keep_alive)
  msg = d.build(t)
  assert str(msg.podTracks.left.reason) == "uncalibrated"
  _check_no_view(msg, t)


def test_a_publishing_fault_keeps_the_measured_flag_and_the_block():
  d = _measured_daemon()
  t = U.feed_stream(d, U.T0, U.T0 + 3000 * U.MS)
  assert d.build(t).podTracks.left.calibrationMeasured

  def boom(*_a):
    raise RuntimeError("x")
  d.build = boom
  msg = d.build_safe(t)
  assert str(msg.podTracks.left.reason) == "fault"
  _check_no_view(msg, t)


@pytest.mark.parametrize("reason", ["hidden", "occluded"])
def test_the_daemon_passes_the_zone_reasons_on(reason):
  class Hidden(U.FakeCore):
    def step(self, t, meas, ego):
      out = super().step(t, meas, ego)
      z = out.zones["left"]
      out.zones["left"] = type(z)("left", "unknown", 0.0, False, (), reason, "lane", False)
      return out
  d = U.new_daemon(core_factory=lambda config, calibs, which=None: (Hidden(config, calibs), "python"))
  t = U.feed_stream(d, U.T0, U.T0 + 3000 * U.MS)
  assert U.zone(d.build(t), "left") == ("occupied", reason)


def test_not_clear_stops_the_drivers_change_whatever_its_reason_and_not_functional_never_does():
  for reason in ("none", "hidden", "occluded", "noEvidence", "noView", "unconfirmed"):
    zone = SimpleNamespace(state="occupied", reason=reason, calibrationMeasured=True)
    assert blindspot.side_block(zone, None) is True and attempt(True, False, (True, False))[0], reason
  for reason in ("none", "stale", "disconnected", "uncalibrated", "warmup", "fault", "noView", "hidden", "unconfirmed"):
    zone = SimpleNamespace(state="unknown", reason=reason, calibrationMeasured=True)
    assert blindspot.side_block(zone, None) == blindspot.NO_VIEW, reason
    assert not attempt(True, False, (blindspot.NO_VIEW, False))[0], reason
  unmeasured = SimpleNamespace(state="occupied", reason="hidden", calibrationMeasured=False)
  assert blindspot.side_block(unmeasured, None) == blindspot.NO_VIEW        # not calibrated: not believed, so not a seen car


def side_zone(state, measured, reason):
  return SimpleNamespace(state=state, reason=reason, calibrationMeasured=measured)


@pytest.mark.parametrize("reason, blocks", [("uncalibrated", True), ("warmup", True), ("stale", True), ("none", True), ("disconnected", False)])
def test_an_uncalibrated_pod_holds_back_the_automatic_change_and_a_side_without_a_pod_does_not(reason, blocks):
  for state in ("free", "unknown", "occupied"):                 # an unmeasured zone is never believed, whatever it says
    side = blindspot.side_block(side_zone(state, False, reason), None)
    assert side == (blindspot.NO_VIEW if blocks else False), state
    assert attempt_auto(True, False, (side, False))[0] == blocks
    assert not attempt(True, False, (side, False))[0]           # the change the driver steers goes ahead
  off = blindspot.HookRules(uncalibrated_no_view=False)
  assert blindspot.side_block(side_zone("free", False, reason), None, off) is False


def hook_msg(left, right, age_ns=20_000_000):
  sm = FakeSM("unknown", "unknown", age_ns)
  sm.data["podTracks"] = SimpleNamespace(left=left, right=right)
  return sm


def test_one_uncalibrated_pod_and_no_pod_on_the_other_side():
  nv = blindspot.NO_VIEW
  none, uncal = side_zone("unknown", False, "disconnected"), side_zone("unknown", False, "uncalibrated")
  fault = side_zone("unknown", False, "fault")
  pb = blindspot.PodBlindspot(None, read=lambda _p: True)
  assert pb.sample(hook_msg(fault, fault), NOW) == (nv, nv)                  # a fault before anything is known: nothing is known to be free
  assert pb.sample(hook_msg(uncal, none), NOW) == (nv, False)
  assert pb.sample(hook_msg(fault, fault), NOW) == (nv, False)               # a dead daemon says `fault` for both sides: what was known stays
  assert pb.sample(hook_msg(uncal, none, 400_000_000), NOW) == (nv, False)   # a stale message too
  assert pb.sample(hook_msg(none, none), NOW) == (nv, False)                 # unplugged: the side that had a pod stays held
  assert pb.sample(hook_msg(fault, fault), NOW) == (nv, False)


def test_the_daemon_tells_an_uncalibrated_pod_from_no_pod():
  """the real message: a connected left pod without a calibration, no pod on the right."""
  d = podtrackd.PodTrackDaemon(U.prefs(right=None, calibrated=(False, False)), U.loader, core_factory=U.fake_factory())
  t = U.feed_stream(d, U.T0, U.T0 + 1000 * U.MS)
  m = d.build(t).podTracks
  assert [(str(z.reason), z.calibrationMeasured) for z in (m.left, m.right)] == [("uncalibrated", False), ("disconnected", False)]
  assert [blindspot.side_block(z, None) for z in (m.left, m.right)] == [blindspot.NO_VIEW, False]


def test_the_option_that_blocks_a_steered_change_on_unknown_is_off():
  zone, rules = side_zone("unknown", True, "noEvidence"), blindspot.HookRules(unknown_blocks_steered=True)
  assert blindspot.side_block(zone, None) == blindspot.NO_VIEW and blindspot.side_block(zone, None, rules) is True
  assert blindspot.side_block(SimpleNamespace(state="free", reason="none", calibrationMeasured=True, verdictTimeNs=1, sight="alive"), 1, rules) is False


# each of the two gates of the automatic change on its own (desire_helper.py)
def _auto_drive(h, pod, n):
  for _ in range(n):
    h.update(car(leftBlinker=True), True, 1.0, pod_blindspot=pod, engaged=True, auto_evidence=True)
  return h.lane_change_state


def test_the_delay_does_not_run_while_the_side_has_no_view():
  h = DesireHelper(LaneChangePolicy(auto_lane_change=True, auto_delay_s=1.0))
  assert _auto_drive(h, (blindspot.NO_VIEW, False), 60) == log.LaneChangeState.preLaneChange
  assert _auto_drive(h, (False, False), 2) == log.LaneChangeState.preLaneChange          # the view is back: the delay starts now
  assert _auto_drive(h, (False, False), 40) == log.LaneChangeState.laneChangeStarting


def test_a_zero_delay_does_not_start_into_a_side_with_no_view():
  h = DesireHelper(LaneChangePolicy(auto_lane_change=True, auto_delay_s=0.0))
  assert _auto_drive(h, (blindspot.NO_VIEW, False), 20) == log.LaneChangeState.preLaneChange
