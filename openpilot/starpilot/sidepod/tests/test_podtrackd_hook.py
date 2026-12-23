"""The lane-change hook: the pod can only ADD a block; preference off is bit-identical to the unmodified function."""
# ruff: noqa: C408
import itertools
import random
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
from openpilot.starpilot.sidepod import blindspot

NOW = 5_000_000_000_000
ZONES = ("free", "occupied", "unknown", "stale", "absent")


def car(**changes):
  values = {"vEgo": 30 * CV.MPH_TO_MS, "leftBlinker": False, "rightBlinker": False, "steeringPressed": False, "steeringTorque": 0.0,
            "leftBlindspot": False, "rightBlindspot": False}
  values.update(changes)
  return SimpleNamespace(**values)


class FakeSM:
  def __init__(self, left, right, age_ns, measured=True, now=NOW):
    zone = lambda state: SimpleNamespace(state=state, calibrationMeasured=measured)   # noqa: E731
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
      expected = car_flag or (fresh and message and side_zone in ("occupied", "unknown", "absent"))   # a measured side blocks unless it reads free
      assert with_blocked == expected, case
      assert pod is not None


def test_free_adds_no_block_unknown_blocks_without_claiming_a_car():
  pb = blindspot.PodBlindspot(None, read=lambda _p: True)
  for z in ("stale", "absent"):                                   # nothing usable has ever arrived: no block
    assert pb.sample(sm_for(z, z), NOW) == (False, False)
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


def test_preference_is_cached_and_failures_mean_off():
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
  assert blindspot.PodBlindspot(None, read=boom).sample(sm, NOW) is None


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
    assert pod[0] and attempt(True, False, pod)[0]
  boom = SimpleNamespace(logMonoTime={})                                   # a reader that raises
  assert pb.sample(boom, NOW)[0]
  assert pb.sample(sm_for("free", "free"), NOW) == (False, False)          # only a fresh `free` releases


def test_a_block_without_a_view_is_not_worded_as_a_car():
  for pod, status in (((True, False), "blindspotBlocked"), ((blindspot.NO_VIEW, False), "laneUnavailable")):
    blocked, state = attempt(True, False, pod)
    assert blocked and state[3] == status
  assert attempt(True, True, (blindspot.NO_VIEW, False))[1][3] == "blindspotBlocked"      # the car's own flag sees a car
