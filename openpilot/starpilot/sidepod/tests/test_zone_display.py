"""The blind-spot zone picture of one side: the mapping (DESIGN_DISPLAY 3.2) and the memory (3.3). All values made up."""
import itertools

import pytest

from openpilot.starpilot.sidepod import zone_display as Z
from openpilot.starpilot.sidepod.zone_display import ADVISORY, FREE, NONE, OCCUPIED, UNAVAILABLE

MS = 1_000_000
S = 1_000_000_000
T0 = 500 * S
FAST = 20.0


def intent(**kw):
  values = {"pod_known": True, "number_shown": False, "row": 19, "state": "free", "measured": True, "range_covers": True, "fresh": True}
  values.update(kw)
  return Z.base_intent(**values)


@pytest.mark.parametrize("kw,expected", [
  ({"pod_known": False, "state": "occupied", "fresh": False}, NONE),
  ({"number_shown": True, "state": "occupied"}, NONE),
  ({"fresh": False}, UNAVAILABLE),
  ({"fresh": False, "state": "occupied"}, UNAVAILABLE),
  ({"measured": False}, UNAVAILABLE),
  ({"measured": False, "state": "occupied"}, UNAVAILABLE),
  ({"state": "occupied"}, OCCUPIED),
  ({"state": "occupied", "range_covers": False}, OCCUPIED),
  ({}, FREE),
  ({"range_covers": False}, UNAVAILABLE),
  ({"state": "unknown"}, UNAVAILABLE),
  ({"state": "something new"}, UNAVAILABLE),
  ({"row": 99}, UNAVAILABLE),
  ({"row": 99, "state": "occupied"}, UNAVAILABLE),
])
def test_first_match_wins(kw, expected):
  assert intent(**kw) == expected


@pytest.mark.parametrize("row,state", itertools.product(range(1, 22), ["free", "occupied", "unknown"]))
def test_every_row_and_state(row, state):
  got = intent(row=row, state=state)
  if state == "free" and row in (14, 15, 16, 17, 19):
    assert got == FREE
  elif state == "occupied" and row in (9, 11, 12, 14, 15, 16, 17, 19, 20):
    assert got == OCCUPIED
  else:
    assert got == UNAVAILABLE


class Run:
  """Steps one memory 100 ms at a time; the defaults are a measured unknown on both sides at speed with no signal."""

  def __init__(self):
    self.memory, self.now = Z.ZoneMemory(), T0

  def step(self, left=UNAVAILABLE, right=UNAVAILABLE, signal=(False, False), speed=FAST, dt=100 * MS):
    self.now += dt
    out = self.memory.step({"left": left, "right": right}, signal, speed, self.now)
    return out["left"], out["right"]

  def seconds(self, t, **kw):
    """The pictures of every step over `t` seconds."""
    return [self.step(**kw) for _ in range(round(t * 10))]


def lefts(shown):
  return [left for left, _ in shown]


def test_bad_and_warning_appear_at_once_and_bad_goes_only_after_one_second_of_free():
  run = Run()
  assert run.step(left=FREE, right=FREE) == (NONE, NONE)
  assert run.step(right=FREE) == (UNAVAILABLE, NONE)
  assert lefts(run.seconds(1.0, left=FREE, right=FREE)) == [UNAVAILABLE] * 10
  assert run.step(left=FREE, right=FREE) == (NONE, NONE)
  assert run.step(left=OCCUPIED, right=FREE) == (OCCUPIED, NONE)
  assert run.step(left=FREE, right=FREE) == (NONE, NONE)               # a warning clears at once: the tracker holds it already


def test_unknown_and_free_alternating_is_steady_and_clears_one_second_after_the_last_unknown():
  run = Run()
  shown = [run.step(left=UNAVAILABLE if i % 2 == 0 else FREE)[0] for i in range(41)]
  assert shown == [UNAVAILABLE] * 41
  assert lefts(run.seconds(1.0, left=FREE)) == [UNAVAILABLE] * 10
  assert run.step(left=FREE)[0] == NONE


def test_a_warning_shows_on_the_same_step_during_the_hold_and_during_the_advisory():
  run = Run()
  run.step()
  assert run.step(left=FREE)[0] == UNAVAILABLE
  assert run.step(left=OCCUPIED)[0] == OCCUPIED
  run = Run()
  assert run.step(signal=(True, False))[0] == ADVISORY
  assert run.step(left=OCCUPIED, signal=(True, False))[0] == OCCUPIED


def test_no_pod_or_calibrating_clears_at_once():
  run = Run()
  assert run.step(signal=(True, False))[0] == ADVISORY
  assert run.step(left=NONE, signal=(True, False))[0] == NONE


def test_the_advisory_lasts_three_seconds_and_once_per_signal():
  run = Run()
  shown = lefts(run.seconds(10, signal=(True, False)))
  assert shown == [ADVISORY] * 30 + [UNAVAILABLE] * 70
  assert lefts(run.seconds(15, signal=(True, False))) == [UNAVAILABLE] * 150      # past 20 s, still the same activation


def test_sides_are_independent_and_mirrored():
  for side, signal in ((0, (True, False)), (1, (False, True))):
    run = Run()
    pictures = run.step(signal=signal)
    assert pictures[side] == ADVISORY and pictures[1 - side] == UNAVAILABLE


def test_flashing_keeps_one_activation_and_one_second_low_ends_it():
  run = Run()
  for i in range(20):                                                             # 2 s of flashing
    assert run.step(signal=(i % 6 < 3, False))[0] == ADVISORY
  assert lefts(run.seconds(1.0, signal=(False, False))).count(ADVISORY) >= 8
  assert run.step()[0] == UNAVAILABLE


def test_twenty_seconds_between_starts_and_a_refused_start_uses_up_the_activation():
  run = Run()
  assert run.step(signal=(True, False))[0] == ADVISORY
  run.seconds(5)
  assert set(lefts(run.seconds(3, signal=(True, False)))) == {UNAVAILABLE}        # second activation, 5 s after the first
  assert set(lefts(run.seconds(20, signal=(True, False)))) == {UNAVAILABLE}       # still that activation, now past 20 s
  run.seconds(2)
  assert run.step(signal=(True, False))[0] == ADVISORY


def test_a_new_signal_after_twenty_seconds_starts_again():
  run = Run()
  run.step(signal=(True, False))
  run.seconds(19.9)
  assert run.step(signal=(True, False))[0] == ADVISORY                            # exactly 20 s after the first start


def test_the_spacing_is_per_side():
  run = Run()
  assert run.step(signal=(True, False))[0] == ADVISORY
  run.seconds(5)
  assert run.step(signal=(False, True))[1] == ADVISORY


def test_hazards_never_start_it():
  run = Run()
  assert set(run.seconds(5, signal=(True, True))) == {(UNAVAILABLE, UNAVAILABLE)}


def test_speed():
  assert Z.ADVISORY_MIN_SPEED_MPS == 8.94
  run = Run()
  assert set(lefts(run.seconds(3, signal=(True, False), speed=8.9))) == {UNAVAILABLE}
  assert run.step(signal=(True, False), speed=8.94)[0] == ADVISORY                # not used up below the speed
  assert Run().step(signal=(True, False), speed=float("nan"))[0] == UNAVAILABLE


def test_without_car_state_no_advisory_but_the_tile_stays():
  run = Run()
  assert run.step(signal=(True, False), speed=None) == (UNAVAILABLE, UNAVAILABLE)
  assert run.step(signal=(True, False))[0] == ADVISORY
  assert run.step(signal=(True, False), speed=None)[0] == UNAVAILABLE             # ends a running one too


def test_a_zone_that_becomes_unavailable_under_a_signal_starts_it():
  run = Run()
  assert set(lefts(run.seconds(2, left=FREE, signal=(True, False)))) == {NONE}
  assert run.step(signal=(True, False))[0] == ADVISORY


def test_a_free_zone_ends_it_after_the_hold():
  run = Run()
  run.step(signal=(True, False))
  assert lefts(run.seconds(1.0, left=FREE, signal=(True, False))) == [ADVISORY] * 10
  assert run.step(left=FREE, signal=(True, False))[0] == NONE


@pytest.mark.parametrize("jump", [-1 * S, 2 * S + 1])
def test_clock_backwards_or_a_long_gap_forgets_everything(jump):
  run = Run()
  run.step(signal=(True, False))
  assert run.step(left=FREE, signal=(False, False), dt=jump)[0] == NONE           # neither the hold nor the advisory survives


def test_reset_forgets_everything():
  run = Run()
  run.step(signal=(True, False))
  run.memory.reset()
  assert run.step(left=FREE)[0] == NONE
  assert run.step(signal=(True, False))[0] == ADVISORY                            # no 20 s spacing left over


def test_hazards_coming_on_end_a_running_advisory_and_it_does_not_return():
  run = Run()
  assert run.step(signal=(True, False))[0] == ADVISORY
  assert run.step(signal=(True, True)) == (UNAVAILABLE, UNAVAILABLE)
  assert set(run.seconds(2, signal=(True, True))) == {(UNAVAILABLE, UNAVAILABLE)}
  assert set(lefts(run.seconds(2, signal=(True, False)))) == {UNAVAILABLE}
