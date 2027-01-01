"""What the blind-spot zone of one side looks like on screen: one pure mapping and the little memory it needs (DESIGN_DISPLAY).

`base_intent` maps one pod's status row and the tracker's zone to an intent. `ZoneMemory` (one per live surface) keeps the
picture from flickering and times the advisory. No UI imports, no message is written, nothing is published.

The invariant: with a pod known on a side and no progress number shown, "nothing drawn" means exactly a fresh, measured,
range-covered `free`. Every doubtful case is UNAVAILABLE.
"""
from __future__ import annotations

from dataclasses import dataclass

from openpilot.starpilot.sidepod.limits import ZONE_MESSAGE_MAX_AGE_NS

NONE, UNAVAILABLE, ADVISORY, OCCUPIED = "none", "unavailable", "advisory", "occupied"
FREE = "free"          # base_intent only: a believed `free`; ZoneMemory turns it into NONE (at once, or after the hold)
SHOWN = (NONE, UNAVAILABLE, ADVISORY, OCCUPIED)       # what a surface may be told to draw

FREE_ROWS = frozenset({14, 15, 16, 17, 19})           # status rows (calibration_display) in which a "free" may be believed
OCCUPIED_ROWS = FREE_ROWS | {9, 11, 12, 20}           # a warning is believed in more rows
ZONE_MAX_AGE_NS = ZONE_MESSAGE_MAX_AGE_NS     # the tracker's zone: the same limit as the lane-change hook's
CAR_STATE_MAX_AGE_NS = 500_000_000            # carState, for the advisory only (turn signal, speed)

FREE_HOLD_NS = 1_000_000_000          # UNAVAILABLE goes away only after this much continuous free
ADVISORY_NS = 3_000_000_000
ADVISORY_SPACING_NS = 20_000_000_000  # between two advisory starts on one side
SIGNAL_OFF_NS = 1_000_000_000         # a turn signal is off only after this long low (it flashes)
ADVISORY_MIN_SPEED_MPS = 8.94         # 20 mph, the lane-change minimum
MAX_GAP_NS = 2_000_000_000            # a longer pause between two steps forgets everything

SIDES = ("left", "right")


def base_intent(*, pod_known: bool, number_shown: bool, row: int, state: str, measured: bool, range_covers: bool, fresh: bool) -> str:
  """The first match wins. Returns NONE, FREE, UNAVAILABLE or OCCUPIED."""
  if not pod_known:
    return NONE                       # the gray slash icon speaks
  if number_shown:
    return NONE                       # calibrating: the yellow icon and its number speak
  if not fresh or not measured:
    return UNAVAILABLE
  if state == "occupied" and row in OCCUPIED_ROWS:
    return OCCUPIED
  if state == "free" and range_covers and row in FREE_ROWS:
    return FREE
  return UNAVAILABLE


@dataclass
class _Side:
  shown: str = NONE                   # NONE, UNAVAILABLE or OCCUPIED (the advisory sits on top of UNAVAILABLE)
  free_since: int | None = None
  signal: bool = False                # debounced turn signal
  low_since: int | None = None
  used: bool = False                  # this signal activation has had its one advisory (or was refused)
  started_ns: int | None = None       # last advisory start on this side
  running: bool = False

  def level(self, base: str, now_ns: int) -> str:
    if base == FREE:
      if self.shown == UNAVAILABLE:
        if self.free_since is None:
          self.free_since = now_ns
        if now_ns - self.free_since < FREE_HOLD_NS:
          return self.shown
      self.shown, self.free_since = NONE, None
    else:
      self.shown, self.free_since = base if base in (OCCUPIED, NONE) else UNAVAILABLE, None
    return self.shown

  def blink(self, raw: bool, now_ns: int) -> None:
    if raw:
      self.signal, self.low_since = True, None
    elif self.signal:
      if self.low_since is None:
        self.low_since = now_ns
      if now_ns - self.low_since >= SIGNAL_OFF_NS:
        self.signal, self.low_since, self.used = False, None, False


class ZoneMemory:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self._sides = {side: _Side() for side in SIDES}
    self._last_ns: int | None = None

  def step(self, base: dict[str, str], signal: tuple[bool, bool], speed_mps: float | None, now_ns: int) -> dict[str, str]:
    """`base` is base_intent per side, `signal` the raw (left, right) turn signals, `speed_mps` None without a usable
    carState (then there is no advisory). Returns what to draw per side."""
    if self._last_ns is not None and not 0 <= now_ns - self._last_ns <= MAX_GAP_NS:
      self.reset()
    self._last_ns = now_ns
    if speed_mps is None:
      signal = (False, False)
    for side, raw in zip(SIDES, signal, strict=True):
      self._sides[side].blink(bool(raw), now_ns)
    return {side: self._one(side, other, base[side], speed_mps, now_ns) for side, other in (SIDES, SIDES[::-1])}

  def _one(self, side: str, other: str, base: str, speed_mps: float | None, now_ns: int) -> str:
    one = self._sides[side]
    shown = one.level(base, now_ns)
    signalled = one.signal and not self._sides[other].signal                 # this side's signal on and no hazards
    if one.running and (shown != UNAVAILABLE or not signalled or speed_mps is None or now_ns - one.started_ns >= ADVISORY_NS):
      one.running = False
    if (not one.running and not one.used and shown == UNAVAILABLE and signalled
        and speed_mps is not None and speed_mps >= ADVISORY_MIN_SPEED_MPS):
      one.used = True
      if one.started_ns is None or now_ns - one.started_ns >= ADVISORY_SPACING_NS:
        one.started_ns, one.running = now_ns, True
    return ADVISORY if one.running else shown
