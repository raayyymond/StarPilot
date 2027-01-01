"""Side-pod status for every screen: one pure function from the newest messages to what each side shows.

Design: ppusb/docs/POD_UI_DESIGN.md 2.2 and 5, amended by the owner's rulings of 2026-12-12 and 2026-12-14.

`sides` maps (preference, podLinkState, podCalibration, podTracks, now) to one `PodSideStatus` per side: the icon colour,
the number (calibration progress, only while a pod calibrates), the debug line and whether that side's zone output is
valid; `zone` is what the blind-spot tile shows (zone_display, DESIGN_DISPLAY). `present` turns a status into what one screen draws (comma four: icon and number only, never a word; the
comma 3X on-road view and StarPort: the line as well). The renderers, the 3X settings rows and the Galaxy card all
call these functions and keep no state of their own. The functions remember nothing; only `LiveSource` does (the steadying of
the zone tile and the timing of its advisory, zone_display.ZoneMemory).

HARD RULES (owner): an icon is never green while that side's zone output is invalid or stale, and never green while the
pod calibrates or recalibrates (owner, 2026-12-14: calibrating is YELLOW, with its number). Green (row 19) therefore needs a
calibrated pod and a fresh `podTracks` zone that is not `unknown`.

NAMED EXCEPTION, `unconfirmed` (row 23): green needs a zone that is not `unknown`, except `unknown` for the reason
`unconfirmed` (the pod works and gives the zone; its raw-box guard holds one `free` back).  Reason: the owner's no-flicker
rule of 2026-12-15.  It is only the icon: the zone tile still reads unavailable and the automatic lane change is held.  Every
degraded or fault row and a short range still win over it.

Read-only: this module only reads messages. It writes nothing and adds nothing to any logged message or Params key.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any

from openpilot.starpilot.sidepod import blindspot, zone_display

GRAY, GREEN, YELLOW, RED = "gray", "green", "yellow", "red"
COLOURS = (GRAY, GREEN, YELLOW, RED)
MARKS = {GRAY: "slash", GREEN: "", YELLOW: "!", RED: "x"}
SIDES = ("left", "right")
SCREENS = ("compact", "large", "starport")

LINK_MAX_AGE_NS = 3_000_000_000      # podLinkState is published at 2 Hz
FRESH_MAX_AGE_NS = 1_500_000_000     # podCalibration (4 Hz) and podTracks (20 Hz): the tracker's own limit
LINE_MAX = 28                        # characters of a debug line with its prefix

CONFLICT_TEXT = "side conflict"
MOVED_TEXT = "Pod moved"             # translated, like the zone words below (registered in translation_strings.py)
ADVISORY_TEXTS = {"left": "Left blind spot unavailable", "right": "Right blind spot unavailable"}
ADVISORY_SECOND = "Check mirror"

# podLinkState fault bits (starpilot/sidepod/link/podlink.h PL_FAULT_*)
CAM0, CAM1, ISP, ENCODER, NPU, IMU, OVERTEMP, MEM_LOW, WATCHDOG, CLOCK_ADJ = (1 << n for n in range(10))
KNOWN_FAULT_BITS = CAM0 | CAM1 | ISP | ENCODER | NPU | IMU | OVERTEMP | MEM_LOW | WATCHDOG | CLOCK_ADJ

# Row 7: the reason that makes a pod unusable, in the order the first match wins, with its line.
INVALID_LINES: tuple[tuple[str, str], ...] = (
  ("noFactoryRecord", "no factory record"),
  ("sideContradicted", "side contradicted"),
  ("roleMismatch", "role mismatch"),
  ("sideMismatch", "wrong side"),
  ("sideConflict", "side conflict"),
  ("tiltedDown", "mount tilted down"),
  ("tiltedUp", "mount tilted up"),
  ("rolled", "mount rolled"),
  ("turnedForward", "mount turned fwd"),
  ("turnedRearward", "mount turned back"),
  ("notMounted", "not mounted"),
  ("upsideDown", "upside down"),
  ("visionDisagrees", "vision disagrees"),
)
INVALID_OTHER = "cal invalid"
ZONE_SOURCE_LINES = {"persisted": "stored car zone", "genericPadded": "generic car zone"}      # row 19 debug line: the zone is not from this drive's car
UNSEEN_TEXT = "zone not seen"   # row 21: calibrated, everything works, the zone was not seen empty
NO_VIEW_TEXT = "zone view not confirmed"     # row 22: `noView`: a camera is not shown to see, or a road user vanished there a moment ago
SIGHT_TEXT = "sight not checked"             # debug line while `sight` is `assumed` (development trees); no colour changes
RANGE_BUILDING_TEXT ="range building"    # row 20: calibrated and the zone has a verdict, but the trusted range does not yet cover the zone (it grows while driving)
REDUCED_REASONS = ("heightSuspect", "sourcesDisagree")
CALIBRATING = ("uncalibrated", "calibrating", "recalibrating")


@dataclass(frozen=True)
class Observed:
  """A message and the time it was logged (the clock of logMonoTime)."""
  message: Any
  mono_ns: int


@dataclass(frozen=True)
class PodSideStatus:
  side: str                  # "left" | "right"
  colour: str                # gray | green | yellow | red
  row: int                   # the row of design 2.2 that matched (1..19)
  percent: int | None        # the number beside the icon, None = no number
  text: str | None           # the reason without prefix ("cam rear down"), None for gray / green
  moved: bool                # the "pod moved" event (row 8)
  zone_valid: bool           # this side's zone output is fresh and not unknown
  serial: str = ""
  pod_known: bool = False    # a pod is connected on this side
  zone: str = "unavailable"  # zone_display intent of this side ("free" only before LiveSource's memory)
  side_decided: bool = False  # `side` is stated by L or C; False = only the pod's slot says so, until the side is decided

  @property
  def mark(self) -> str:
    return MARKS[self.colour]

  @property
  def identifier(self) -> str | None:
    """`POD L: cam rear down`, or `Pod moved`; None when there is nothing to say."""
    if self.text is None:
      return None
    if self.moved:
      return MOVED_TEXT
    return f"POD {self.side[0].upper()}: {self.text}"


@dataclass(frozen=True)
class Presentation:
  """What one screen draws for one side."""
  side: str
  colour: str
  mark: str
  number: int | None
  line: str | None           # None on the comma four, always
  zone: str = "none"         # the tile: none, unavailable, advisory or occupied
  notice: tuple[str, ...] = ()   # the advisory's rows, on the larger screens only
  slot: str = "none"         # the comma four's tile above a lane-change arrow: none, unavailable or occupied


def _name(value: Any) -> str:
  return str(value) if value is not None else ""


def _items(sequence: Any) -> list:
  try:
    return list(sequence)
  except TypeError:
    return []


def _fresh(observed: Observed | None, now_ns: int, limit: int) -> Any | None:
  if observed is None or observed.message is None:
    return None
  age = now_ns - int(observed.mono_ns)
  return observed.message if 0 <= age <= limit else None


def _decided_side(link_pod: Any | None, cal_pod: Any | None, slot: int) -> str:
  """The side C gives, else L's, else the slot's (0 left, 1 right) until the side is decided."""
  for pod in (cal_pod, link_pod):
    side = _name(getattr(pod, "side", "")) if pod is not None else ""
    if side in SIDES:
      return side
  return SIDES[slot & 1]


@dataclass(frozen=True)
class _Pod:
  link: Any | None
  cal: Any | None
  side: str
  serial: str

  @property
  def side_decided(self) -> bool:
    return any(_name(getattr(pod, "side", "")) in SIDES for pod in (self.cal, self.link) if pod is not None)


def _join(link: Any | None, calibration: Any | None) -> list[_Pod]:
  """One record per pod, L and C joined by serial (by slot when a serial is missing)."""
  link_pods = _items(getattr(link, "pods", ())) if link is not None else []
  cal_pods = _items(getattr(calibration, "pods", ())) if calibration is not None else []
  used: set[int] = set()
  pods: list[_Pod] = []
  for lp in link_pods:
    serial = _name(getattr(lp, "serial", ""))
    match = None
    for index, cp in enumerate(cal_pods):
      if index in used:
        continue
      cs = _name(getattr(cp, "serial", ""))
      if (serial and cs == serial) or (not serial and not cs and int(getattr(cp, "slot", -1)) == int(getattr(lp, "slot", -2))):
        match, _ = cp, used.add(index)
        break
    pods.append(_Pod(lp, match, _decided_side(lp, match, int(getattr(lp, "slot", 0))), serial))
  for index, cp in enumerate(cal_pods):
    if index not in used and bool(getattr(cp, "connected", False)):
      pods.append(_Pod(None, cp, _decided_side(None, cp, int(getattr(cp, "slot", 0))), _name(getattr(cp, "serial", ""))))
  return pods


def _reasons(cal: Any | None) -> set[str]:
  return {_name(r) for r in _items(getattr(cal, "reasons", ()))} if cal is not None else set()


def _camera_text(fault_cam: int, cal: Any | None) -> str:
  """`cam front down` / `cam rear down` from the role the calibration gave that physical camera; `cam 0 down` before."""
  for camera in _items(getattr(cal, "cameras", ())) if cal is not None else []:
    if int(getattr(camera, "physical", -1)) == fault_cam:
      return "cam rear down" if int(getattr(camera, "role", 0)) == 1 else "cam front down"
  return f"cam {fault_cam} down"


def _range_reduced(cal: Any, reasons: set[str]) -> bool:
  """Row 16: a camera in the reduced mount band, a reduced-range reason, or a camera with no trusted range at all."""
  cameras = _items(getattr(cal, "cameras", ()))
  return (any(int(getattr(c, "mountBand", 0)) == 1 for c in cameras) or any(r in reasons for r in REDUCED_REASONS) or
          any(float(getattr(c, "trustedRangeM", 1.0)) <= 0.0 for c in cameras))


def _zone(tracks: Any | None, side: str) -> Any | None:
  return getattr(tracks, side, None) if tracks is not None else None


def _zone_known(zone: Any | None) -> bool:
  return zone is not None and _name(getattr(zone, "state", "unknown")) in ("free", "occupied")


def _status(pod: _Pod, calibration: Any | None, tracks: Any | None) -> PodSideStatus:
  """The first matching row of design 2.2 for one connected pod. `calibration` / `tracks` are None when stale or absent."""
  side, lp, cp = pod.side, pod.link, pod.cal
  bits = int(getattr(lp, "faultBits", 0) or 0) if lp is not None else 0
  reasons = _reasons(cp) if calibration is not None else set()
  cal = cp if calibration is not None else None
  status = _name(getattr(cal, "status", "")) if cal is not None else ""
  zone = _zone(tracks, side)
  zone_valid = _zone_known(zone) and bool(getattr(zone, "calibrationMeasured", True))
  percent = int(getattr(cal, "progress", 0)) if cal is not None and status in CALIBRATING else None
  if percent is not None:
    percent = max(0, min(100, percent))

  def make(colour: str, row: int, text: str | None, *, moved: bool = False) -> PodSideStatus:
    number = percent if colour in (GREEN, YELLOW) else None
    return PodSideStatus(side, colour, row, number, text, moved, zone_valid and colour in (GREEN, YELLOW), pod.serial, True)

  recovery = _name(getattr(lp, "recoveryStep", "none")) if lp is not None else "none"
  state = _name(getattr(lp, "state", "unknown")) if lp is not None else "unknown"
  # --- red: this side gives no output until a person acts ---
  if lp is not None and bool(getattr(lp, "protocolMismatch", False)):
    return make(RED, 2, "update needed")
  if state == "fault":
    return make(RED, 3, "overheating" if bits & OVERTEMP else "pod fault")
  if recovery == "waitingForPod":
    return make(RED, 4, "not responding")
  if bits & CAM0 and bits & CAM1:
    return make(RED, 5, "both cams down")
  if bits & (NPU | ISP | IMU) or "imuDead" in reasons:
    text = "npu fault" if bits & NPU else "isp fault" if bits & ISP else "imu dead"
    return make(RED, 6, text)
  if status == "invalid":
    text = next((line for reason, line in INVALID_LINES if reason in reasons), INVALID_OTHER)
    return make(RED, 7, text)
  # --- yellow: recovers by itself or by driving, or works with less ---
  if status == "recalibrating" and "mountChanged" in reasons:
    return make(YELLOW, 8, MOVED_TEXT, moved=True)
  if recovery in ("resendConfig", "restartCommand", "usbReset"):
    return make(YELLOW, 9, "link recovering")
  if state == "update":
    return make(YELLOW, 9, "updating")
  if cal is None or tracks is None:
    return make(YELLOW, 10, "no data")
  sync = _name(getattr(getattr(lp, "sync", None), "state", "init")) if lp is not None else "init"
  if sync in ("init", "lost") or "unsynced" in reasons:
    return make(YELLOW, 11, "no time sync")
  stale_mask = int(getattr(getattr(tracks, "health", None), "staleCameraMask", 0) or 0) >> (2 * (side == "right")) & 3
  dead = (bits & 3) | stale_mask
  if dead in (1, 2):
    return make(YELLOW, 12, _camera_text(dead - 1, cal))
  if dead == 3:
    return make(YELLOW, 12, "cams not updating")
  if status == "calibrated":
    if not bool(getattr(cal, "sideConfirmed", False)):
      return make(YELLOW, 13, "zone unknown")
    if zone is not None and _name(getattr(zone, "state", "unknown")) in ("free", "occupied") and not bool(getattr(zone, "calibrationMeasured", True)):
      return make(YELLOW, 13, "zone unmeasured")
    unseen = (zone is not None and _name(getattr(zone, "state", "unknown")) == "unknown" and _name(getattr(zone, "reason", "")) == "noEvidence"
              and bool(getattr(zone, "calibrationMeasured", True)))     # the pod works, the zone was not seen empty: not yellow (= calibrating)
    blind = (zone is not None and _name(getattr(zone, "state", "unknown")) == "unknown" and _name(getattr(zone, "reason", "")) == "noView"
             and bool(getattr(zone, "calibrationMeasured", True)))
    held = (zone is not None and _name(getattr(zone, "state", "unknown")) == "unknown" and _name(getattr(zone, "reason", "")) == "unconfirmed"
            and bool(getattr(zone, "calibrationMeasured", True)))     # the raw-box guard: a verdict held back, not a pod that cannot give one
    if not zone_valid and not unseen and not blind and not held:
      return make(YELLOW, 13, "zone unknown")
  if sync == "holdover":
    return make(YELLOW, 14, "sync holdover")
  if bits & OVERTEMP or int(getattr(getattr(lp, "health", None), "throttleLevel", 0) or 0) > 0:
    return make(YELLOW, 15, "thermal throttle")
  if status == "calibrated" and _range_reduced(cal, reasons):
    return make(YELLOW, 16, "range reduced")
  other = bits & (ENCODER | MEM_LOW | WATCHDOG | CLOCK_ADJ)
  if other:
    return make(YELLOW, 17, f"fault 0x{other:x}")
  # --- green ---
  if status in CALIBRATING:
    return make(YELLOW, 18, None)
  sight_line = SIGHT_TEXT if _name(getattr(zone, "sight", "none")) == "assumed" else None
  if status == "calibrated" and unseen:
    return make(GRAY, 21, UNSEEN_TEXT)        # never green while the zone has no verdict (owner), never yellow for it
  if status == "calibrated" and blind:
    return make(GRAY, 22, NO_VIEW_TEXT)       # as row 21: no verdict, so never green
  if status == "calibrated" and (zone_valid or held) and not bool(getattr(zone, "rangeCoversZone", True)):
    return make(YELLOW, 20, RANGE_BUILDING_TEXT)       # owner 2026-12-15: green = this side can check lane-change clearance now; the trusted range still grows
  if status == "calibrated" and zone_valid:
    return make(GREEN, 19, ZONE_SOURCE_LINES.get(_name(getattr(getattr(tracks, "health", None), "zoneSource", "live"))) or sight_line)   # only the debug line
  if status == "calibrated" and held:      # not in zone_display.FREE_ROWS: never a free side
    return make(GREEN, 23, ZONE_SOURCE_LINES.get(_name(getattr(getattr(tracks, "health", None), "zoneSource", "live"))) or sight_line)
  return make(YELLOW, 13, "zone unknown")      # an unknown status string or a state not covered above: never green alone


def _gray(side: str) -> PodSideStatus:
  return PodSideStatus(side, GRAY, 1, None, None, False, False, zone=zone_display.NONE)


def _verdict_current(zone: Any, boot_now_ns: int | None) -> bool:
  """The zone's own verdict time, judged as the lane-change hook judges it (blindspot.side_block): a verdict time that
  cannot be judged (0 = not stated, unreadable, or no boot clock) is not current, so a `free` with it never blanks the
  side while the hook holds. One exception, as in the hook: an `occupied` that states no time still shows."""
  try:
    stated = int(getattr(zone, "verdictTimeNs", 0)) > 0
  except (TypeError, ValueError, OverflowError):
    return False
  if not stated:
    return _name(getattr(zone, "state", "unknown")) == "occupied"
  return boot_now_ns is not None and blindspot.verdict_fresh(zone, boot_now_ns)


def _zoned(status: PodSideStatus, tracks: Any | None, fresh: bool, boot_now_ns: int | None) -> PodSideStatus:
  zone = _zone(tracks, status.side)
  intent = zone_display.base_intent(pod_known=status.pod_known, number_shown=status.percent is not None, row=status.row,
                                    state=_name(getattr(zone, "state", "unknown")), measured=bool(getattr(zone, "calibrationMeasured", False)),
                                    range_covers=bool(getattr(zone, "rangeCoversZone", False)),
                                    fresh=fresh and zone is not None and _verdict_current(zone, boot_now_ns))
  return replace(status, zone=intent)


def sides(enabled: bool, link: Observed | None, calibration: Observed | None, tracks: Observed | None,
          now_ns: int, boot_now_ns: int | None = None) -> tuple[PodSideStatus, PodSideStatus] | tuple[()]:
  """The status of the left and the right side, or () while the feature is off. A pure function of its arguments.
  `boot_now_ns` is the boot clock of the zones' verdict times; without it a zone that states one reads as unavailable."""
  if not enabled:
    return ()
  link_msg = _fresh(link, now_ns, LINK_MAX_AGE_NS)
  if link_msg is None:
    return (_gray("left"), _gray("right"))
  cal_msg = _fresh(calibration, now_ns, FRESH_MAX_AGE_NS)
  tracks_msg = _fresh(tracks, now_ns, FRESH_MAX_AGE_NS)
  zone_fresh = _fresh(tracks, now_ns, zone_display.ZONE_MAX_AGE_NS) is not None
  pods = _join(link_msg, cal_msg)
  connected = [p for p in pods if bool(getattr(p.link, "connected", False)) or (p.link is None and bool(getattr(p.cal, "connected", False)))]
  conflict = cal_msg is not None and any("sideConflict" in _reasons(p.cal) for p in connected)
  result = []
  for side in SIDES:
    on_side = [p for p in connected if p.side == side]
    if conflict and connected:
      pod = next((p for p in on_side), connected[0])
      result.append(_zoned(PodSideStatus(side, RED, 7, None, CONFLICT_TEXT, False, False, pod.serial, True), tracks_msg, zone_fresh,
                           boot_now_ns))
      continue
    if not on_side:
      result.append(_gray(side))
      continue
    # Two pods claiming one side without a conflict reason: the worse one speaks (red beats yellow beats green).
    candidates = [replace(_status(p, cal_msg, tracks_msg), side_decided=p.side_decided) for p in on_side]
    order = {RED: 3, YELLOW: 2, GREEN: 1, GRAY: 0}
    result.append(_zoned(max(candidates, key=lambda s: order[s.colour]), tracks_msg, zone_fresh, boot_now_ns))
  return (result[0], result[1])


def present(status: PodSideStatus, screen: str) -> Presentation:
  """What `screen` draws for one side: the comma four never draws a word; the larger screens add the debug line."""
  if screen not in SCREENS:
    raise ValueError(f"unknown screen {screen!r}")
  line = None if screen == "compact" else status.identifier
  zone = zone_display.NONE if status.zone == zone_display.FREE else status.zone
  notice = (ADVISORY_TEXTS[status.side], ADVISORY_SECOND) if zone == zone_display.ADVISORY and screen != "compact" else ()
  # Above the arrow only a believed free (or a side that never had a pod) is blank: a calibrating side has no tile beside its
  # icon, and is unavailable here.
  slot = (zone_display.OCCUPIED if zone == zone_display.OCCUPIED else
          zone_display.UNAVAILABLE if zone != zone_display.NONE or status.percent is not None else zone_display.NONE)
  return Presentation(status.side, status.colour, status.mark, status.percent, line, zone, notice, slot)


def present_all(enabled: bool, link: Observed | None, calibration: Observed | None, tracks: Observed | None,
                now_ns: int, screen: str) -> tuple[Presentation, ...]:
  return tuple(present(s, screen) for s in sides(enabled, link, calibration, tracks, now_ns))


def read_sm(sm: Any, now_ns: int) -> tuple[Observed | None, Observed | None, Observed | None]:
  """The three services from a SubMaster-like object. A service never seen, not alive or not valid reads as absent."""
  out = []
  for name in ("podLinkState", "podCalibration", "podTracks"):
    try:
      if not sm.seen[name]:
        out.append(None)
        continue
      alive = getattr(sm, "alive", None)
      if isinstance(alive, dict) and alive.get(name) is False:
        out.append(None)
        continue
      valid = getattr(sm, "valid", None)
      if isinstance(valid, dict) and valid.get(name) is False:
        out.append(None)
        continue
      stamp = int(sm.logMonoTime[name])
      out.append(Observed(sm[name], stamp) if stamp > 0 else None)
    except (AttributeError, KeyError, TypeError, ValueError):
      out.append(None)
  return out[0], out[1], out[2]


def sides_from_sm(enabled: bool, sm: Any, now_ns: int,
                  boot_now_ns: int | None = None) -> tuple[PodSideStatus, PodSideStatus] | tuple[()]:
  if not enabled:
    return ()
  link, calibration, tracks = read_sm(sm, now_ns)
  return sides(True, link, calibration, tracks, now_ns, boot_now_ns)


def _driving(sm: Any, now_ns: int) -> tuple[tuple[bool, bool], float | None]:
  """(left, right) turn signals and the speed from a current carState; ((False, False), None) without one."""
  try:
    if sm.seen["carState"] and getattr(sm, "alive", {}).get("carState") is not False and getattr(sm, "valid", {}).get("carState") is not False:
      if 0 <= now_ns - int(sm.logMonoTime["carState"]) <= zone_display.CAR_STATE_MAX_AGE_NS:
        car = sm["carState"]
        return (bool(car.leftBlinker), bool(car.rightBlinker)), float(car.vEgo)
  except (AttributeError, KeyError, TypeError, ValueError):
    pass
  return (False, False), None


class LiveSource:
  """What a live surface holds: the saved preference (re-read at most once a second) and the zone tile's memory."""
  PREFERENCE_TTL_NS = 1_000_000_000

  def __init__(self, params: Any, boot_clock=blindspot.boot_ns, saved_pods=None):
    """`saved_pods()` -> ((serial, side), ...) of the pods with a stored calibration (stock_api.ui_saved_pods), side "" = not known."""
    self._params = params
    self._boot_clock = boot_clock
    self._enabled = False
    self._read_ns: int | None = None
    self._memory = zone_display.ZoneMemory()
    self._saved_pods = saved_pods
    self._forget_pods()

  def _forget_pods(self) -> None:
    # Serials stay in this object only: never drawn, logged or written.
    self._had: dict[str, tuple[str, bool]] = {}      # pod -> (the side it was last on, that side was stated and not the slot's)
    self._conflicted: set[str] = set()               # sides named by a side conflict: which pod is where is not known
    self._seeded = False

  def _sides_that_had_a_pod(self, result: tuple[PodSideStatus, PodSideStatus]) -> set[str]:
    """From the saved pods (once, so that a pod already dead at start is not taken for one never fitted) and everything seen
    since. A pod is on one side: when it is decided or changes, its old side is dropped unless another pod was there."""
    if not self._seeded:
      self._seeded = True
      try:
        for serial, side in (self._saved_pods() if self._saved_pods is not None else ()):
          if side in SIDES:                          # a saved pod without a side cannot be attributed to one
            self._had[serial] = (side, True)
      except Exception:                              # a bad saved document only costs the seeding
        pass
    for status in result:
      if not status.pod_known:
        continue
      if status.text == CONFLICT_TEXT:
        self._conflicted.add(status.side)
        continue
      pod = status.serial or f"?{status.side}"
      if status.side_decided or not self._had.get(pod, ("", False))[1]:     # the slot's guess never moves a stated side
        self._had[pod] = (status.side, status.side_decided)
    return self._conflicted | {side for side, _ in self._had.values()}

  def enabled(self, now_ns: int) -> bool:
    if self._read_ns is None or not 0 <= now_ns - self._read_ns < self.PREFERENCE_TTL_NS:
      from openpilot.starpilot.sidepod import preferences
      try:
        self._enabled = bool(preferences.enabled(self._params))
      except (AttributeError, OSError, ValueError, TypeError):
        self._enabled = False
      self._read_ns = now_ns
    return self._enabled

  def sides(self, sm: Any, now_ns: int) -> tuple[PodSideStatus, PodSideStatus] | tuple[()]:
    result = sides_from_sm(self.enabled(now_ns), sm, now_ns, self._boot_clock())
    if not result:
      self._memory.reset()
      self._forget_pods()
      return result
    # A side that had a pod and lost it (unplugged, messages gone or invalid, link daemon dead) is unavailable from then
    # on, never blank; its icon stays the gray one. A side that never had a pod stays blank.
    known = self._sides_that_had_a_pod(result)
    base = {s.side: zone_display.UNAVAILABLE if s.side in known and not s.pod_known else s.zone for s in result}
    signal, speed = _driving(sm, now_ns)
    shown = self._memory.step(base, signal, speed, now_ns)
    return (replace(result[0], zone=shown["left"]), replace(result[1], zone=shown["right"]))


# ----------------------------------------------------------------------------------------------------------------
# The text model for the 3X settings rows and the Galaxy card (design 3, 4 and 6). English; the wording lives here only.

STATUS_WORDS = {"uncalibrated": "Not calibrated", "calibrating": "Calibrating", "calibrated": "Calibrated",
                "recalibrating": "Recalibrating", "invalid": "Cannot be used"}
REQ_LABELS = {"sideDecision": "First start or stop", "headingEvents": "Stops and starts", "rotation": "Driving",
              "lanePairs": "Straight marked road", "laneFront": "Straight marked road, front", "laneRear": "Straight marked road, rear",
              "gravityRoll": "Steady driving", "sideCheck": "Left / right check", "commaReady": "comma calibration",
              "laneBlock": "One lane block"}
REQ_TEXTS = {"sideDecision": "Needs one firm start or stop", "headingEvents": "Needs a few stops and starts",
             "rotation": "Needs a little driving", "lanePairs": "Longer range needs a straight stretch with lane markings",
             "laneFront": "Longer range needs a straight stretch with lane markings",
             "laneRear": "Longer range needs a straight stretch with lane markings",
             "gravityRoll": "Needs steady straight driving",
             "sideCheck": "Needs a few bumps or bends, or lane markings while the car drifts in its lane",
             "commaReady": "Waiting for the comma's own calibration", "laneBlock": "Needs one clear lane-marking stretch"}
REASON_TEXTS = {
  "needAcceleration": "Needs a few stops and starts", "needTurns": "Needs a turn or two",
  "needStraightRoad": "Needs a straight stretch of road", "needLaneLines": "Needs clear lane markings",
  "needLaneWander": "Needs lane markings while the car drifts a little in its lane or changes lane",
  "commaNotCalibrated": "Waiting for the comma's own calibration",
  "unsynced": "Waiting for the pod's clock to synchronise", "redoRequested": "Calibration is being redone",
  "mountChanged": "The pod has moved. Calibrating again.",
  "visionDisagrees": "The camera and the motion sensor disagree. Re-mount the pod pointing straight.",
  "sourcesDisagree": "The measurements disagree for now: range reduced until they agree again",
  "tiltedDown": "Tilted down too far: re-mount it more level", "tiltedUp": "Tilted up too far: re-mount it pointing lower",
  "rolled": "Rotated too far: re-mount it upright",
  "turnedForward": "Turned too far toward the front: re-mount it straight",
  "turnedRearward": "Turned too far toward the rear: re-mount it straight",
  "heightSuspect": "The mounting height looks unusual: range reduced. Mount the pod on the side panel above the front wheel.",
  "notMounted": "The pod does not seem to be mounted on the car", "upsideDown": "The pod is upside down: re-mount it",
  "sideConflict": "Both pods seem to be on the same side. Put one on each side.",
  "sideMismatch": "The pod is on the other side than the one set for it. Move it, or change the setting.",
  "sideContradicted": "Left and right could not be confirmed. Redo the calibration; if this comes back, report it.",
  "roleMismatch": "The pod and the comma disagree about which camera faces forward. Reconnect the pod; if this comes back, report it.",
  "noFactoryRecord": "The pod has no factory data and cannot be used", "imuDead": "The pod's motion sensor does not answer",
}
REDUCED_HINTS = {"tiltedDown": "Tilted down: range reduced. Re-mount it more level for full range.",
                 "tiltedUp": "Tilted up: range reduced. Re-mount it pointing lower for full range.",
                 "rolled": "Rotated: range reduced. Re-mount it upright for full range.",
                 "turnedForward": "Turned toward the front: range reduced. Re-mount it straight for full range.",
                 "turnedRearward": "Turned toward the rear: range reduced. Re-mount it straight for full range."}
FAULT_REASONS = {"visionDisagrees", "tiltedDown", "tiltedUp", "rolled", "turnedForward", "turnedRearward", "notMounted", "upsideDown",
                 "sideConflict", "sideMismatch", "sideContradicted", "roleMismatch", "noFactoryRecord", "imuDead"}
WAITING_REASONS = {"needAcceleration", "needTurns", "needStraightRoad", "needLaneLines", "needLaneWander", "commaNotCalibrated",
                   "unsynced", "redoRequested", "mountChanged"}
LINK_WORDING = "See the Galaxy Side pods page"
IDENTIFIER_PENDING = {2, 3, 4, 5, 6, 9, 10, 11, 12, 14, 15, 17}   # rows whose wording the link / tracker owners have not supplied


def reason_severity(reason: str, mount_band: int) -> str:
  if reason in REDUCED_HINTS and mount_band == 1:
    return "hint"
  if reason in FAULT_REASONS:
    return "fault"
  if reason in WAITING_REASONS:
    return "waiting"
  return "hint"


def reason_text(reason: str, mount_band: int = 2) -> str | None:
  if reason in REDUCED_HINTS and mount_band == 1:
    return REDUCED_HINTS[reason]
  return REASON_TEXTS.get(reason)


def range_text(cal: Any | None) -> str:
  """`front 8.0 m · rear 6.0 m` from trustedRangeM per camera role; `-` when there is none."""
  parts = {0: "front", 1: "rear"}
  found = []
  for camera in _items(getattr(cal, "cameras", ())) if cal is not None else []:
    metres = float(getattr(camera, "trustedRangeM", 0.0))
    if metres > 0 and int(getattr(camera, "role", 0)) in parts:
      found.append((int(getattr(camera, "role", 0)), f"{parts[int(camera.role)]} {metres:.1f} m"))
  return " · ".join(text for _, text in sorted(found)) or "-"


def _title(pod: _Pod) -> str:
  if pod.cal is not None and _name(getattr(pod.cal, "side", "")) in SIDES:
    source = _name(getattr(pod.cal, "sideSource", "none"))
    how = {"detected": "detected", "manual": "set by hand"}.get(source, "")
    return f"{pod.side.capitalize()}, {how}" if how else pod.side.capitalize()
  return "Side not known yet"


def document(enabled: bool, link: Observed | None, calibration: Observed | None, tracks: Observed | None, now_ns: int) -> dict:
  """The text model of the 3X settings rows and the Galaxy card: one entry per known pod, each with the colour and the
  identifier `sides` gives, so a screen never recomputes them. `live` is false when no fresh calibration message exists."""
  status_pair = sides(enabled, link, calibration, tracks, now_ns)
  link_msg = _fresh(link, now_ns, LINK_MAX_AGE_NS)
  cal_msg = _fresh(calibration, now_ns, FRESH_MAX_AGE_NS)
  doc: dict = {"enabled": bool(enabled), "live": cal_msg is not None, "resetGeneration": _name(getattr(cal_msg, "resetGeneration", "")),
               "commaCalibrated": bool(getattr(cal_msg, "commaCalibrated", False)), "pods": []}
  if not enabled:
    return doc
  by_side = {s.side: s for s in status_pair}
  for pod in _join(link_msg, cal_msg):
    cal = pod.cal
    if cal is None and not bool(getattr(pod.link, "connected", False)):
      continue
    status = _name(getattr(cal, "status", "")) if cal is not None else ""
    reasons = [r for r in _reasons(cal) if r != "none"] if cal is not None else []
    bands = [int(getattr(c, "mountBand", 0)) for c in _items(getattr(cal, "cameras", ()))] if cal is not None else []
    band = max(bands) if bands else 2
    side_status = by_side.get(pod.side)
    on_side = side_status is not None and side_status.serial == pod.serial
    entry = {
      "serial": pod.serial, "side": pod.side, "title": _title(pod),
      "connected": bool(getattr(pod.link, "connected", False)) or bool(getattr(cal, "connected", False)),
      "colour": side_status.colour if on_side else GRAY, "mark": side_status.mark if on_side else MARKS[GRAY],
      "identifier": side_status.identifier if on_side else None,
      "status": status, "status_text": STATUS_WORDS.get(status, "Cannot be used" if cal is not None else "Not calibrated"),
      "progress": int(getattr(cal, "progress", 0)) if cal is not None else 0,
      "refinement": int(getattr(cal, "refinement", 0)) if cal is not None else 0,
      "moved": bool(on_side and side_status.moved), "mountEvents": int(getattr(cal, "mountEvents", 0)) if cal is not None else 0,
      "requirements": [{"kind": _name(r.kind), "label": REQ_LABELS.get(_name(r.kind), _name(r.kind)), "have": int(r.have),
                        "need": int(r.need), "group": int(r.group), "text": REQ_TEXTS.get(_name(r.kind), "")}
                       for r in _items(getattr(cal, "requirements", ()))] if cal is not None else [],
      "waiting": [REQ_TEXTS[_name(r)] for r in _items(getattr(cal, "waitingFor", ())) if _name(r) in REQ_TEXTS] if cal is not None else [],
      "reasons": [{"id": r, "text": reason_text(r, band) or r, "severity": reason_severity(r, band)} for r in reasons],
      "range": range_text(cal), "sideConfirmed": bool(getattr(cal, "sideConfirmed", False)),
      "rpyDeg": [round(float(v) * 57.29578, 1) for v in _items(getattr(cal, "rpy", ()))] if cal is not None else [],
    }
    if entry["identifier"] and side_status is not None and side_status.row in IDENTIFIER_PENDING and not entry["moved"]:
      entry["detail"] = LINK_WORDING
    doc["pods"].append(entry)
  doc["pods"].sort(key=lambda p: (SIDES.index(p["side"]) if p["side"] in SIDES else 2, p["serial"]))
  return doc
