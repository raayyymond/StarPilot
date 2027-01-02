"""Named side-pod scenes for the render sim: `./simui --pods NAME` (design: ppusb/docs/POD_UI_DESIGN.md section 7).

A scene is a pure function of the scene time (seconds) giving the preference and the three messages the UI reads
(`podLinkState` 2 Hz, `podCalibration` 4 Hz, `podTracks` 20 Hz); a message that is None at that time is not published
(that is how a daemon "stops"). Nothing here is used unless `--pods` is given, so the stock sim publishes no pod message and sets no
pod preference.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import time
from typing import Callable

from openpilot.cereal import messaging

POD_RATES: dict[str, float] = {"podLinkState": 2., "podCalibration": 4., "podTracks": 20.}
SERIALS = ("SIMPOD-L", "SIMPOD-R")
SIDES = ("left", "right")
CAM0, CAM1, OVERTEMP = 1, 2, 1 << 6

GOOD_CAMERAS = ({"role": 0, "physical": 0, "trustedRangeM": 8.0, "mountBand": 0, "framesUsed": 1000},
                {"role": 1, "physical": 1, "trustedRangeM": 6.0, "mountBand": 0, "framesUsed": 1000})
REDUCED_CAMERAS = ({"role": 0, "physical": 0, "trustedRangeM": 6.0, "mountBand": 1, "framesUsed": 1000},
                   {"role": 1, "physical": 1, "trustedRangeM": 6.0, "mountBand": 0, "framesUsed": 1000})
# status rows and refinement rows of the calibration design 7.2: (kind, need, group)
REQUIREMENTS = (("headingEvents", 3, 0), ("rotation", 2, 0), ("sideCheck", 40, 0), ("lanePairs", 3, 1), ("gravityRoll", 1, 1))
REASON_BY_REQ = {"headingEvents": "needAcceleration", "rotation": "needTurns", "sideCheck": "needLaneWander"}


@dataclass(frozen=True)
class PodScene:
  enabled: bool = True
  link: list[dict] | None = field(default_factory=list)          # PodLinkState.Pod fields; None = not published
  calibration: list[dict] | None = field(default_factory=list)   # PodCalibration.Pod fields
  # tracks: per side (state, reason, seconds the state has lasted); None = not published
  tracks: dict | None = None
  stale_mask: int = 0
  measured: bool = True
  range_covers: bool = True      # zone.rangeCoversZone of both sides (false: the trusted range does not yet cover the zone: yellow, never green)


def link_pod(slot: int, **kw) -> dict:
  base = {"slot": slot, "connected": True, "serial": SERIALS[slot], "side": SIDES[slot], "listedInPreferences": True, "state": "active",
          "recoveryStep": "none", "sync": {"state": "locked"}, "faultBits": 0, "protoVersion": 1, "daemonProtoVersion": 1,
          "health": {"valid": True, "cpuTempC": 55.0}}
  base.update(kw)
  return base


def cal_pod(slot: int, status: str = "calibrated", progress: int | None = None, reasons: tuple = (), cameras=GOOD_CAMERAS, **kw) -> dict:
  if progress is None:
    progress = 100 if status == "calibrated" else 0
  rows = []
  for kind, need, group in REQUIREMENTS:
    fraction = 1.0 if status == "calibrated" else progress / 100
    rows.append({"kind": kind, "have": round(need * fraction), "need": need, "group": group})
  waiting = [] if status == "calibrated" else [kind for kind, need, group in REQUIREMENTS if group == 0 and round(need * progress / 100) < need]
  base = {"serial": SERIALS[slot], "slot": slot, "connected": True, "status": status, "progress": progress, "side": SIDES[slot],
          "sideSource": "detected", "sideConfirmed": status != "uncalibrated", "reasons": list(reasons), "cameras": list(cameras),
          "requirements": rows, "waitingFor": waiting, "refinement": 40 if status == "calibrated" else 0, "mountEvents": 0}
  base.update(kw)
  return base


def tracks(left=("free", "none", 10.0), right=("free", "none", 10.0)) -> dict:
  return {"left": left, "right": right}


def _both(**kw) -> PodScene:
  return PodScene(True, [link_pod(0), link_pod(1)], [cal_pod(0), cal_pod(1)], tracks(), **kw)


def _ramp(t: float, start: float, end: float, begin: int, finish: int) -> int:
  """Progress climbing from `begin` at time `start` to `finish` at `end`."""
  if t >= end:
    return finish
  return int(begin + (finish - begin) * max(0.0, t - start) / (end - start))


def _zone(valid_from: float | None, t: float):
  """A zone that is unknown (warm-up after a calibration) until `valid_from`, then free."""
  if valid_from is not None and t >= valid_from:
    return ("free", "none", t - valid_from)
  return ("unknown", "warmup" if valid_from is not None else "uncalibrated", t)


def off(t: float) -> PodScene:
  return PodScene(False, None, None, None)


def gray(t: float) -> PodScene:
  return PodScene(True, [], None, tracks(("unknown", "disconnected", t), ("unknown", "disconnected", t)))


def one_calibrating(t: float) -> PodScene:
  progress = min(99, int(12 * t))
  return PodScene(True, [link_pod(0)], [cal_pod(0, "calibrating", progress)], tracks(_zone(None, t), _zone(None, t)))


def calibrating_done(t: float) -> PodScene:
  left_done, right_done = 8.0, 5.0
  left = cal_pod(0, "calibrated") if t >= left_done else cal_pod(0, "calibrating", _ramp(t, 0, left_done, 35, 99))
  right = cal_pod(1, "calibrated") if t >= right_done else cal_pod(1, "calibrating", _ramp(t, 0, right_done, 80, 99))
  return PodScene(True, [link_pod(0), link_pod(1)], [left, right],
                  tracks(_zone(left_done + 0.5, t) if t >= left_done else _zone(None, t),
                         _zone(right_done + 0.5, t) if t >= right_done else _zone(None, t)))


def working(t: float) -> PodScene:
  return _both()


def moved(t: float) -> PodScene:
  if t < 5.0:
    return _both()
  done = 15.0
  if t >= done:
    left = cal_pod(0, "calibrated", mountEvents=1)
    zone = _zone(done + 0.5, t)
  else:
    left = cal_pod(0, "recalibrating", _ramp(t, 5.0, done, 0, 99), ("mountChanged",), mountEvents=1)
    zone = _zone(None, t - 5.0)
  return PodScene(True, [link_pod(0), link_pod(1)], [left, cal_pod(1)], tracks(zone, ("free", "none", 10.0)))


def redo(t: float) -> PodScene:
  left = cal_pod(0, "recalibrating", 60, ("redoRequested",))
  return PodScene(True, [link_pod(0), link_pod(1)], [left, cal_pod(1)], tracks(_zone(None, t), ("free", "none", 10.0)))


def degraded(t: float) -> PodScene:
  """Left calibrated with a reduced range; right working but its rear camera (CAM1) is down."""
  return PodScene(True, [link_pod(0), link_pod(1, faultBits=CAM1)], [cal_pod(0, cameras=REDUCED_CAMERAS), cal_pod(1)], tracks(),
                  stale_mask=0b1000)


def fault(t: float) -> PodScene:
  return PodScene(True, [link_pod(0), link_pod(1)],
                  [cal_pod(0, "invalid", 0, ("sideContradicted",), sideConfirmed=False), cal_pod(1, "invalid", 0, ("noFactoryRecord",),
                                                                                              sideConfirmed=False)],
                  tracks(("unknown", "fault", t), ("unknown", "fault", t)))


def zone_unknown(t: float) -> PodScene:
  left = ("free", "none", t) if t < 5.0 else ("unknown", "stale", t - 5.0)
  return PodScene(True, [link_pod(0), link_pod(1)], [cal_pod(0), cal_pod(1)], tracks(left, ("free", "none", 10.0)))


def occupied(t: float) -> PodScene:
  """Something in the left zone, the right one free."""
  return PodScene(True, [link_pod(0), link_pod(1)], [cal_pod(0), cal_pod(1)], tracks(("occupied", "none", t), ("free", "none", 10.0)))


def no_evidence(t: float) -> PodScene:
  """Everything works, but the left zone was not yet seen empty: not clear."""
  return PodScene(True, [link_pod(0), link_pod(1)], [cal_pod(0), cal_pod(1)], tracks(("occupied", "noEvidence", t), ("free", "none", 10.0)))


def stale(t: float) -> PodScene:
  """Working; podCalibration stops at 5 s and podLinkState at 10 s."""
  scene = _both()
  return PodScene(True, scene.link if t < 10.0 else None, scene.calibration if t < 5.0 else None, scene.tracks)


def stale_tracker(t: float) -> PodScene:
  scene = _both()
  return PodScene(True, scene.link, scene.calibration, scene.tracks if t < 5.0 else None)


def link_lost(t: float) -> PodScene:
  """Both pods calibrated; podLinkState stops at 5 s (the link daemon died) while the other daemons keep publishing."""
  scene = _both()
  return PodScene(True, scene.link if t < 5.0 else None, scene.calibration, scene.tracks)


def mixed(t: float) -> PodScene:
  """Left calibrating (55 %), right unusable."""
  return PodScene(True, [link_pod(0), link_pod(1)],
                  [cal_pod(0, "calibrating", 55), cal_pod(1, "invalid", 0, ("tiltedDown",), cameras=({"mountBand": 2}, {"mountBand": 2}))],
                  tracks(_zone(None, t), ("unknown", "fault", t)))


SCENES: dict[str, Callable[[float], PodScene]] = {
  "off": off, "gray": gray, "one_calibrating": one_calibrating, "calibrating_done": calibrating_done, "working": working, "moved": moved,
  "redo": redo, "degraded": degraded, "fault": fault, "zone_unknown": zone_unknown, "stale": stale, "stale_tracker": stale_tracker,
  "link_lost": link_lost, "mixed": mixed, "occupied": occupied, "no_evidence": no_evidence,
}

# The times a picture is taken at (scene time, seconds): (label, t, live). `live` runs the scene in real time up to t so that a
# service that stops really goes stale; the others hold the scene at t.
PICTURES: dict[str, tuple[tuple[str, float, bool], ...]] = {
  "off": (("", 3.0, False),), "gray": (("", 3.0, False),), "one_calibrating": (("", 6.0, False),),
  "calibrating_done": (("3s", 3.0, False), ("6s", 6.0, False), ("9s", 9.0, False)), "working": (("", 3.0, False),),
  "moved": (("3s", 3.0, False), ("8s", 8.0, False), ("16s", 16.0, False)), "redo": (("", 3.0, False),), "degraded": (("", 3.0, False),),
  "fault": (("", 3.0, False),), "zone_unknown": (("3s", 3.0, False), ("9s", 9.0, False)),
  "stale": (("3s", 3.0, False), ("13s", 13.0, True)), "stale_tracker": (("8s", 8.0, True),), "link_lost": (("8s", 8.0, True),),
  "mixed": (("", 3.0, False),), "occupied": (("", 3.0, False),), "no_evidence": (("", 3.0, False),),
}


def _set(builder, values: dict) -> None:
  for key, value in values.items():
    if isinstance(value, dict):
      _set(getattr(builder, key), value)
    else:
      setattr(builder, key, value)


def preference_bytes(scene: PodScene) -> bytes:
  """The saved `SidePodPreferences` document for the scene (valid for starpilot.sidepod.preferences.decode)."""
  from openpilot.starpilot.sidepod import preferences as P
  pods = tuple((SERIALS[i], P.PodEntry(SIDES[i])) for i in range(2))
  return P.encode(P.Preferences(enabled=scene.enabled, pods=pods))


def preference_value(scene: PodScene) -> dict:
  """The same document as a JSON value, the type of the Params key."""
  import json
  return json.loads(preference_bytes(scene))


def link_message(scene: PodScene):
  msg = messaging.new_message("podLinkState", valid=True)
  state = msg.podLinkState
  state.version = 1
  items = state.init("pods", len(scene.link or []))
  for item, values in zip(items, scene.link or [], strict=True):
    _set(item, values)
  return msg


def calibration_message(scene: PodScene):
  msg = messaging.new_message("podCalibration", valid=True)
  state = msg.podCalibration
  state.version = 2
  state.commaCalibrated = True
  items = state.init("pods", len(scene.calibration or []))
  for item, values in zip(items, scene.calibration or [], strict=True):
    values = dict(values)
    reasons, cameras = values.pop("reasons", []), values.pop("cameras", [])
    requirements, waiting = values.pop("requirements", []), values.pop("waitingFor", [])
    _set(item, values)
    for name, entries in (("reasons", reasons), ("waitingFor", waiting)):
      lst = item.init(name, len(entries))
      for i, entry in enumerate(entries):
        lst[i] = entry
    item.init("cameras", len(cameras))
    for i, camera in enumerate(cameras):
      _set(item.cameras[i], camera)
    item.init("requirements", len(requirements))
    for i, row in enumerate(requirements):
      _set(item.requirements[i], row)
  return msg


def _boot_ns() -> int:
  """The boot clock, on which podtrackd states a zone's verdict time (no pod import: messages are built without the pod code)."""
  return time.clock_gettime_ns(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))


def tracks_message(scene: PodScene):
  msg = messaging.new_message("podTracks", valid=True)
  state = msg.podTracks
  state.version = 1
  state.validTimeNs = msg.logMonoTime
  state.health.staleCameraMask = scene.stale_mask
  for name in SIDES:
    zone_state, reason, lasted = (scene.tracks or {}).get(name, ("unknown", "none", 0.0))
    zone = getattr(state, name)
    zone.state, zone.reason, zone.calibrationMeasured = zone_state, reason, scene.measured
    zone.sinceNs = max(1, msg.logMonoTime - int(lasted * 1e9))
    zone.verdictTimeNs = 0 if zone_state == "unknown" else _boot_ns()     # as podtrackd states it
    zone.rangeCoversZone = bool(getattr(scene, "range_covers", True))
  return msg


BUILDERS = {"podLinkState": ("link", link_message), "podCalibration": ("calibration", calibration_message), "podTracks": ("tracks", tracks_message)}


def messages_at(name: str, t: float) -> dict[str, object]:
  """The messages a scene publishes at scene time `t`: service -> message, omitting the services that are silent then."""
  scene = SCENES[name](t)
  return {service: build(scene) for service, (attribute, build) in BUILDERS.items() if getattr(scene, attribute) is not None}
