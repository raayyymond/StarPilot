"""Per-car body edges and the position priors of the pods (design 3.6).

`starpilot/sidepod/car_mount.json`, keyed by `carFingerprint` (plus the key `generic`):
  frontEdgeFromFrontAxleM, rearEdgeFromRearAxleM (both positive), bodyWidthAtPodM (outer body width above the front tyre = the
  pod-to-pod distance), source (text), version (1).  A car entry whose three values are all null is a placeholder to fill and
  loads as unlisted.  `generic` also carries frontEdgeStdM, rearEdgeStdM, bodyWidthStdM.

Strict: a malformed entry (wrong keys, wrong types, out-of-range or mixed null / numeric values, other version) is not used; the car
then gets the generic values and `reason` says why.  A listed car gets edge and y sigmas of 0.03 m, the generic entry its own;
being listed never changes how far the calibration is trusted (design 3.6).
"""
from dataclasses import dataclass, field
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PATH = os.path.join(os.path.dirname(HERE), "car_mount.json")
VERSION = 1
MAX_BYTES = 65536
LISTED_STD_M = 0.03
HEIGHT_M, HEIGHT_STD_M = 0.90, 0.10
X_STD_M = 0.30                       # the front axle is the prior of x, whatever the car
GENERIC_WHEELBASE_M, GENERIC_WHEELBASE_STD_M = 2.7, 0.5     # only when the caller's wheelbase is garbage
WHEELBASE_RANGE_M = (1.5, 4.5)
RANGES = {"frontEdgeFromFrontAxleM": (0.2, 2.5), "rearEdgeFromRearAxleM": (0.2, 3.0), "bodyWidthAtPodM": (1.3, 2.6)}
STD_KEYS = {"frontEdgeFromFrontAxleM": "frontEdgeStdM", "rearEdgeFromRearAxleM": "rearEdgeStdM", "bodyWidthAtPodM": "bodyWidthStdM"}
GENERIC_BUILTIN = {"frontEdgeFromFrontAxleM": 0.90, "frontEdgeStdM": 0.12, "rearEdgeFromRearAxleM": 1.05, "rearEdgeStdM": 0.15,
                   "bodyWidthAtPodM": 1.84, "bodyWidthStdM": 0.12, "source": "built in", "version": VERSION}


@dataclass(frozen=True)
class CarEntry:
  front_edge_m: float
  front_std_m: float
  rear_edge_m: float
  rear_std_m: float
  width_m: float
  width_std_m: float
  source: str = ""
  listed: bool = False


@dataclass(frozen=True)
class ZoneEdges:
  """values for ZoneConfig, padded toward `occupied` (design 8.3): ego_front, ego_rear (negative), ego_half_width, lat_max_extra"""
  ego_front: float
  ego_rear: float
  ego_half_width: float
  lat_max_extra: float


@dataclass(frozen=True)
class CarPriors:
  listed: bool
  reason: str                       # why a car that was asked for is not listed ("" when listed, or when no fingerprint was asked for)
  source: str
  wheelbase_m: float
  x_m: float                        # prior of the pod's x in V: the front axle
  x_std_m: float
  y_half_m: float                   # half the body width at the pod: |y| of the pod
  y_std_m: float
  height_m: float
  height_std_m: float
  front_edge_m: float               # from the front axle
  front_std_m: float
  rear_edge_m: float                # from the rear axle
  rear_std_m: float
  wheelbase_known: bool = True      # False: the wheelbase was missing or garbage and 2.7 m (sigma 0.5 m) stands in for it

  def zone_edges(self):
    return ZoneEdges(ego_front=self.wheelbase_m + self.front_edge_m + self.front_std_m,
                     ego_rear=-(self.rear_edge_m + self.rear_std_m),
                     ego_half_width=self.y_half_m - self.y_std_m,
                     lat_max_extra=2.0 * self.y_std_m)


def zone_config(priors, base=None):
    """The ego car's zone for the tracker (design 8.3), built from the car's BODY edges, padded toward `occupied` by their sigmas.

    The body is described in its own frame first: x = 0 at the rear edge of the body, x = length at the front edge, y = 0 at the centre line.
    `body_x_to_frame` is the ONE transform to the frame the tracker works in (today the vehicle frame, origin on the rear-axle centre: the
    rear edge sits `rear_edge` behind the origin).  Moving the origin (owner question open) is a change of that function only."""
    from dataclasses import replace
    from openpilot.starpilot.sidepod.track.zone import ZoneConfig
    base = base or ZoneConfig()
    e = priors
    length = e.rear_edge_m + e.wheelbase_m + e.front_edge_m              # body rear edge .. body front edge
    pad_rear, pad_front, pad_side = e.rear_std_m, e.front_std_m, e.y_std_m
    if not e.wheelbase_known:
      pad_front += GENERIC_WHEELBASE_STD_M       # the front edge is the wheelbase away from the rear axle: a missing wheelbase errs long (toward occupied)

    def body_x_to_frame(x_body):
      return x_body - e.rear_edge_m                                      # rear-axle origin: the rear body edge is at -rear_edge

    return replace(base,
                   ego_front=body_x_to_frame(length + pad_front),
                   ego_rear=body_x_to_frame(-pad_rear),
                   ego_half_width=e.y_half_m - pad_side,
                   lat_max=base.lat_max + 2.0 * pad_side)


def zone_envelope(a, b):
    """the outer envelope of two zones (per edge the one that reaches farther toward `occupied`): the front and rear edges, the inner edge toward the
    car (smaller half width) and the outer lateral edge.  Everything else (hold times, margins) is a's."""
    from dataclasses import replace
    hw = min(a.ego_half_width, b.ego_half_width)
    outer = max(a.ego_half_width + a.lat_max, b.ego_half_width + b.lat_max)
    return replace(a, ego_front=max(a.ego_front, b.ego_front), ego_rear=min(a.ego_rear, b.ego_rear), ego_half_width=hw, lat_max=outer - hw)


@dataclass
class CarTable:
  generic: CarEntry
  cars: dict = field(default_factory=dict)         # fingerprint -> CarEntry (listed only)
  reasons: dict = field(default_factory=dict)      # fingerprint -> why the entry is not used
  file_reason: str = ""                            # "" or why the whole file was not used (generic only then)


def _num(v, lo, hi):
  return type(v) in (int, float) and not isinstance(v, bool) and math.isfinite(v) and lo <= v <= hi


def _entry(doc, generic):
  """-> (CarEntry or None, reason).  None with reason "to fill" for an all-null placeholder."""
  need = {"frontEdgeFromFrontAxleM", "rearEdgeFromRearAxleM", "bodyWidthAtPodM", "source", "version"}
  if generic:
    need |= set(STD_KEYS.values())
  if type(doc) is not dict or set(doc) != need:
    return None, "unexpected keys"
  if doc["version"] != VERSION or type(doc["version"]) is not int or type(doc["source"]) is not str or not doc["source"]:
    return None, "bad version or source"
  vals = [doc[k] for k in RANGES]
  if not generic and all(v is None for v in vals):
    return None, "to fill"
  for k, (lo, hi) in RANGES.items():
    if not _num(doc[k], lo, hi):
      return None, f"{k} missing or out of range"
  std = {k: (doc[s] if generic else LISTED_STD_M) for k, s in STD_KEYS.items()}
  if not all(_num(s, 0.005, 0.5) for s in std.values()):
    return None, "bad sigma"
  return CarEntry(float(doc["frontEdgeFromFrontAxleM"]), float(std["frontEdgeFromFrontAxleM"]),
                  float(doc["rearEdgeFromRearAxleM"]), float(std["rearEdgeFromRearAxleM"]),
                  float(doc["bodyWidthAtPodM"]), float(std["bodyWidthAtPodM"]), doc["source"], not generic), ""


def _builtin_generic():
  return _entry(GENERIC_BUILTIN, True)[0]


def parse(document):
  """dict -> CarTable (never raises)"""
  if type(document) is not dict:
    return CarTable(_builtin_generic(), file_reason="not an object")
  table = CarTable(_builtin_generic())
  if "generic" in document:
    g, why = _entry(document["generic"], True)
    if g is None:
      table.file_reason = f"generic entry: {why}"
    else:
      table.generic = g
  else:
    table.file_reason = "no generic entry"
  for fp, doc in document.items():
    if fp == "generic":
      continue
    if type(fp) is not str or not fp:
      continue
    e, why = _entry(doc, False)
    if e is None:
      table.reasons[fp] = why
    else:
      table.cars[fp] = e
  return table


def load(path=DEFAULT_PATH):
  """-> CarTable; an unreadable or malformed file gives the built-in generic entry and `file_reason`"""
  try:
    with open(path, "rb") as f:
      raw = f.read(MAX_BYTES + 1)
    if len(raw) > MAX_BYTES:
      return CarTable(_builtin_generic(), file_reason="file too large")
    return parse(json.loads(raw))
  except (OSError, ValueError, UnicodeDecodeError) as e:
    return CarTable(_builtin_generic(), file_reason=f"unreadable: {type(e).__name__}")


def priors(table, fingerprint, wheelbase_m):
  """Position priors and zone edges of a car.  A wheelbase outside 1.5-4.5 m (or not a number) is replaced by 2.7 m with sigma 0.5 m."""
  entry, reason = table.generic, ""
  if type(fingerprint) is str and fingerprint in table.cars:
    entry = table.cars[fingerprint]
  elif type(fingerprint) is not str or not fingerprint:
    reason = "no car fingerprint"
  else:
    reason = table.reasons.get(fingerprint, "not in the table")
  if table.file_reason:
    reason = reason or table.file_reason
  wb, x_std, known = wheelbase_m, X_STD_M, True
  if not _num(wb, *WHEELBASE_RANGE_M):
    wb, x_std, reason, known = GENERIC_WHEELBASE_M, GENERIC_WHEELBASE_STD_M, reason or "bad wheelbase", False
  return CarPriors(entry.listed, reason, entry.source, float(wb), float(wb), x_std, entry.width_m / 2.0, entry.width_std_m / 2.0 if not entry.listed else LISTED_STD_M,
                   HEIGHT_M, HEIGHT_STD_M, entry.front_edge_m, entry.front_std_m, entry.rear_edge_m, entry.rear_std_m, known)
