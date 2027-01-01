"""World helper (design W-DIFF, the lane-change scene): the REAL stock `DesireHelper` driven through modeld's REAL hook (`pod_isolation.resolve`
on `stock_api.blindspot_sample`, the real `PodBlindspot` with the real Params preference) over a scripted lane change, and the stock outputs that
modeld writes from it (modelV2.meta.laneChangeState / laneChangeDirection, the laneChangeAssistWire bytes, and the desire that is an INPUT of the
driving model). usage: lane_scene.py <mode> <out.json>
  stock          the pod package is not importable (the stock fork)
  off            package present, preference blockLaneChange false, the pod reports an occupied zone
  off_unmeasured the same with a pod on the left whose calibration is not measured
  on_occupied    preference on, the pod reports the left zone occupied from a measured calibration
  on_free        preference on, the pod reports every zone free
  on_unmeasured  preference on, a pod on the left whose calibration is not measured (its zone says occupied)
  on_no_pod      preference on, no pod on the left: `disconnected`, not calibrated
  on_stale       preference on, occupied but every message is old (above 300 ms)
Scene: 30 m/s, lateral active and engaged, auto lane change on, left blinker from frame 10, lane evidence present, 160 frames of 50 ms.
"""
import json
import sys
import time
from types import SimpleNamespace

mode, out = sys.argv[1], sys.argv[2]
if mode == "stock":
  from openpilot.starpilot.sidepod.tests.isolation.helpers import block_import  # noqa: F401  (installs the finder)

from openpilot.cereal import log, messaging
from openpilot.common import pod_isolation
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
from openpilot.starpilot.lateral.lane_change_status_wire import (Direction, LaneChangeStatus, Phase, encode_optional)

PREFS = {"version": 1, "enabled": True, "mode": "active", "video": "record", "codec": "h265", "ml": True, "imu": True, "linkBudgetKbps": 120000,
         "blockLaneChange": mode.startswith("on"), "asymmetryNs": 0, "pods": {}}
Params().put("SidePodPreferences", PREFS, block=True)

hook = pod_isolation.resolve("blindspot_sample", None, warm="blindspot_init")        # as modeld does at its initialisation
DH = DesireHelper(LaneChangePolicy(enabled=True, auto_lane_change=True, auto_delay_s=1.0, one_per_signal=True, turn_signal_guidance=True))
msg = messaging.new_message("podTracks")
pt = msg.podTracks
pt.left.state = "free" if mode == "on_free" else "occupied"
pt.right.state = "free"
pt.left.sight = pt.right.sight = "alive"        # without it no `free` releases the automatic change
pt.left.calibrationMeasured = mode not in ("off_unmeasured", "on_unmeasured", "on_no_pod")
if mode == "on_no_pod":
  pt.left.state, pt.left.reason = "unknown", "disconnected"
pt.right.calibrationMeasured = True

class SM(dict):
  """The part of SubMaster the hook reads: sm['podTracks'] and sm.logMonoTime['podTracks']."""
  def __init__(self, data, mono):
    super().__init__(data)
    self.logMonoTime = mono


PHASE = {"manualRequired": Phase.MANUAL_REQUIRED, "waitingForDelay": Phase.WAITING_FOR_DELAY, "laneUnavailable": Phase.LANE_UNAVAILABLE,
         "blindspotBlocked": Phase.BLINDSPOT_BLOCKED}
frames = []
for f in range(160):
  now = 10_000_000_000 + f * 50_000_000
  pt.left.verdictTimeNs = pt.right.verdictTimeNs = time.clock_gettime_ns(time.CLOCK_BOOTTIME)    # as podtrackd states it
  sm = SM({"podTracks": pt}, {"podTracks": now - (500_000_000 if mode == "on_stale" else 10_000_000)})
  CS = SimpleNamespace(vEgo=30.0, leftBlinker=f >= 10, rightBlinker=False, steeringPressed=False, steeringTorque=0.0, leftBlindspot=False, rightBlindspot=False)
  DH.update(CS, True, 0.5 if f < 100 else 0.0, auto_evidence=True, engaged=True, pod_blindspot=hook(sm, now))
  direction = (Direction.LEFT if DH.lane_change_direction == log.LaneChangeDirection.left else
               Direction.RIGHT if DH.lane_change_direction == log.LaneChangeDirection.right else Direction.NONE)
  wire = encode_optional(LaneChangeStatus("scene", f, f, 1_000_000 + f, now, now + 150_000_000, PHASE[DH.auto_status], direction, True, True))
  frames.append({"modelV2.meta.laneChangeState": int(DH.lane_change_state), "modelV2.meta.laneChangeDirection": int(DH.lane_change_direction),
                 "laneChangeAssistWire": wire.hex() if wire else None, "desire (driving model input)": int(DH.desire)})
json.dump(frames, open(out, "w"))
