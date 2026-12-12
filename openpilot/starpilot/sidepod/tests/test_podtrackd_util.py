"""Helpers of the podtrackd tests (no tests in here): message builders, a fake bus clock and a fake tracker core."""
# ruff: noqa: C408
import json
from pathlib import Path
import time

import numpy as np

from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import calibration, podtrackd
from openpilot.starpilot.sidepod.preferences import PodEntry, Preferences
from openpilot.starpilot.sidepod.track.types import Health, LaneBoundaryOut, SideZoneOut, TrackerOutput

EXAMPLE = Path(__file__).parent.parent / "examples" / "dev_rig_left.json"
MS = 1_000_000
T0 = 1_000_000 * 1_000_000_000          # an arbitrary boot time, ns


def mirror(doc):
  """the right-pod geometry of a left-pod calibration document: y and yaw change sign."""
  doc = json.loads(json.dumps(doc))
  for c in doc["cameras"]:
    c["extrinsics"]["position"][1] = -c["extrinsics"]["position"][1]
    c["extrinsics"]["yawDeg"] = -c["extrinsics"]["yawDeg"]
  return doc


def example_document(serial, side=None, provenance=None):
  """the example file for `serial`; the side follows the serial ('R...' is the right pod) unless given."""
  doc = json.loads(EXAMPLE.read_text())
  doc["serial"] = serial
  if provenance:
    doc["provenance"] = provenance
  return mirror(doc) if (side or ("right" if serial.startswith("R") else "left")) == "right" else doc


def example_calibration(serial, side=None, provenance=None):
  return calibration.parse(example_document(serial, side, provenance))


def prefs(left="LSER", right="RSER", calibrated=(True, True)):
  pods = []
  if left:
    pods.append((left, PodEntry("left", f"{left}.json" if calibrated[0] else None)))
  if right:
    pods.append((right, PodEntry("right", f"{right}.json" if calibrated[1] else None)))
  return Preferences(enabled=True, pods=tuple(sorted(pods)))


def loader(name, serial):
  return example_calibration(serial)


def link_msg(pods, now_ns=None):
  """pods: list of dict(serial, connected=True, state='active', fault=0, sync='locked', bound=100_000)."""
  m = messaging.new_message("podLinkState")
  ls = m.podLinkState
  ls.version = 1
  lst = ls.init("pods", len(pods))
  for i, (o, p) in enumerate(zip(lst, pods, strict=True)):
    o.slot = i
    o.serial = p["serial"]
    o.connected = p.get("connected", True)
    o.state = p.get("state", "active")
    o.faultBits = p.get("fault", 0)
    o.sync.state = p.get("sync", "locked")
    o.sync.boundNs = p.get("bound", 100_000)
  return m


def gyro_msg(x=0.0, y=0.0, z=0.0, t_ns=None, event_ns=None):
  """t_ns: the message's logMonoTime (the clock of its publisher); event_ns: the sensor event's own timestamp (default = t_ns)."""
  m = messaging.new_message("gyroscope")
  m.gyroscope.init("gyro").v = [float(x), float(y), float(z)]
  if t_ns is not None:
    m.logMonoTime = int(t_ns)
    m.gyroscope.timestamp = int(t_ns if event_ns is None else event_ns)
  return m


def prime_bias(daemon, bias=0.0, seconds=3.0, end_ns=T0 - 1000 * MS):
  """a standstill window (gyroscope ~104 Hz, carState 100 Hz, car at rest) that ends `end_ns`: the daemon then has a bias estimate and
  trusts its gyroscope (without one it uses carState's yaw rate).  Used by tests that start 'driving' at T0."""
  t = end_ns - int(seconds * 1e9)
  next_g = next_c = t
  while t < end_ns:
    if t >= next_g:
      daemon.on_gyro(gyro_msg(0.0, 0.0, -bias, t), t)
      next_g += 9_615_385
    if t >= next_c:
      daemon.on_car_state(car_msg(t, v=0.0, yaw_rate=0.0, standstill=True), t)
      next_c += 10 * MS
    t += MS


def extrinsics_msg(rpy=None, calibrated=True):
  m = messaging.new_message("extrinsicsCalibration")
  m.extrinsicsCalibration.calStatus = "calibrated" if calibrated else "uncalibrated"
  if rpy is not None:
    m.extrinsicsCalibration.rpyCalib = [float(v) for v in rpy]
  return m


def imu_msg(side, sample_ns, accel):
  """one batch: sample times (boot ns) and one accel vector per sample."""
  m = messaging.new_message("podImu")
  b = m.podImu
  b.version = 1
  b.pod = 0 if side == "left" else 1
  b.side = side
  b.timesConverted = True
  b.syncState = "locked"
  b.syncBoundNs = 100_000
  b.sampleNs = list(sample_ns)
  b.accel = [float(v) for a in accel for v in a]
  return m


def det_msg(side, cam, frame_id, mid_ns, dets=(), sync="locked", bound=100_000, converted=True, mid_valid=True):
  """dets: list of (cls name, score, [x]*5, [y]*5, [vis]*5)."""
  m = messaging.new_message("podDetections")
  d = m.podDetections
  d.version = 1
  d.pod = 0 if side == "left" else 1
  d.side = side
  d.cam = cam
  d.frameId = frame_id
  d.timesConverted = converted
  d.midExposureValid = mid_valid
  d.midExposureNs = mid_ns
  d.syncState = sync
  d.syncBoundNs = bound
  lst = d.init("detections", len(dets))
  for o, (cls, score, kx, ky, vis) in zip(lst, dets, strict=True):
    o.cls, o.score = cls, score
    o.kpX, o.kpY, o.kpVisibility = kx, ky, vis
  return m


def lane_msg(side, cam, frame_id, mid_ns, lines=(), sync="locked", bound=100_000):
  m = messaging.new_message("podLanes")
  d = m.podLanes
  d.version = 1
  d.pod = 0 if side == "left" else 1
  d.side = side
  d.cam = cam
  d.frameId = frame_id
  d.timesConverted = True
  d.midExposureValid = True
  d.midExposureNs = mid_ns
  d.syncState = sync
  d.syncBoundNs = bound
  lst = d.init("lines", len(lines))
  for o, (kind, score, xs, ys) in zip(lst, lines, strict=True):
    o.kind, o.score, o.xs, o.ys = kind, score, xs, ys
  return m


def car_msg(t_ns, v=10.0, yaw_rate=0.003, standstill=False):
  m = messaging.new_message("carState")
  m.logMonoTime = t_ns
  m.carState.vEgo = v
  m.carState.yawRate = yaw_rate
  m.carState.standstill = standstill
  return m


CAR_KP = ([700.0, 760.0, 760.0, 700.0, 730.0], [500.0, 500.0, 440.0, 440.0, 470.0], [1.0] * 5)


def car_det(x_off=0.0):
  kx, ky, vis = CAR_KP
  return ("car", 0.9, [x + x_off for x in kx], ky, vis)


def feed_stream(daemon, t_start_ns, t_end_ns, step_ns=5 * MS, cameras=(("left", 0), ("left", 1), ("right", 0), ("right", 1)),
                period_ns=50 * MS, latency_ns=15 * MS, dets=None, process=True, sync="locked", bound=100_000, on_tick=None,
                car_hz_ns=10 * MS, link_every_ns=500 * MS, link_pods=None, car=True, imu=None, imu_until=None, standstill=False,
                mono_offset_ns=0, lanes=True, yaw_rate=0.003):
  """drive the daemon on a simulated clock: cameras at 20 Hz (phase-shifted), car 100 Hz, link 2 Hz.  Returns the sim end time.
  mono_offset_ns: the car messages are stamped on a clock that is this far BEHIND the boot clock (the caller tells the daemon)."""
  link_pods = link_pods if link_pods is not None else [dict(serial="LSER"), dict(serial="RSER")]
  frame_ids = dict.fromkeys(cameras, 0)
  next_cam = {c: t_start_ns + i * 11 * MS for i, c in enumerate(cameras)}
  next_car, next_link = t_start_ns, t_start_ns
  t = t_start_ns
  while t < t_end_ns:
    if t >= next_link:
      daemon.on_link_state(link_msg(link_pods), t)
      next_link += link_every_ns
    if imu is not None and t % (10 * MS) < step_ns and (imu_until is None or t < imu_until):
      for side in ("left", "right"):
        daemon.on_imu(imu_msg(side, [t], [imu]), t)
    if car and t >= next_car:
      daemon.on_car_state(car_msg(t - mono_offset_ns, yaw_rate=yaw_rate, standstill=standstill), t)
      next_car += car_hz_ns
    for c in cameras:
      mid = next_cam[c]
      if t >= mid + latency_ns:
        frame_ids[c] += 1
        side, cam = c
        ds = dets(c, mid) if dets else []
        daemon.on_detections(det_msg(side, cam, frame_ids[c], mid, ds, sync, bound), t)
        if lanes:
          daemon.on_lanes(lane_msg(side, cam, frame_ids[c], mid, (), sync, bound), t)
        next_cam[c] += period_ns
    daemon.tick(t)
    if process:
      while daemon.process_one():
        pass
    if on_tick:
      on_tick(t)
    t += step_ns
  return t


class FakeCore:
  """records what it was given; zone states from `zones` (dict side -> state)."""
  instances = []

  def __init__(self, config=None, calibs=(), cost_s=0.0, zones=None):
    self.calls = []
    self.gravity = []
    self.cost_s = cost_s
    self.zones = zones if zones is not None else {"left": "free", "right": "free"}
    self.calibs = list(calibs)
    self.cams = [c.name for c in calibs]
    self.ego_t = []          # ego sample times (s) in the order given
    self.lanes_none = []     # (cam, lanes is None) per frame
    FakeCore.instances.append(self)

  def step(self, t, meas, ego):
    self.calls.append((t, [(f.cam, f.t, len(f.detections)) for f in meas.frames], len(ego)))
    self.ego_t += [e.t for e in ego]
    self.lanes_none += [(f.cam, f.lanes is None) for f in meas.frames]
    self.gravity.append([(f.cam, None if f.gravity_cam is None else np.asarray(f.gravity_cam)) for f in meas.frames])
    if self.cost_s:
      time.sleep(self.cost_s)
    zones = {s: SideZoneOut(s, st, 0.9 if st == "occupied" else 0.0, st == "occupied", (7,) if st == "occupied" else (), None, "lane", False)
             for s, st in self.zones.items()}
    x = np.arange(-20.0, 40.1, 1.0)
    lanes = [LaneBoundaryOut(k, x, np.full(len(x), 1.7), np.full(len(x), 0.01), np.ones(len(x), bool)) for k in ("L2", "L1", "R1", "R2")]
    return TrackerOutput(t, [], lanes, lanes[:2], zones, Health(t, len(self.calls), 0, 0, len(meas.frames), {}, 0.0, False, {}))


def fake_factory(**kw):
  def make(config, calibs, which=None):
    return FakeCore(config, calibs, **kw), "python"
  return make


def new_daemon(**kw):
  p = kw.pop("prefs", prefs())
  factory = kw.pop("core_factory", fake_factory())
  d = podtrackd.PodTrackDaemon(p, loader, core_factory=factory, **kw)
  return d


def zone(msg, side):
  z = getattr(msg.podTracks, side)
  return str(z.state), str(z.reason)
