"""Test helpers of podcalibd: message makers (plain float64 doubles for the exact parity runs, real capnp messages for the wire tests), a fake
Params, a daemon factory, and the recorder / replayer that drives the daemon from the library's own simulator scenarios (podcal_sim.drive)."""
# ruff: noqa: C408
import sys
from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np

from openpilot.starpilot.sidepod import podcalibd
from openpilot.starpilot.sidepod.podcal import frames
from openpilot.starpilot.sidepod.podcal.facade import PodCalibrator
from openpilot.starpilot.sidepod.podcal.lane_range import PRODUCT_LANE_MODEL_ID
from openpilot.starpilot.sidepod.preferences import Preferences

MS = 1_000_000
T0 = 100_000 * MS


def ns_of(t):
  """the daemon's quantisation of a time in seconds"""
  return int(round(float(t) * 1e9))


class FakeParams:
  def __init__(self, **kw):
    self.values = dict(kw)
    self.puts = []

  def get(self, key):
    return self.values.get(key)

  def put(self, key, value):
    self.puts.append((key, value))
    self.values[key] = value


def prefs(**pods):
  """Preferences with pods = {serial: 'left' | 'right'} listed"""
  from openpilot.starpilot.sidepod.preferences import PodEntry
  return replace(Preferences(enabled=True), pods=tuple(sorted((s, PodEntry(side)) for s, side in pods.items())))


def new_daemon(params=None, read_prefs=None, factory=("design", 0), t0=T0, redo_state_path=None, **kw):
  params = params if params is not None else FakeParams()
  d = podcalibd.PodCalibDaemon(params, read_prefs=read_prefs, clock_ns=lambda: t0, factory_of=(lambda lp: factory) if factory != "link" else None,
                               redo_state_path=redo_state_path, now_ns=t0, **kw)
  return d


# ======================================================================================== message makers
def _real(name):
  from openpilot.cereal import messaging
  return messaging.new_message(name)


def link_msg(pods, real=False):
  """pods: [dict(serial, slot=0, connected=True, up=0, applied=None | 0 | 1 | 2 (valid effective side), sync='locked', bound=1000, state='active',
  factory=(factoryState name, factoryRecord bytes, factoryCrc))].  A pod without `factory` carries no factory fields: a plain object lacks the
  attributes and a capnp message reads the defaults, which is what an old podlinkd's message looks like.
  cameras=[(cam, "forward" | "rear", width, height)] (absent: the message lists none)."""
  if real:
    m = _real("podLinkState")
    lst = m.podLinkState.init("pods", len(pods))
    for o, p in zip(lst, pods, strict=True):
      o.serial, o.slot, o.connected, o.linkUpCount = p["serial"], p.get("slot", 0), p.get("connected", True), p.get("up", 0)
      o.state, o.sync.state, o.sync.boundNs = p.get("state", "active"), p.get("sync", "locked"), p.get("bound", 1000)
      if p.get("applied") is not None:
        o.effectiveConfig.valid, o.effectiveConfig.side = True, p["applied"]
      if p.get("factory") is not None:
        o.factoryState, o.factoryRecord, o.factoryCrc = p["factory"]
      if p.get("cameras") is not None:
        for co, (cam, position, width, height) in zip(o.init("cameras", len(p["cameras"])), p["cameras"], strict=True):
          co.cam, co.position, co.width, co.height = cam, position, width, height
    return m
  lst = []
  for p in pods:
    lst.append(NS(serial=p["serial"], slot=p.get("slot", 0), connected=p.get("connected", True), linkUpCount=p.get("up", 0), state=p.get("state", "active"),
                  sync=NS(state=p.get("sync", "locked"), boundNs=p.get("bound", 1000)),
                  effectiveConfig=NS(valid=p.get("applied") is not None, side=p.get("applied") or 0),
                  cameras=[NS(cam=c, position=pos, width=w, height=h) for c, pos, w, h in p.get("cameras") or ()]))
    if p.get("factory") is not None:
      lst[-1].factoryState, lst[-1].factoryRecord, lst[-1].factoryCrc = p["factory"]
  return NS(podLinkState=NS(pods=lst))


def imu_msg(slot, t_ns, accel, gyro, real=False, sync="locked", converted=True):
  """one batch; t_ns, accel, gyro are lists (n samples; accel / gyro flat 3n lists or n 3-vectors)"""
  t_ns = list(t_ns) if isinstance(t_ns, (list, tuple)) else [t_ns]
  flat = lambda v: [float(x) for s in v for x in s] if v and hasattr(v[0], "__len__") else [float(x) for x in v]      # noqa: E731
  if real:
    m = _real("podImu")
    b = m.podImu
    b.pod, b.timesConverted, b.syncState, b.sampleNs, b.accel, b.gyro = slot, converted, sync, t_ns, flat(accel), flat(gyro)
    return m
  return NS(podImu=NS(pod=slot, timesConverted=converted, syncState=sync, sampleNs=t_ns, accel=flat(accel), gyro=flat(gyro)))


def lanes_msg(slot, cam, mid_ns, lines, side="unassigned", real=False, sync="locked", converted=True, valid=True, model=PRODUCT_LANE_MODEL_ID):
  """lines: [(kind, score, xs, ys)]"""
  if real:
    m = _real("podLanes")
    b = m.podLanes
    b.pod, b.cam, b.side, b.midExposureNs, b.timesConverted, b.midExposureValid, b.syncState = slot, cam, side, mid_ns, converted, valid, sync
    b.modelId = model
    lst = b.init("lines", len(lines))
    for o, (kind, score, xs, ys) in zip(lst, lines, strict=True):
      o.kind, o.score, o.xs, o.ys = kind, score, list(xs), list(ys)
    return m
  return NS(podLanes=NS(pod=slot, cam=cam, side=side, modelId=model, midExposureNs=mid_ns, timesConverted=converted, midExposureValid=valid, syncState=sync,
                        lines=[NS(kind=k, score=s, xs=list(x), ys=list(y)) for k, s, x, y in lines]))


GEARS = {True: "drive", False: "reverse"}


def car_msg(t_ns, v=10.0, standstill=False, forward=True, steer=0.0, blinker=False, real=False, gear=None):
  gear = gear if gear is not None else GEARS[forward]
  if real:
    m = _real("carState")
    m.logMonoTime = t_ns
    c = m.carState
    c.vEgo, c.standstill, c.gearShifter, c.steeringAngleDeg, c.leftBlinker = v, standstill, gear, steer, blinker
    return m
  return NS(logMonoTime=t_ns, carState=NS(vEgo=v, standstill=standstill, gearShifter=gear, steeringAngleDeg=steer, leftBlinker=blinker, rightBlinker=False))


def car_params_msg(fingerprint="", wheelbase=2.7, real=False):
  if real:
    m = _real("carParams")
    m.carParams.carFingerprint, m.carParams.wheelbase = fingerprint, wheelbase
    return m
  return NS(carParams=NS(carFingerprint=fingerprint, wheelbase=wheelbase))


def extrinsics_msg(rpy=(0.0, 0.0, 0.0), status="calibrated", real=False):
  if real:
    m = _real("extrinsicsCalibration")
    m.extrinsicsCalibration.calStatus, m.extrinsicsCalibration.rpyCalib = status, list(rpy)
    return m
  return NS(extrinsicsCalibration=NS(calStatus=status, rpyCalib=list(rpy)))


def model_msg(t_ns, y_left=1.8, p_left=0.9, y_right=-1.8, p_right=0.9, chi=0.0, real=False, xs=(0.0, 30.0, 100.0), eof_ns=None):
  """modelV2 with straight inner lines: the library's V frame has y LEFT, the model's y RIGHT; chi = the heading of the car against the lane.
  t_ns: when the message was sent; eof_ns: when its picture was taken (None: the same)"""
  eof = t_ns if eof_ns is None else eof_ns
  s = float(np.tan(chi))
  def line(y0): return (list(xs), [y0 + s * x for x in xs])      # noqa: E704
  rows = [line(0.0), line(-y_left), line(-y_right), line(0.0)]
  if real:
    m = _real("modelV2")
    m.logMonoTime = t_ns
    m.modelV2.timestampEof = eof
    ll = m.modelV2.init("laneLines", 4)
    for o, (x, y) in zip(ll, rows, strict=True):
      o.x, o.y = x, y
    m.modelV2.laneLineProbs = [0.0, p_left, p_right, 0.0]
    return m
  return NS(logMonoTime=t_ns, modelV2=NS(laneLines=[NS(x=x, y=y) for x, y in rows], laneLineProbs=[0.0, p_left, p_right, 0.0], timestampEof=eof))


def motion_msg(t_ns, w=(0.0, 0.0, 0.0), valid=True, real=False):
  if real:
    m = _real("deviceMotion")
    m.logMonoTime, m.valid = t_ns, valid
    a = m.deviceMotion.angularVelocityDevice
    a.x, a.y, a.z, a.valid = w[0], w[1], w[2], valid
    return m
  return NS(logMonoTime=t_ns, valid=valid, deviceMotion=NS(angularVelocityDevice=NS(x=w[0], y=w[1], z=w[2], valid=valid)))


def accel_msg(t_ns, v, real=False):
  if real:
    m = _real("accelerometer")
    m.logMonoTime = t_ns
    m.accelerometer.timestamp, m.accelerometer.acceleration.v = t_ns, [float(x) for x in v]
    return m
  return NS(logMonoTime=t_ns, accelerometer=NS(timestamp=t_ns, acceleration=NS(v=list(v))))


def gyro_msg(t_ns, v, real=False, which="gyroUncalibrated"):
  if real:
    m = _real("gyroscope")
    m.logMonoTime = t_ns
    m.gyroscope.timestamp = t_ns
    m.gyroscope.init("gyroUncalibrated").v = [float(x) for x in v]
    return m
  return NS(logMonoTime=t_ns, gyroscope=NS(timestamp=t_ns, which=lambda: which, gyroUncalibrated=NS(v=list(v))))


# ======================================================================================== a small healthy world (no simulator)
G = 9.80665


class Feeder:
  """drives a daemon with a quiet world at its real rates (comma IMU 104 Hz, pod IMU 104 Hz per pod, car 20 Hz, link 2 Hz), `real` capnp or doubles"""

  def __init__(self, daemon, serials=("P0",), real=False, t0=T0, car=True, factory=None):
    self.d, self.serials, self.real, self.t = daemon, serials, real, t0
    self.factory_at_start = dict(factory or {})         # the link state of the very first message (a daemon that starts while the pod is linked)
    self.k = 0
    self.car = car
    self.up = dict.fromkeys(serials, 0)
    self.connected = dict.fromkeys(serials, True)
    self.applied = dict.fromkeys(serials)
    self.factory = dict(self.factory_at_start)          # serial -> (factoryState, factoryRecord, factoryCrc) in the link state, absent = none published
    self.d.ingest(self.d.on_extrinsics, extrinsics_msg((0.0, 0.0, 0.0), real=real), self.t)
    self.d.ingest(self.d.on_car_params, car_params_msg(real=real), self.t)
    self.link()

  def link(self):
    pods = [dict(serial=s, slot=i, connected=self.connected[s], up=self.up[s], applied=self.applied[s], factory=self.factory.get(s))
            for i, s in enumerate(self.serials)]
    self.d.ingest(self.d.on_link_state, link_msg(pods, self.real), self.t)

  def run(self, secs, v=0.0, pod_imu=True, comma_imu=True, car=None, pod_w=None, comma_w=None, step=True):
    """feed `secs` seconds; -> the last published `msg.PodCalibration` (step_pods) when step"""
    d, real = self.d, self.real
    car = self.car if car is None else car
    out = None
    n = int(round(secs * 104))
    for _ in range(n):
      t = self.t
      if comma_imu:
        wc = np.zeros(3) if comma_w is None else np.asarray(comma_w(t / 1e9), float)
        d.ingest(d.on_accelerometer, accel_msg(t, frames.DEVICE_FROM_SENSORD.T @ np.array([0.0, 0.0, G]), real), t)
        d.ingest(d.on_gyroscope, gyro_msg(t, frames.DEVICE_FROM_SENSORD.T @ wc, real), t)
      if pod_imu:
        wp = np.zeros(3) if pod_w is None else np.asarray(pod_w(t / 1e9), float)
        for i, s in enumerate(self.serials):
          if self.connected[s]:
            d.ingest(d.on_imu, imu_msg(i, [t], [[0.0, 0.0, G]], [wp], real), t)
      if car and self.k % 5 == 0:
        d.ingest(d.on_car_state, car_msg(t, abs(v), abs(v) < 0.05, real=real), t)
      if self.k % 52 == 0:
        self.link()
      if step and self.k % 26 == 0:
        out = d.step_pods(t)
      self.k += 1
      self.t += int(1e9 / 104)
    return out


# ======================================================================================== the library's simulator -> messages
class RecCal(PodCalibrator):
  """a calibrator that records every external input of the simulator into a shared log (comma-wide inputs only from the first pod)"""

  def __init__(self, serial, log, first, **kw):
    super().__init__(serial, **kw)
    self.log, self.first = log, first

  @staticmethod
  def _arrival():
    """the simulator's event time `t` of the loop in `podcal_sim.drive` (a stamp in a fed argument may be a glitch, the arrival is not)"""
    f = sys._getframe(1)
    while f is not None:
      if f.f_code.co_name == "drive" and "ev" in f.f_locals and "t" in f.f_locals:
        return float(f.f_locals["t"])
      f = f.f_back
    raise RuntimeError("not called from podcal_sim.drive")

  def _emit(self, *ev):
    self.log.append((*ev, self._arrival()))

  def _rec(self, comma, *ev):
    if not comma or self.first:
      self._emit(*ev)

  def feed_comma_imu(self, t, a, g):
    self._rec(True, "comma_imu", t, a, g)
    return super().feed_comma_imu(t, a, g)

  def feed_comma_rate(self, t, w, valid):
    self._rec(True, "comma_rate", t, w, valid)
    return super().feed_comma_rate(t, w, valid)

  def feed_car(self, t, v, standstill, gear_forward, steering_angle_deg, blinker):
    self._rec(True, "car", t, v, standstill, gear_forward, steering_angle_deg, blinker)
    return super().feed_car(t, v, standstill, gear_forward, steering_angle_deg, blinker)

  def feed_comma_lanes(self, t, y_left, p_left, y_right, p_right, heading_in_lane):
    self._rec(True, "comma_lanes", t, y_left, p_left, y_right, p_right, heading_in_lane)
    return super().feed_comma_lanes(t, y_left, p_left, y_right, p_right, heading_in_lane)

  def feed_comma_calibration(self, rpy_calib, calibrated):
    self._rec(True, "calib", rpy_calib, calibrated)
    return super().feed_comma_calibration(rpy_calib, calibrated)

  def feed_pod_imu(self, t, accel, gyro):
    self._emit("pod_imu", self.serial, t, accel, gyro)
    return super().feed_pod_imu(t, accel, gyro)

  def feed_pod_lanes(self, t, physical, lines, declared_role=None):
    self._emit("lanes", self.serial, t, physical, lines, declared_role)
    return super().feed_pod_lanes(t, physical, lines, declared_role)

  def feed_object(self, t, physical, expanding):
    return super().feed_object(t, physical, expanding)          # not replayed: the daemon does not subscribe podDetections (stats only)

  def disconnect(self, t=None):
    self._emit("disconnect", self.serial, t)
    return super().disconnect(t)

  def connect(self, t):
    self._emit("connect", self.serial, t)
    return super().connect(t)

  def set_applied_side(self, t, side):
    self._emit("applied", self.serial, t, side)
    return super().set_applied_side(t, side)

  def set_peer(self, side=None, tilt_change_deg=None):
    self._emit("peer", self.serial, side, tilt_change_deg)
    return super().set_peer(side, tilt_change_deg)

  def step(self, t):
    if self.first:
      self._emit("step", t)
    return super().step(t)


def record(scn, lanes=True, limit_s=None, cal_args=None):
  """run the simulator scenario against recording calibrators -> (log, serials in slot order).  cal_args: what these calibrators are told
  about the pods; the simulator's pod runs its lane model only once it is told a side, so a pod that is not as built in needs them."""
  from openpilot.starpilot.sidepod.tests import podcal_sim as ps
  log = []
  cals = {sp.serial: RecCal(sp.serial, log, i == 0, slot=i, **(cal_args or {})) for i, sp in enumerate(scn.pods)}
  ps.drive(scn, cals, lanes=lanes, limit_s=limit_s)
  return log, [sp.serial for sp in scn.pods]


def _q(t):
  return ns_of(t) / 1e9


def replay_direct(log, serials, factory_source="design", factory_crc=0):
  """the log fed straight to fresh calibrators (times quantised exactly as the daemon quantises them) -> [(t, {serial: Pod})] at every step"""
  cals = {s: PodCalibrator(s, slot=i, factory_source=factory_source, factory_crc=factory_crc) for i, s in enumerate(serials)}
  steps = []
  first = cals[serials[0]]
  for ev in log:
    k = ev[0]
    if k == "comma_imu":
      for c in cals.values():
        c.feed_comma_imu(_q(ev[1]), ev[2], ev[3])
    elif k == "comma_rate":
      for c in cals.values():
        c.feed_comma_rate(_q(ev[1]), ev[2], ev[3])
    elif k == "car":
      for c in cals.values():
        c.feed_car(_q(ev[1]), *ev[2:-1])
    elif k == "comma_lanes":
      for c in cals.values():
        c.feed_comma_lanes(_q(ev[1]), *ev[2:-1])
    elif k == "calib":
      for c in cals.values():
        c.feed_comma_calibration(ev[1], ev[2])
    elif k == "pod_imu":
      cals[ev[1]].feed_pod_imu(_q(ev[2]), ev[3], ev[4])
    elif k == "lanes":
      cals[ev[1]].feed_pod_lanes(_q(ev[2]), ev[3], ev[4], ev[5])
    elif k == "disconnect":
      cals[ev[1]].disconnect(_q(ev[2]))
    elif k == "connect":
      cals[ev[1]].connect(_q(ev[2]))
    elif k == "applied":
      cals[ev[1]].set_applied_side(_q(ev[2]), ev[3])
    elif k == "peer":
      cals[ev[1]].set_peer(ev[2], ev[3])
    elif k == "redo":
      for s, c in cals.items():
        if ev[2] in ("all", s):
          c.redo(ev[3])
    elif k == "step":
      steps.append((_q(ev[1]), {s: c.step(_q(ev[1])) for s, c in cals.items()}))
  del first
  return steps


def replay_daemon(log, serials, daemon=None, real=False, on_step=None, factory=None, link_fields=None):
  """the same log as messages into the daemon -> [(t, {serial: Pod})] at every step.  Comma IMU as an accelerometer and a gyroscope message,
  carState with its gear, modelV2 from the lane offsets, link state with the connected flags and the applied sides.
  link_fields: {serial: dict(applied=1 | 2, cameras=[...])}, what such a pod also says: the link state then comes at 2 Hz as podlinkd sends it,
  and the pod's lane messages carry its side."""
  d = daemon or new_daemon(t0=0)
  state = {s: dict(serial=s, slot=i, connected=True, up=0, applied=None) for i, s in enumerate(serials)}
  for s_, f in (factory or {}).items():                 # serial -> (factoryState, factoryRecord, factoryCrc) as podlinkd publishes it
    state[s_]["factory"] = f
  for s_, f in (link_fields or {}).items():
    state[s_].update(f)
  steps = []
  next_link = [0]

  def link(n):
    d.ingest(d.on_link_state, link_msg([dict(v) for v in state.values()], real), n)

  link(0)
  for ev in log:
    k, now = ev[0], ns_of(ev[-1])
    if link_fields and now >= next_link[0]:
      link(now)
      next_link[0] = now + 500 * MS
    if k == "comma_imu":
      n = ns_of(ev[1])
      d.ingest(d.on_accelerometer, accel_msg(n, ev[2], real), now)
      d.ingest(d.on_gyroscope, gyro_msg(n, ev[3], real), now)
    elif k == "comma_rate":
      n = ns_of(ev[1])
      d.ingest(d.on_device_motion, motion_msg(n, ev[2], ev[3], real), now)
    elif k == "car":
      n = ns_of(ev[1])
      d.ingest(d.on_car_state, car_msg(n, ev[2], ev[3], ev[4], ev[5], ev[6], real), now)
    elif k == "comma_lanes":
      n = ns_of(ev[1])
      d.ingest(d.on_model, model_msg(max(n, now), ev[2], ev[3], ev[4], ev[5], ev[6], real, eof_ns=n), now)
    elif k == "calib":
      d.ingest(d.on_extrinsics, extrinsics_msg(ev[1], "calibrated" if ev[2] else "uncalibrated", real), now)
    elif k == "pod_imu":
      n = ns_of(ev[2])
      d.ingest(d.on_imu, imu_msg(serials.index(ev[1]), [n], [ev[3]], [ev[4]], real), now)
    elif k == "lanes":
      n = ns_of(ev[2])
      lines = [("lane" if ln.kind == 0 else "roadEdge", ln.score, ln.pts[:, 0].tolist(), ln.pts[:, 1].tolist()) for ln in ev[4]]
      dr, cam = ev[5], ev[3]
      side = "unassigned" if dr is None else ("left" if dr == cam else "right")
      if ev[1] in (link_fields or {}) and dr is not None:       # a real pod states its own side, whichever slot its camera sits in
        side = {1: "left", 2: "right"}[state[ev[1]]["applied"]]
      d.ingest(d.on_lanes, lanes_msg(serials.index(ev[1]), cam, n, lines, side, real), now)
    elif k in ("disconnect", "connect"):
      n = ns_of(ev[2])
      s = state[ev[1]]
      s["connected"] = k == "connect"
      s["up"] += k == "connect"
      link(now)
    elif k == "applied":
      state[ev[1]]["applied"] = {None: 0, "left": 1, "right": 2}[ev[3]]
      link(now)
    elif k == "redo":                                    # the UI's way: the key, read by the 1 Hz poll
      d.params.values["SidePodCalibrationReset"] = f"{ev[3]}:{ev[2]}"
      d.poll_slow(ns_of(ev[1]))
    elif k == "step":
      n = ns_of(ev[1])
      steps.append((n / 1e9, {p.serial: p for p in d.step_pods(n).pods}))
      if on_step:
        on_step(n, d)
  return steps, d
