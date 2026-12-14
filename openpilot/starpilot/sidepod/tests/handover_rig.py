"""Helpers of the H4 tests (no tests in here): two pods whose lens is the scene's pinhole camera (no fisheye: what the test renders is what the
core gets), cars rendered through the TRUE mounting (test_track_scene), `podCalibration` messages for them and a session that drives a real
core through `podtrackd` with calibration events at chosen times."""
# ruff: noqa: C408
from dataclasses import replace

import numpy as np

from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.calibration import CameraModel, Lens, PodCalibration
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U
from openpilot.starpilot.sidepod.tests import test_track_scene as S
from openpilot.starpilot.sidepod.track import Detection

MS = U.MS
T0 = U.T0
SCENE = {"left": ("L0", "L1"), "right": ("R0", "R1")}


class PinholeModel(CameraModel):
  """the scene's pinhole camera as a `CameraModel`: identity input conversion, the scene's calibration as the file's."""
  scene = "L0"

  @property
  def virtual_f(self):
    return float(S.K_PINHOLE[0, 0])

  def virtual_K(self):
    return S.K_PINHOLE.copy()

  def calib(self, name):
    return replace(S.make_calib(self.scene), name=name)

  def convert_detection(self, cls, score, kx, ky, vis):
    return Detection(int(cls), float(score), np.c_[kx, ky, vis].astype(float))

  def convert_line(self, kind, score, xs, ys):
    return []


def rig_calibration(serial, side, provenance="measured"):
  sign = 1.0 if side == "left" else -1.0
  cams = {}
  for cam, nm in enumerate(SCENE[side]):
    _, t = S.true_extrinsics(nm)
    m = PinholeModel(cam, 1280, 720, Lens(537.0, 537.0, 640.0, 360.0, (0.0, 0.0, 0.0, 0.0)), 100.0, tuple(float(v) for v in t), sign * (45.0 if cam == 0 else 135.0), 30.0, 0.0)
    m.scene = nm
    cams[cam] = m
  return PodCalibration(serial, cams, provenance, "rig")


def cal_message(pods):
  """pods: list of dict(serial, status, side, confirmed, mount_events, position, cams {physical: (3 x 3 rotation, trusted range m)})."""
  m = messaging.new_message("podCalibration")
  pc = m.podCalibration
  pc.version = 2
  lst = pc.init("pods", len(pods))
  for o, p in zip(lst, pods, strict=True):
    o.serial, o.status, o.side, o.sideConfirmed, o.mountEvents = p["serial"], p["status"], p["side"], p["confirmed"], p["mount_events"]
    o.position = [float(v) for v in p["position"]]
    cl = o.init("cameras", len(p["cams"]))
    for c, (phys, (R, rng)) in zip(cl, sorted(p["cams"].items()), strict=True):
      c.role, c.physical, c.mountBand = (0 if R[0, 2] > 0 else 1), phys, 0
      c.vehicleFromCamera = [float(v) for v in np.asarray(R).ravel()]
      c.trustedRangeM = float(rng)
  return m


def true_pod(side, serial, status="calibrated", confirmed=True, mount_events=0, trusted=15.0, dw=None):
  """the pod record of the TRUE mounting of `side`; `dw`: {camera index: (kind, degrees)} turned by that much (the message's belief)."""
  cams = {}
  for cam, nm in enumerate(SCENE[side]):
    calib = S.make_calib(nm)
    for kind, deg in (dw or {}).get(cam, ()):
      calib = S.moved(calib, kind, deg)
    cams[cam] = (calib.T_cam_to_vehicle[:, :3].copy(), trusted)
  _, t = S.true_extrinsics(SCENE[side][0])
  return dict(serial=serial, status=status, side=side, confirmed=confirmed, mount_events=mount_events, position=tuple(float(v) for v in t), cams=cams)


def dets_fn(cars, true=None):
  """detections (message format) of camera c = (side, cam) at boot time mid, rendered from the TRUE mounting `true` (name -> CameraCalib, a dict
  the caller may change: the pod moving)."""
  true = true if true is not None else {n: S.make_calib(n) for n in S.CAM_NAMES}

  def f(c, mid):
    name = SCENE[c[0]][c[1]]
    t = (mid - T0) * 1e-9
    fr = next(fr for fr in S.render(cars, true, lambda j: t, t) if fr.cam == name)
    return [("car", float(d.score), d.kp[:, 0].tolist(), d.kp[:, 1].tolist(), d.kp[:, 2].tolist()) for d in fr.detections]
  return f


def make_daemon(core="python", per_frame=False, **kw):
  cals = {"LSER": rig_calibration("LSER", "left"), "RSER": rig_calibration("RSER", "right")}
  d = U.new_daemon(core_factory=lambda cfg, cal, w=None: podtrackd.make_core(cfg, cal, core), per_frame=per_frame, **kw)
  d.load_calibration = lambda name, serial: cals[serial]
  d.set_preferences(d.prefs)
  U.prime_bias(d)
  return d


class Session:
  """a real core behind the daemon, `podCalibration` at 4 Hz from `pods` (a list of pod records the test may edit), publication every 50 ms
  recorded as dicts (t, tracks {id: (x, y)}, zones); `events` = {time offset ns from T0: callable(session)}, fired once at the first pass at or after."""

  def __init__(self, d, cars, true=None, pods=None, send_cal=True):
    self.true = true if true is not None else {n: S.make_calib(n) for n in S.CAM_NAMES}      # the TRUE mounting the cars are rendered through (a test may change it)
    self.d, self.dets = d, dets_fn(cars, self.true)
    self.pods = pods if pods is not None else [true_pod("left", "LSER"), true_pod("right", "RSER")]
    self.send_cal, self.events, self.rec = send_cal, {}, []
    self.next_cal, self.next_pub, self.t = None, None, T0

  def tick(self, t):
    d = self.d
    if self.send_cal and (self.next_cal is None or t >= self.next_cal):
      d.on_pod_calibration(cal_message(self.pods), t)
      self.next_cal = t + 250 * MS
    for k in [k for k in self.events if T0 + k <= t]:
      self.events.pop(k)(self)
    if self.next_pub is None:
      self.next_pub = podtrackd.next_publish_ns(t - 1, d.publish_phase_ns)
    if t >= self.next_pub:
      m = d.build(t)
      p = m.podTracks
      self.rec.append(dict(t=t, tracks={int(x.id): (float(x.x), float(x.y)) for x in p.tracks}, left=U.zone(m, "left"), right=U.zone(m, "right"),
                           flags={int(x.id): int(x.flags) for x in p.tracks}, health=p.health, tracks_msg=p,
                           cover=(bool(p.left.rangeCoversZone), bool(p.right.rangeCoversZone))))
      self.next_pub = podtrackd.next_publish_ns(t, d.publish_phase_ns)

  def run(self, t_from, seconds, **kw):
    self.t = U.feed_stream(self.d, t_from, t_from + int(seconds * 1e9), step_ns=5 * MS, dets=lambda c, m: self.dets(c, m), on_tick=self.tick, **kw)      # self.dets may be replaced by an event
    return self.t

  def between(self, t0, t1):
    """the publications in [t0, t1) seconds after T0."""
    return [r for r in self.rec if T0 + int(t0 * 1e9) <= r["t"] < T0 + int(t1 * 1e9)]
