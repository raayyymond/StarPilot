"""Helpers of the shadow-estimator tests (HF2): the simulator's records as the daemon would see them (detection pixels of the footprint centres, ego
samples), real capnp `podDetections` messages, and a driver."""
import math
import time
from types import SimpleNamespace as NS

import numpy as np

from openpilot.starpilot.sidepod.podcal import height as H
from openpilot.starpilot.sidepod.podcal.lens import Lens
from openpilot.starpilot.sidepod.tests import podcal_height_sim as S

LENS = Lens()
QUEUE_HIGH = 1000


def pod_args(cfg, rpy=None):
  """offer_cal arguments for the simulator's pod: (calibrated, side, rpy, position, mount_events, physical, lens)"""
  g = cfg.pod
  return (True, "left" if g.side > 0 else "right", tuple(cfg.rpy) if rpy is None else rpy, (g.xy[0], g.side * g.xy[1], g.h0), 0, (0, 1), LENS)


def frames_from_rec(rec, cfg, fill=True, lens=LENS):
  """HRecords -> ([(t, cam, [(u, v), ...]), ...] sorted by time, ego (t, v, w) arrays).  The footprint-centre pixels of the rows; with `fill` an empty frame
  for every camera and 0.1 s tick without a detection (the real stream is one frame per camera and period, empty or not)"""
  A = [np.array(a) for a in cfg.pod.axes]
  cam_ray = np.empty_like(rec.ray)
  for r in (0, 1):
    m = rec.cam == r
    cam_ray[m] = rec.ray[m] @ A[r]
  uv = lens.pixels(cam_ray)
  tick = np.round(rec.t / S.DT).astype(np.int64)
  fr = {}
  for i in range(len(rec)):
    fr.setdefault((int(tick[i]), int(rec.cam[i])), []).append((float(uv[i, 0]), float(uv[i, 1])))
  if fill:
    for k in range(int(tick.min()), int(tick.max()) + 1):
      for c in (0, 1):
        fr.setdefault((k, c), [])
  frames = [(k * S.DT, c, v) for (k, c), v in sorted(fr.items())]
  _u, first = np.unique(tick, return_index=True)
  return frames, (rec.t[first], rec.speed[first], rec.yaw[first])


def feed(shadow, rec, cfg, serial="P0", fill=True, pump_every=200, args=None, until=None):
  """offer the whole scene in time order: the cal item, then ego and detection frames (ego 20 Hz first); pumps in the caller's thread every N items"""
  frames, (et, ev, ew) = frames_from_rec(rec, cfg, fill)
  shadow.offer_cal(serial, *(pod_args(cfg) if args is None else args))
  ei, n = 0, 0
  for t, cam, uv in frames:
    if until is not None and t > until:
      break
    while ei < len(et) and et[ei] <= t + 0.2:
      shadow.offer_ego(float(et[ei]), float(ev[ei]), float(ew[ei]))
      ei += 1
    shadow.offer_det(serial, cam, t, uv)
    n += 1
    if shadow.thread is not None:                    # a running worker thread: pace the offers so that the bounded queue never overflows (the drive is replayed far faster than real time)
      while len(shadow.q) > QUEUE_HIGH and not shadow.dead:
        time.sleep(0.002)
    if pump_every and n % pump_every == 0:
      shadow.pump()
  if pump_every:
    shadow.pump()
  return n


def scene(seed=3, seconds=1300.0, dens=0.55, truth=None, **kw):
  cfg = S.make_cfg(speed_std=0.003)
  rec = S.make_scene(np.random.default_rng(seed), cfg, truth or S.Truth(), seconds=seconds, n_obj=int(dens * seconds), car_kind="town_var", **kw)[0]
  return cfg, rec


# ---------------------------------------------------------------------------------------- messages
def det_msg(slot, cam, mid_ns, uv, real=False, sync="locked", converted=True, valid=True, cls="car", score=0.9, vis=0.9):
  """a podDetections message with one detection per (u, v): the footprint centre = keypoint 4"""
  if real:
    from openpilot.cereal import messaging
    m = messaging.new_message("podDetections")
    b = m.podDetections
    b.pod, b.cam, b.midExposureNs, b.timesConverted, b.midExposureValid, b.syncState = slot, cam, mid_ns, converted, valid, sync
    lst = b.init("detections", len(uv))
    for o, (u, v) in zip(lst, uv, strict=True):
      o.score, o.cls = score, cls
      o.kpX, o.kpY, o.kpVisibility = [u] * 5, [v] * 5, [vis] * 5
    return m
  dets = [NS(score=score, cls=cls, kpX=[u] * 5, kpY=[v] * 5, kpVisibility=[vis] * 5) for u, v in uv]
  return NS(podDetections=NS(pod=slot, cam=cam, midExposureNs=mid_ns, timesConverted=converted, midExposureValid=valid, syncState=sync, detections=dets))


def car_msg_yaw(t_ns, v=10.0, yaw=0.0, real=False):
  from openpilot.starpilot.sidepod.tests.podcalibd_util import car_msg
  m = car_msg(t_ns, v, v < 0.05, real=real)
  if real:
    m.carState.yawRate = yaw
  else:
    m.carState.yawRate = yaw
  return m
