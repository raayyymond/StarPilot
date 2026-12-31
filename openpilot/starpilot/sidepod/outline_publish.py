"""THE SEAM inside podcalibd: fill `outlineState`, `outlineProgress` and `outlineId` of `podCalibration` from what the learner process
wrote (`podcal/outline_status.py`).  podcalibd owns one `OutlinePublisher` and calls `poll` once per second and `apply` per pod per step.

Rules (each has its own test):
  * switch off: no file is opened and `apply` returns its input untouched;
  * `poll` reads at most once per second, bounded, writes nothing; an error empties what was read and backs off 1 s .. 60 s with a counter;
  * a status entry applies only to the pod id AND the seat in force now, and to the camera role after the camera order has settled;
  * anything but `learned` needs a young heartbeat;
  * `outlineId` only for `learned`, and only when `record.validate` accepts the stored outline with exactly the stated errors the same
    message publishes (a consumer builds its cut with those);
  * the slow geometry part runs on a worker thread at nice 19, never in the step; until it has answered the id is 0.
"""
from concurrent.futures import ThreadPoolExecutor
import dataclasses
import json
import math
import os
import threading

from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.podcal import outline_status

READ_EVERY_NS = 1_000_000_000
RETRY_MAX_NS = 60_000_000_000
REVALIDATE_NS = 1_000_000_000
SMALL_MOVE = 0.0044                    # rotation element change (about 0.25 deg) under which the old answer stands while a new one is worked out
SAME_ROTATION = 3                      # decimals: a change below this (about 0.05 deg) is no change


def _lower_priority():
  try:
    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)
  except OSError:
    pass


class OutlinePublisher:
  def __init__(self, params, root, count, executor=None, boot_id=None):
    """`root`: the pod root; `count(key)`: the daemon's counter.  A learner library that cannot be imported disables this object only."""
    self.params, self.count = params, count
    self.status_path = os.path.join(root, outline_status.STATUS_NAME)
    self.outline_path = os.path.join(root, outline_status.OUTLINE_NAME)
    self.boot_id = outline_status.boot_id() if boot_id is None else boot_id
    try:                                                 # at daemon start, never in the loop
      from openpilot.starpilot.sidepod.bodylearn import record
    except Exception:
      record = None
      count("outlineImport")
    self.record = record
    self.executor = executor
    self.on = False
    self.next_read_ns, self.wait_ns = 0, 0
    self.why = {}                       # (serial, role) -> why there is no id, "" when there is one
    self._clear()
    # HOOK(pod-app): the start-up check `record.ceiling_margin_ok(ceilings, floors)` and its log line go here; the floors are yours

  def _clear(self):
    self.status, self.boot, self.t_ns = {}, "", 0
    self.entries = {}                   # serial -> (entry, digest)
    self.outline_key = None             # (inode, size, time) of the outline file the entries came from: unchanged is not parsed again
    self.done = {}                      # (serial, role) -> (hard key, rotation, position, id, reason)
    self.pending = {}                   # (serial, role) -> (hard key, rotation, position, future)
    self.asked_ns = {}

  def poll(self, now_ns):
    """the switch and the two files.  Never raises."""
    try:
      self.on = self.record is not None and outline_status.switched_on(self.params.get(outline_status.KEY_SWITCH))
    except Exception:
      self.on = False
    if not self.on:
      self._clear()
      self.next_read_ns, self.wait_ns, self.why = 0, 0, {}
      return
    if now_ns < self.next_read_ns:
      return
    try:
      got = outline_status.read(self.status_path)
      key = self._outline_stat()
      if key is None or key != self.outline_key:
        entries, why = self.record.read(self.outline_path)
        if why not in ("", "missing"):
          raise ValueError(why)
        self.entries = {e["serial"]: (e, json.dumps(e, sort_keys=True)) for e in entries}
        self.outline_key = key
      self.status, self.boot, self.t_ns = ({}, "", 0) if got is None else got
      self.wait_ns = 0
    except Exception:
      self._clear()
      self.wait_ns = min(max(READ_EVERY_NS, 2 * self.wait_ns), RETRY_MAX_NS)
      self.count("outlineFile")
    self.next_read_ns = now_ns + max(READ_EVERY_NS, self.wait_ns)

  def _outline_stat(self):
    try:
      st = os.stat(self.outline_path)
    except FileNotFoundError:
      return None
    return st.st_ino, st.st_size, st.st_mtime_ns

  def apply(self, now_ns, out, seat, lenses, settled, disturbed, factory_crc, basis, car):
    """-> `out` with the outline fields filled.  `seat`: the seat of this pod IN FORCE now (None: none); `lenses`: {wire camera: file
    camera model}; `settled`: the camera order is settled."""
    if not self.on or seat is None or not settled or car is None:
      return out
    pod = self.status.get(out.serial)
    if pod is None or pod["seat"] != seat.seat or (seat.factory_crc, seat.basis, seat.car) != (factory_crc, basis, car) or seat.side != out.side:
      return out
    cameras, changed = [], False
    for c in out.cameras:
      role = outline_status.role_of(c.vehicleFromCamera)
      got = pod["cams"].get(role)
      if got is not None:
        state, progress = outline_status.visible(*got, self.boot, self.t_ns, self.boot_id, now_ns)
        if state != "off":
          oid = self._id(now_ns, out, c, role, seat, lenses, disturbed) if state == "learned" else 0
          c, changed = dataclasses.replace(c, outlineState=pm.OutlineState[state], outlineProgress=progress, outlineId=oid), True
      cameras.append(c)
    return dataclasses.replace(out, cameras=cameras) if changed else out

  def _id(self, now_ns, out, c, role, seat, lenses, disturbed):
    where = (out.serial, role)
    oid, why = self._check(now_ns, where, out, c, role, seat, lenses, disturbed)
    self.why[where] = why
    return oid

  def _check(self, now_ns, where, out, c, role, seat, lenses, disturbed):
    """-> (id, "") or (0, reason)"""
    if out.status != pm.Status.calibrated or out.sideConfirmed is not True:
      return 0, "notCalibrated"
    if out.serial not in self.entries:
      return 0, "noOutline"
    if not lenses or c.physical not in lenses:
      return 0, "noLens"
    entry, digest = self.entries[out.serial]
    model = outline_status.PublishedModel(lenses[c.physical], c.vehicleFromCamera, out.position)
    ctx = self.record.Context(out.serial, seat.factory_crc, seat.basis, out.side, out.sideConfirmed is True, out.status.name, seat.car, seat.redo,
                              seat.seat, model, tuple(float(math.degrees(x)) for x in c.rpyStd), bool(disturbed is not False), int(c.mountBand),
                              pm.Reason.sourcesDisagree in out.reasons, pm.Reason.heightSuspect in out.reasons)
    why = self.record.check_keys(entry, role, ctx)                 # every step: flags, ids, gates, turned
    if why:
      return 0, why
    lens = model.lens
    hard = (digest, out.side, model.width, model.height, lens.fx, lens.fy, lens.cx, lens.cy, tuple(lens.k))
    rotation = tuple(c.vehicleFromCamera)
    position = tuple(round(x, 2) for x in model.position)
    self._collect(where)
    done = self.done.get(where)
    if done is not None and done[0] == hard:
      moved = max(abs(a - b) for a, b in zip(done[1], rotation, strict=True))
      if done[2] == position and all(round(a, SAME_ROTATION) == round(b, SAME_ROTATION) for a, b in zip(done[1], rotation, strict=True)):
        return done[3], done[4]
    else:
      done, moved = None, math.inf
    self._ask(now_ns, where, hard, rotation, position, entry, role, ctx)
    self._collect(where)                                            # an executor that answers at once
    fresh = self.done.get(where)
    if fresh is not None and fresh[0] == hard and fresh[1] == rotation and fresh[2] == position:
      return fresh[3], fresh[4]
    return (done[3], done[4]) if done is not None and moved <= SMALL_MOVE else (0, "checking")

  def _ask(self, now_ns, where, hard, rotation, position, entry, role, ctx):
    if where in self.pending or now_ns - self.asked_ns.get(where, -REVALIDATE_NS) < REVALIDATE_NS:
      return
    if self.executor is None:
      self.executor = ThreadPoolExecutor(max_workers=1, initializer=_lower_priority, thread_name_prefix="outline")
    self.asked_ns[where] = now_ns
    self.pending[where] = (hard, rotation, position, self.executor.submit(self.record.validate, entry, role, ctx))

  def _collect(self, where):
    got = self.pending.get(where)
    if got is None or not got[3].done():
      return
    del self.pending[where]
    try:
      oid, why = got[3].result()
    except Exception:
      oid, why = 0, "checkError"
      self.count("outlineCheck")
    self.done[where] = (got[0], got[1], got[2], oid, why)

  def stop(self):
    if self.executor is not None:
      self.executor.shutdown(wait=False, cancel_futures=True)
