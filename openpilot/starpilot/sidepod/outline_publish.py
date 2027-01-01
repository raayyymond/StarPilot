"""THE SEAM inside podcalibd: fill `outlineState`, `outlineProgress` and `outlineId` of `podCalibration` from what the learner process
wrote (`podcal/outline_status.py`).  podcalibd owns one `OutlinePublisher` and calls `poll` once per second and `apply` per pod per step.

WHAT AN ID MEANS: this line was learned from pictures for this pod, seat and camera; it passes the checks for the angles and errors in the
same message; the learner is alive in this boot, and a picture has loaded since it started and within the last 10 minutes of asking.
USE IT ONLY to cut lane / road-edge points through `LineCut`, after validating with the consumer's own camera model and comparing the id.
IT DOES NOT MEAN that our whole body is inside the line, NOR that a detection outside the line is not our own car.

Rules (each has its own test):
  * switch off: no file is opened and `apply` returns its input untouched;
  * `poll` reads at most once per second, bounded, writes nothing; an error empties what was read and backs off 1 s .. 60 s with a counter;
  * a status entry applies only to the pod id AND the seat in force now, and to the camera role after the camera order has settled;
  * nothing is believed, `learned` least of all, without a young heartbeat of this boot;
  * a note of the learner (no pictures arrive, why it gave up) is counted and logged when it appears, and is the reason when there is no id;
  * no id for a learned line noted `sourceSilent` or `unconfirmed` (no picture yet since the learner started); the stored line stays;
  * every camera has a reason when there is no id (`why`, counted by podcalibd when it changes);
  * a check that has not answered for `CHECK_TIMEOUT_NS` gives id 0;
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
CHECK_TIMEOUT_NS = 5_000_000_000
SAME_POSITION = 0.05                   # m: the lens moved more than this: an old answer is not used
SMALL_MOVE = 0.0044                    # rotation element change (about 0.25 deg) under which the old answer stands while a new one is worked out
SAME_ROTATION = 3                      # decimals: a change below this (about 0.05 deg) is no change


def _no_floors(lenses):
  """HOOK(pod-app): -> the least (roll, pitch, yaw) error your calibrator can state for this pod's lens file, degrees, plain floats, for
  `record.ceiling_margin_ok`; None: not stated, nothing is checked.  `lenses`: {wire camera: file camera model}"""
  return None


def _lower_priority():
  try:
    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)
  except OSError:
    pass


class OutlinePublisher:
  def __init__(self, params, root, count, executor=None, boot_id=None, log=None, floors_of=_no_floors):
    """`root`: the pod root; `count(key)`: the daemon's counter.  A learner library that cannot be imported disables this object only."""
    self.params, self.count, self.log, self.floors_of = params, count, log, floors_of
    self.ceiled = set()                 # (serial, factory crc, basis, lenses) already checked against the ceilings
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
    self.notes = {}                     # (serial, role) -> the learner's note now
    self._clear()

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

  def _say(self, out, why):
    for c in out.cameras:
      self.why[(out.serial, outline_status.role_of(c.vehicleFromCamera))] = why
    return out

  def _ceiling_check(self, serial, factory_crc, basis, lenses):
    """once per pod and lens file: is there room between the angle ceilings and what the calibration can state?"""
    key = (serial, factory_crc, basis, tuple((cam, m.lens.fx, m.lens.fy, m.lens.cx, m.lens.cy, tuple(m.lens.k)) for cam, m in sorted(lenses.items())))
    if key in self.ceiled:
      return
    self.ceiled.add(key)
    try:
      floors = self.floors_of(lenses)
      if floors is None:
        return
      ok, ratio = self.record.ceiling_margin_ok(self.record.CEILINGS, floors)
      if not ok:
        self.count("outlineLensUncertain")
        if self.log is not None:
          self.log(f"podcalibd: lens file too uncertain for the outline ceilings, ratio {ratio:.2f}")
    except Exception:
      self.count("outlineCeiling")

  def apply(self, now_ns, out, seat, lenses, settled, disturbed, factory_crc, basis, car):
    """-> `out` with the outline fields filled.  `seat`: the seat of this pod IN FORCE now (None: none); `lenses`: {wire camera: file
    camera model}; `settled`: the camera order is settled."""
    if not self.on:
      return out
    if lenses:
      self._ceiling_check(out.serial, factory_crc, basis, lenses)
    if seat is None:
      return self._say(out, "noSeat")
    if not settled:
      return self._say(out, "unsettled")
    if car is None:
      return self._say(out, "noCar")
    pod = self.status.get(out.serial)
    if pod is None:
      return self._say(out, "noStatus")
    if pod["seat"] != seat.seat or (seat.factory_crc, seat.basis, seat.car) != (factory_crc, basis, car) or seat.side != out.side:
      return self._say(out, "otherSeat")
    cameras, changed = [], False
    for c in out.cameras:
      role = outline_status.role_of(c.vehicleFromCamera)
      got = pod["cams"].get(role)
      why, note = "noStatus", ""
      if got is not None:
        state, progress = outline_status.visible(*got[:2], self.boot, self.t_ns, self.boot_id, now_ns)
        note = got[2] if len(got) > 2 and state != "off" else ""
        why = "stale" if state == "off" else "notLearned"
        if state != "off":
          oid = 0
          if state == "learned" and note in outline_status.WITHHOLD:
            why = note
          elif state == "learned":
            oid, why = self._check(now_ns, (out.serial, role), out, c, role, seat, lenses, disturbed)
          c, changed = dataclasses.replace(c, outlineState=pm.OutlineState[state], outlineProgress=progress, outlineId=oid), True
      self._note(out.serial, role, note)
      self.why[(out.serial, role)] = note if note and why else why
      cameras.append(c)
    return dataclasses.replace(out, cameras=cameras) if changed else out

  def _note(self, serial, role, note):
    if self.notes.get((serial, role), "") == note:
      return
    self.notes[(serial, role)] = note
    if note:
      self.count("outlineNote:" + note)
      if self.log is not None:
        self.log(f"podcalibd: outline learner, {role} camera: {note}")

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
    if where in self.pending and now_ns - self.asked_ns[where] > CHECK_TIMEOUT_NS:
      return 0, "checking"
    done = self.done.get(where)
    if done is not None and done[0] == hard and max(abs(a - b) for a, b in zip(done[2], position, strict=True)) <= SAME_POSITION:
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
