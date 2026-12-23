"""Gate around the Accord radar reader (xcp_radar_logger.py): whether it runs, when it gives up, what it logs.

The radar's internal track list is RECORDED ONLY, as the log-only message accordRadarLog: a reference for vehicles in
front, for checking the camera pods' tracker. Nothing that drives the car reads it.

  - only with the setting HondaXcpRadarLog on (off by default), on the Accord with radar firmware 36802-TVA-A170
    (xcp_radar_log.py); otherwise build() returns None and card sends the radar nothing;
  - requests leave only while a panda reports ignition;
  - it stops for the rest of the drive when the radar never answers (30 s), stops answering (30 s), drops the session
    5 times, refuses the unlock or the connection (xcp_radar_logger.py), or the car reports a cruise fault;
  - the radar must have XCP enabled on its own side (a bench UDS write, kept in the firmware kit) or it never answers;
  - twice a second the logger's whole slot table is also recorded, unfiltered (rlog event xcp_array_b_slots);
  - what is read when is array_b_read_order.py's (the slots that answer to the model's lead first); what the flag word
    says about an object's class, and the range it therefore stands for, is array_b_object_class.py's.

The radar's own track list reads about 1.5 m longer than the camera's CAN object list for the same car.
"""
from __future__ import annotations

from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.car.honda import xcp_radar_log

MESSAGE = "accordRadarLog"
SLOT_TABLE_NS = 500_000_000             # unfiltered slot table cadence
MAX_SESSION_LOSSES = 5                  # sessions that reached READY and were dropped
CONNECT_DEADLINE_NS = 30_000_000_000    # this long with ignition and no READY session
CRUISE_FAULT_NS = 1_000_000_000         # a cruise fault reported this long ends the polling
IGNITION_MAX_AGE_NS = 2_000_000_000


def _age_ms(now_ns: int, stamp_ns: int) -> int:
  return -1 if stamp_ns <= 0 else int((now_ns - stamp_ns) // 1_000_000)


class SlotTable:
  """The logger's per-slot state as it stands, for the xcp_array_b_slots event. Reads only; sends nothing."""

  def __init__(self, logger):
    self.logger = logger
    self.drops: dict[int, list[int]] = {}   # slot -> [times dropped, flags at the last drop, X at the last drop]
    self.last_ns = 0
    inner = logger._reset_slot_locked

    def reset(slot: int) -> None:
      rec = logger.slot_cache[slot]
      seen = self.drops.setdefault(slot, [0, 0, 0])
      seen[0] += 1
      seen[1], seen[2] = int(rec["flags"]), int(rec["X_raw"])
      inner(slot)
    logger._reset_slot_locked = reset

  def rows(self, now_ns: int) -> dict:
    logger = self.logger
    with logger._lock:
      slots = []
      for slot, rec in sorted(logger.slot_cache.items()):
        drops = self.drops.get(slot, (0, 0, 0))
        slots.append([
          slot, int(slot in logger.active_slots),
          rec["X_raw"], rec["Vx_raw"], rec["Ax_raw"], rec["Y_raw"], rec["Vy_raw"],
          rec["age"], rec["subflags"], rec["flags"], rec["qual"],
          _age_ms(now_ns, rec["kin_updated_ns"]), _age_ms(now_ns, rec["lat_updated_ns"]),
          _age_ms(now_ns, rec["age_updated_ns"]), _age_ms(now_ns, rec["flags_updated_ns"]),
          drops[0], drops[1], drops[2],
        ])
      return dict(mono_ns=int(now_ns), v_ego=round(float(logger.last_v_ego), 3), reads=int(logger._read_seq),
                  init_queue=len(logger._init_queue), priority=list(logger._select_priority_slots_locked()),
                  op_matched=list(logger._op_matched_slots), slots=slots)

  def log(self, now_ns: int, more=dict) -> None:
    """`more` gives extra fields, asked for after the rows (reading the priority list settles the read order)."""
    if self.logger.state != "READY" or now_ns - self.last_ns < SLOT_TABLE_NS:
      return
    self.last_ns = int(now_ns)
    cloudlog.event("xcp_array_b_slots", **self.rows(now_ns), **more())


def slot_table(logger) -> SlotTable | None:
  """A table for a logger that keeps one (the raw window logger and a broken one do not)."""
  try:
    return SlotTable(logger) if hasattr(logger, "slot_cache") else None
  except Exception:
    cloudlog.exception("array_b_recorder: no slot table")
    return None


class ModelLead:
  """The model's first lead as (d, y, v, prob), y left positive like the radar's; None when no new frame came."""

  def __init__(self):
    import openpilot.cereal.messaging as messaging
    self.recv = messaging.recv_one_or_none
    self.sock = messaging.sub_sock("modelV2", conflate=True)

  def __call__(self) -> tuple[float, float, float, float] | None:
    msg = self.recv(self.sock)
    if msg is None:
      return None
    leads = msg.modelV2.leadsV3
    if len(leads) == 0:
      return (0.0, 0.0, 0.0, 0.0)
    lead = leads[0]
    return (float(lead.x[0]), -float(lead.y[0]), float(lead.v[0]), float(lead.prob))

  def close(self) -> None:
    self.sock = None


def read_order(logger, how=None, can_tracks=False):
  """The reading order for a logger that keeps a slot table, or None (the logger then reads in its own order)."""
  try:
    if not hasattr(logger, "slot_cache"):
      return None
    from openpilot.starpilot.car.honda import array_b_read_order, xcp_radar_logger
    return array_b_read_order.ReadOrder(logger, xcp_radar_logger, how, can_tracks)
  except Exception:
    cloudlog.exception("array_b_recorder: no read order")
    return None


def log_connect_reply(logger) -> None:
  """Log the radar's first CONNECT reply. Reads what already arrives; sends nothing."""
  if not hasattr(logger, "_process_dto_locked"):
    return
  inner = logger._process_dto_locked
  seen = []

  def process(data: bytes, now_ns: int) -> None:
    try:
      if not seen and data and data[0] == 0xFF and logger.in_flight is not None and logger.in_flight[0] == "CONNECT":
        seen.append(True)
        cloudlog.event("array_b_recorder_connect", reply=bytes(data).hex(), daq=bool(len(data) > 1 and data[1] & 0x04))
    except Exception:
      seen.append(True)
    inner(data, now_ns)
  logger._process_dto_locked = process


class Ignition:
  """Whether a panda reported ignition lately. Reads pandaStates only."""

  def __init__(self):
    import openpilot.cereal.messaging as messaging
    self.recv = messaging.recv_one_or_none
    self.sock = messaging.sub_sock("pandaStates", conflate=True)
    self.on_ns = 0

  def __call__(self, now_ns: int) -> bool:
    msg = self.recv(self.sock) if self.sock is not None else None
    if msg is not None:
      on = any(ps.ignitionLine or ps.ignitionCan for ps in msg.pandaStates if str(ps.pandaType) != "unknown")
      self.on_ns = int(now_ns) if on else 0
    return self.on_ns > 0 and now_ns - self.on_ns <= IGNITION_MAX_AGE_NS

  def close(self) -> None:
    self.sock = None


class Publisher:
  """The log-only message. Its own PubMaster, so that with the setting off card publishes exactly what it did."""

  def __init__(self):
    import openpilot.cereal.messaging as messaging
    self.messaging = messaging
    self.pm = messaging.PubMaster([MESSAGE])

  def __call__(self, now_ns: int, v_ego: float, targets: list[dict]) -> None:
    msg = self.messaging.new_message(MESSAGE, valid=True)
    record = msg.accordRadarLog
    record.vEgo = float(v_ego)
    for row, target in zip(record.init("tracks", len(targets)), targets, strict=True):
      fill_track(row, target, now_ns)
    self.pm.send(MESSAGE, msg)


def fill_track(row, target: dict, now_ns: int) -> None:
  row.slot = int(target["slot"])
  row.trackId = int(target["radar_track_id"])
  row.dRel = float(target["dRel_m"])
  row.yRel = float(target["yRel_m"])
  row.vRel = float(target["vRel_mps"])
  row.vLat = float(target["vyRel_mps"])
  row.aRel = float(target["ax_mps2"])
  row.stage = str(target["stage"])
  row.measured = bool(target["measured"])
  row.ghost = bool(target["ghost"])
  row.inPath = bool(target["in_path"])
  row.age = int(target["age"])
  row.flags = int(target.get("flags_wire", target["flags"]))
  row.quality = int(target["qual"])
  row.classConfidence = int(target["cls_conf"])
  row.rangeAheadM = float(target.get("range_ahead_m", 0.0))
  row.kinAgeMs = float(target["kin_age_ms"])
  lat_ns = int(target.get("lat_updated_ns", 0))
  row.latAgeMs = float(_age_ms(now_ns, lat_ns))


class ArrayBRecorder:
  """The logger's card-facing surface, plus the give-up rules. Never raises into card."""

  def __init__(self, logger, lead_source=None, how=None, ignition=None):
    self.logger = logger
    self.lead_source = lead_source   # () -> (d, y, v, prob) of the vision lead, or None when nothing new
    self.how = how                   # array_b_object_class.Reading for this firmware, or None
    self.ignition = ignition         # (now_ns) -> bool; None only in tests
    self.slot_table = slot_table(logger)
    self.order = read_order(logger, how)
    try:
      log_connect_reply(logger)
    except Exception:
      cloudlog.exception("array_b_recorder: no connect log")
    try:
      from openpilot.starpilot.car.honda import array_b_object_class
      array_b_object_class.dress(logger, how)
    except Exception:
      cloudlog.exception("array_b_recorder: targets left as read")
    if ignition is not None:
      logger.may_send = False
    self.ignition_on = ignition is None
    self.waiting_since_ns = 0        # with ignition and no READY session since
    self.fault_since_ns = 0
    self.was_ready = False
    self.ever_ready = False
    self.session_losses = 0
    self.stopped = False

  def _see_lead(self, now_ns: int) -> None:
    if self.order is None:
      return
    lead = None
    if self.lead_source is not None:
      try:
        lead = self.lead_source()
      except Exception:
        cloudlog.exception("array_b_recorder: vision lead failed")       # the order goes on from the path alone
        self.lead_source = None
    with self.logger._lock:
      self.order.observe(lead, now_ns)

  def _stop(self, reason: str) -> None:
    if self.stopped:
      return
    self.stopped = True
    self.logger.enabled = False
    self.logger.may_send = False
    self.logger.close()
    cloudlog.event("array_b_recorder_stopped", reason=reason, session_losses=self.session_losses,
                   ever_ready=self.ever_ready)

  def _watch(self, now_ns: int) -> None:
    ready = self.logger.state == "READY"
    if ready:
      self.ever_ready = True
      self.waiting_since_ns = 0
    else:
      if self.was_ready:
        self.session_losses += 1
      if not self.ignition_on:
        self.waiting_since_ns = 0
      elif not self.waiting_since_ns:
        self.waiting_since_ns = int(now_ns)
    self.was_ready = ready
    if getattr(self.logger, "stop_reason", None) is not None:
      self._stop(self.logger.stop_reason)
    elif self.session_losses >= MAX_SESSION_LOSSES:
      self._stop("lost_sessions")
    elif self.waiting_since_ns and now_ns - self.waiting_since_ns > CONNECT_DEADLINE_NS:
      self._stop("no_answer")

  def observe_can(self, can_list, now_ns: int, v_ego: float = 0.0, acc_faulted: bool = False) -> None:
    if self.stopped:
      return
    try:
      if self.ignition is not None:
        self.ignition_on = bool(self.ignition(now_ns))
        self.logger.may_send = self.ignition_on
      self.fault_since_ns = (self.fault_since_ns or int(now_ns)) if acc_faulted else 0
      if self.fault_since_ns and now_ns - self.fault_since_ns >= CRUISE_FAULT_NS:
        self._stop("cruise_fault")
        return
      self._see_lead(now_ns)
      self.logger.observe_can(can_list, now_ns, v_ego=v_ego)
      if self.slot_table is not None:
        try:
          self.slot_table.log(now_ns, self.order.state if self.order is not None else dict)
        except Exception:
          cloudlog.exception("array_b_recorder: slot table failed")
          self.slot_table = None
      self._watch(now_ns)
    except Exception:
      cloudlog.exception("array_b_recorder: failed")
      self._stop("error")

  def next_can_sends(self, now_ns: int):
    if self.stopped or not self.ignition_on:
      return []
    return self.logger.next_can_sends(now_ns)

  def close(self) -> None:
    self.logger.close()
    for source in (self.lead_source, self.ignition):
      if hasattr(source, "close"):
        source.close()


def build(CP, *, send_lock, pm, params) -> ArrayBRecorder | None:
  """The recorder for this car, or None. Never raises: card must start without it."""
  try:
    if not xcp_radar_log.enabled(params, CP):
      return None
    from openpilot.starpilot.car.honda import array_b_object_class, xcp_radar_logger
    publish = Publisher()
    ignition = Ignition()
    try:
      lead_source = ModelLead()
    except Exception:
      cloudlog.exception("array_b_recorder: no model lead")
      lead_source = None
    logger = xcp_radar_logger.XcpRadarLogger(CP, send_lock=send_lock, pm=pm, publish=publish)
    if not logger.enabled:
      logger.close()
      return None
    recorder = ArrayBRecorder(logger, lead_source, array_b_object_class.reading(xcp_radar_log.FIRMWARE), ignition)
    cloudlog.event("array_b_recorder", firmware=xcp_radar_log.FIRMWARE.decode(), polling=True)
    return recorder
  except Exception:
    cloudlog.exception("array_b_recorder: not started")
    return None
