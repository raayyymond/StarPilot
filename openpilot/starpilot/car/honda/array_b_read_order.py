"""Which Array B field the logger reads next. Changes what is read when; sends nothing new.

The radar answers about 48 reads a second on the Accord, for 40 slots of five fields each, and radard only fuses a slot
whose range and speed were read within 200 ms. The logger's own order spent two reads in three on its chosen lead and
left the rest of the list 5-8 s old (routes 00000071/72, 2026-11-23), so a new lead sat unread and the choice stayed
on cars that had left the lane.

Here every (slot, field) has a period set by what the slot is to long control, and the most overdue one is read:

  lead   the slots that answer to what radard may take as its lead. Range and speed every 60 ms, which is how often the
         radar renews a track (a faster read returns the same words), and ahead of everything else when due, but never
         twice running: with two leads or a slow radar the rest of the list still gets every other read.
  near   an object ahead in or beside the lane, up to the lead: what becomes the lead next.
  far    any other object.
  empty  a free slot, read to see it fill.
  freed  a slot the radar emptied that the logger still lists: its flags are read so the logger drops it.

What radard may take as its lead: the CAN track that answers to the vision lead, the nearest in-path CAN track short
of it, and the vision lead itself while no CAN track answers to it. A slot is matched to a CAN track as tightly as
radard pairs them, to vision loosely. With neither, the logger's own first choice is the lead.

Where radard's lead is vision and Array B alone (radar_array_b.py, the Accord) the logger is given no CAN tracks: the
lead slots are the one radard has as its lead (radarState's radarTrackId, TRACK_ID + slot), the one that answers to
the vision lead, and the nearest measured or coasting slots in the path. Radard's own comes first: vision at range
wavers, and a lead whose slot stops answering to it fell to the near period, went stale in the snapshot and was lost
(four drives of 2026-12-05 replayed on their logged reads: 133 s moving without a radar lead). The next slot in the
path beyond the leads is read at the `ahead` period, so what becomes the lead next is already a track in radard, and
with no vision lead the path is read out to the radar's range instead of 120 m. Undriven.

Array B ranges read about 1.5 m longer than the CAN track of the same car (1.3-1.7 m on 71/72). On the Accord's radar
some object classes give their range from a point 5.8 m further on (array_b_object_class.py); a slot is matched by the
range its class stands for, so such a lead is read as often as any. What looked like a second track on the same car
4-9 m further on (71/72) was this: one track, changing class. Against vision the nearer slot still costs less.

Searching: at a stop the radar starts a new slot at the lead's real rear bumper while the slot it held sits metres
further on, and with the leads taking most reads a free slot was read every 3 s: the new one was first read 3.2-3.5 s
after birth (routes 00000097/98, 2026-12-06). Below walking pace, with a confident vision lead under 20 m that no
freshly read slot answers to, free and freed slots have their range read every second, the leads at the `ahead`
period and no `ahead` slot is kept. A lead's range still comes before everything once due, so it is read every
120-170 ms, inside the logger's 200 ms ceiling for a measured track. Undriven.

A slot's flags are read five times less often than its range. When a range steps further than its speed allows, the
slot holds another object or the object changed class, and its flags are asked for at once: until they are read the
range is on the wrong reference and neither this order nor radard takes the slot for the lead.

The logger file stays as it came from bob-unify-car: the order is wrapped on the instance and handed back for good on
any failure.

Undriven. Replayed against 71/72 (the real logger over the slots as recorded, the CAN lead given a slot where none held
it), a track radard would fuse sat on its lead 81% / 86% of the time, against 78% / 61% for the logger's own order, and
78% / 85% at 38 reads a second. The replay compares orders; it does not predict the car: its slots are only what the
logger's own order happened to read, and it puts the logger's own order at 82% / 65% lead coverage where the car
measured 58% / 58%. About 11% / 3% is lost to the radar's own flags whatever is read.
"""
from __future__ import annotations

from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.car.honda.array_b_object_class import gate_flags, range_ahead_m

KIN, LAT, AGE, FLAGS, QUAL = range(5)
STAMP = ("kin_updated_ns", "lat_updated_ns", "age_updated_ns", "flags_updated_ns", "qual_updated_ns")
MS = 1_000_000
#        range/speed  lateral  age    flags  quality      ms between reads, 0 = not read
LEAD = (60 * MS, 250 * MS, 500 * MS, 300 * MS, 2000 * MS)
AHEAD = (120 * MS, 500 * MS, 1000 * MS, 600 * MS, 4000 * MS)
NEAR = (300 * MS, 800 * MS, 2000 * MS, 1500 * MS, 4000 * MS)
FAR = (3000 * MS, 6000 * MS, 6000 * MS, 4000 * MS, 0)
EMPTY = (3000 * MS, 0, 0, 0, 0)
SEARCH_EMPTY = (1000 * MS, 0, 0, 0, 0)
FREED = (3000 * MS, 0, 0, 3000 * MS, 0)
SEARCH_FREED = (1000 * MS, 0, 0, 3000 * MS, 0)
UNANSWERED_NS = 200 * MS      # a field asked for this long ago and still unread is asked for again

VISION_MIN_PROB = 0.5
VISION_MAX_AGE_NS = 300 * MS
CAN_MAX_AGE_NS = 500 * MS
CAMERA_AHEAD_M = 1.5          # vision x minus a CAN track's range on the same car
ARRAY_B_AHEAD_M = 1.5         # Array B X minus the CAN track's range on the same car
SECOND_TRACK_M = 9.0
MAX_KIN_AGE_S = 3.0           # an older read says too little about where the car is now
UNREAD_DY_M = 1.0             # cost of a slot whose lateral position was never read
HELD_BONUS = 2.0              # a slot already matched keeps the match against an equal one
UNFIT_COST = 4.0              # a track radard would refuse (not measured, or flagged) loses to one it would take
LANE_HALF_M = 2.5
BESIDE_HALF_M = 4.5
NO_LEAD_REACH_M = 120.0
RADAR_REACH_M = 200.0         # no vision lead and no CAN tracks: the whole of what the radar lists
TRACK_ID = 100                # radard's radarTrackId for slot 0 where its lead tracks are the slots (radar_array_b.py)
CHOSEN_MAX_AGE_NS = 300 * MS
LEAD_COUNT = 2
GHOST = 0x0020
#               range gate (m, share of range)   speed   lateral
TIGHT = (4.0, 0.10, 3.0, 1.5)       # against a CAN track
LOOSE = (5.0, 0.20, 5.0, 2.0)       # against vision
IN_PATH_DY_M = 1.5
RANGE_STEP_M = 3.0            # a range this far from where its speed put it: another object, or another class
RANGE_STEP_MAX_S = 1.0        # between two reads no further apart than this
SEARCH_MAX_V_EGO = 4.0        # searching: below this speed,
SEARCH_REACH_M = 20.0         # a vision lead nearer than this,
SEARCH_FOUND_M = 2.0          # and no slot read within SEARCH_FRESH_NS this close to where vision puts it
SEARCH_FRESH_NS = 300 * MS


def can_track(tracks, lead: tuple[float, float, float]) -> tuple[float, float, float] | None:
  """The CAN track that answers to the vision lead (d, y, v_rel), as (d, y, v_rel)."""
  d, y, v = lead
  best = None
  for o in tracks:
    dd, dy, dv = abs(o["dRel"] - (d - CAMERA_AHEAD_M)), abs(o["yRel"] - y), abs(o["vRel"] - v)
    if dd > max(4.0, 0.15 * d) or dy > IN_PATH_DY_M or dv > 4.0:
      continue
    cost = dd + 2.0 * dy + dv
    if best is None or cost < best[0]:
      best = (cost, (o["dRel"], o["yRel"], o["vRel"]))
  return None if best is None else best[1]


def references(tracks, lead: tuple[float, float, float] | None) -> list[tuple[float, float, float, bool]]:
  """What radard may take as its lead, nearest first, as (d, y, v_rel, from a CAN track)."""
  can = can_track(tracks, lead) if lead is not None else None
  reach = NO_LEAD_REACH_M if lead is None else (can[0] - 1.0 if can is not None else lead[0] - CAMERA_AHEAD_M)
  nearer = sorted((o["dRel"], o["yRel"], o["vRel"], True) for o in tracks if 0.0 < o["dRel"] < reach and abs(o["yRel"]) < IN_PATH_DY_M)
  if lead is None:
    return nearer[:1]
  return nearer[:LEAD_COUNT - 1] + [(*can, True) if can is not None else (*lead, False)]


def stepped(seen: tuple[int, int, int], rec) -> bool:
  """This read's range is not where the last read's range and the two speeds put it."""
  then_ns, x_then, v_then = seen
  elapsed = (rec["kin_updated_ns"] - then_ns) / 1e9
  if then_ns <= 0 or x_then <= 0 or rec["X_raw"] <= 0 or not 0.0 < elapsed <= RANGE_STEP_MAX_S:
    return False
  expected = x_then / 128.0 + 0.5 * (v_then + rec["Vx_raw"]) / 256.0 * elapsed
  return abs(rec["X_raw"] / 128.0 - expected) > RANGE_STEP_M


def answered(slots, lead: tuple[float, float, float], now_ns: int, how=None) -> bool:
  """A freshly read slot stands where vision puts its lead (d, y, v_rel)."""
  d, y, _ = lead
  for _, rec in slots:
    if rec["X_raw"] <= 0 or not 0 <= now_ns - rec["kin_updated_ns"] <= SEARCH_FRESH_NS:
      continue
    flags = rec["flags"] if rec["flags_updated_ns"] > 0 else None
    x = rec["X_raw"] / 128.0 - range_ahead_m(how, flags)
    if abs(x - (d - CAMERA_AHEAD_M + ARRAY_B_AHEAD_M)) <= SEARCH_FOUND_M and (rec["lat_updated_ns"] <= 0 or abs(rec["Y_raw"] / 128.0 - y) <= LOOSE[3]):
      return True
  return False


def match(slots, ref: tuple[float, float, float, bool], now_ns: int, held=(), taken=(), how=None) -> int | None:
  """The slot that answers to one reference. `how` is the firmware's reading of the class bits, if it has one."""
  d, y, v_rel, tight = ref
  gate_m, gate_share, max_dv, max_dy = TIGHT if tight else LOOSE
  best = None
  for slot, rec in slots:
    if rec["kin_updated_ns"] <= 0 or rec["X_raw"] <= 0 or slot in taken:
      continue
    flags = rec["flags"] if rec["flags_updated_ns"] > 0 else None
    age = (now_ns - rec["kin_updated_ns"]) / 1e9
    if age > MAX_KIN_AGE_S or (flags is not None and flags & GHOST):
      continue
    v = rec["Vx_raw"] / 256.0
    x = rec["X_raw"] / 128.0 + v * age - range_ahead_m(how, flags)
    lat = rec["lat_updated_ns"] > 0
    dy = abs(rec["Y_raw"] / 128.0 - y) if lat else UNREAD_DY_M
    gate = max(gate_m, gate_share * d) + 0.5 * age
    if tight:
      ahead = x - d - ARRAY_B_AHEAD_M
      near, far = -gate, gate
    else:
      ahead = x - (d - CAMERA_AHEAD_M)
      near, far = -gate, max(SECOND_TRACK_M + 0.5 * age, gate)
    if not near <= ahead <= far or abs(v - v_rel) > max_dv or (lat and dy > max_dy):
      continue
    fit = flags is None or (gate_flags(how, flags) & 0xF020) == 0xE000
    cost = abs(ahead) + 2.0 * dy + abs(v - v_rel) - (HELD_BONUS if slot in held else 0.0) + (0.0 if fit else UNFIT_COST)
    if best is None or cost < best[0]:
      best = (cost, slot)
  return None if best is None else best[1]


def in_path(slots, reach: float, now_ns: int, taken=(), how=None) -> list[int]:
  """The slots nearest ahead in the path, short of `reach`: what radard takes for its lead where it reads no CAN track."""
  found = []
  for slot, rec in slots:
    if slot in taken or rec["kin_updated_ns"] <= 0 or rec["X_raw"] <= 0 or rec["lat_updated_ns"] <= 0 or rec["flags_updated_ns"] <= 0:
      continue
    age = (now_ns - rec["kin_updated_ns"]) / 1e9
    if age > MAX_KIN_AGE_S or gate_flags(how, rec["flags"]) & 0xB020 != 0xA000:    # measured or coasting, no ghost
      continue
    x = rec["X_raw"] / 128.0 + rec["Vx_raw"] / 256.0 * age - range_ahead_m(how, rec["flags"])
    if 0.0 < x < reach and abs(rec["Y_raw"] / 128.0) < IN_PATH_DY_M:
      found.append((x, slot))
  return [slot for _, slot in sorted(found)]


class ReadOrder:
  """Wraps one logger's read order and priority choice. Every method the logger calls runs under its lock."""

  def __init__(self, logger, layout, how=None, can_tracks=True):
    self.can_tracks = can_tracks  # False: the logger is given none, and the slots say what is nearest in the path
    self.logger = logger
    self.layout = layout          # the module that carries KIN_OFFSET / LAT_OFFSET / NUM_SLOTS
    self.how = how                # array_b_object_class.Reading for this firmware, or None
    self.kin = [(0, 0, 0)] * layout.NUM_SLOTS                   # each slot's last range read: when, X, Vx
    self.reads = (layout.KIN_OFFSET, 6), (layout.LAT_OFFSET, 6), (2, 6), (106, 2), (127, 2)
    self.asked = [[0] * 5 for _ in range(layout.NUM_SLOTS)]     # when each field was last asked for
    self.vision: tuple[float, float, float, float] | None = None   # d, y, v, prob as vision gave them
    self.vision_ns = 0
    self.now_ns = 0
    self.leads: list[int] = []    # the slots that answer to radard's lead, nearest first
    self.chosen: tuple[int, ...] = ()   # the slots radard has as leadOne, leadTwo
    self.chosen_ns = 0
    self.ahead: int | None = None       # the next slot in the path beyond the leads
    self.unanswered = 0           # references no slot answers to
    self.lead_first = False       # the last read was a lead's range and speed
    self.searching = False        # stopping behind a vision lead no fresh slot answers to: free slots read every second
    self.radard_leads_failed = False   # radarState could not be read: radard_slots stays empty
    self.failed = False
    self.own_priority = logger._select_priority_slots_locked
    self.own_task = logger._next_read_task_locked
    logger._select_priority_slots_locked = self.priority
    logger._next_read_task_locked = self.task

  def release(self) -> None:
    """Hand the order back to the logger for good. The read loop must never stop on this module."""
    if not self.failed:
      cloudlog.exception("array_b_read_order: handed back to the logger")
    self.failed = True
    self.leads, self.ahead = [], None
    self.logger._select_priority_slots_locked = self.own_priority
    self.logger._next_read_task_locked = self.own_task

  def observe(self, lead: tuple[float, float, float, float] | None, now_ns: int) -> None:
    self.now_ns = max(self.now_ns, int(now_ns))
    if lead is not None:
      self.vision, self.vision_ns = lead, int(now_ns)

  def observe_chosen(self, slots: tuple[int, ...] | None, now_ns: int) -> None:
    """The slots radard's leads stand on, as radarState gave them; None when no new radarState came."""
    if slots is not None:
      self.chosen, self.chosen_ns = tuple(slots), int(now_ns)

  def held_by_radard(self, cache) -> list[int]:
    if self.now_ns - self.chosen_ns > CHOSEN_MAX_AGE_NS:
      return []
    return [s for s in self.chosen if 0 <= s < self.layout.NUM_SLOTS and cache[s]["X_raw"] > 0
            and 0 < self.now_ns - cache[s]["kin_updated_ns"] <= MAX_KIN_AGE_S * 1e9]

  def wanted(self) -> tuple[float, float, float] | None:
    """The vision lead as (d, y, v_rel), while it is fresh and confident."""
    if self.vision is None or self.now_ns - self.vision_ns > VISION_MAX_AGE_NS or self.vision[3] < VISION_MIN_PROB:
      return None
    return self.vision[0], self.vision[1], self.vision[2] - float(self.logger.last_v_ego)

  def priority(self) -> list[int]:
    own = self.own_priority()
    if self.failed:
      return own
    try:
      return self.choose(own)
    except Exception:
      self.release()
      return own

  def choose(self, own: list[int]) -> list[int]:
    logger = self.logger
    lead = self.wanted()
    tracks = logger._op_tracks if self.now_ns - logger._op_tracks_ns <= CAN_MAX_AGE_NS else ()
    refs = references(tracks, lead)
    cache = logger.slot_cache
    slots = [(s, cache[s]) for s in range(self.layout.NUM_SLOTS)]
    leads: list[int] = []
    for ref in refs:
      slot = match(slots, ref, self.now_ns, self.leads, leads, self.how)
      if slot is not None:
        leads.append(slot)
    unanswered = len(refs) - len(leads)
    self.searching = (not self.can_tracks and lead is not None and lead[0] < SEARCH_REACH_M
                      and float(logger.last_v_ego) < SEARCH_MAX_V_EGO and not answered(slots, lead, self.now_ns, self.how))
    reach = NO_LEAD_REACH_M if not refs else refs[-1][0] + max(SECOND_TRACK_M, LOOSE[1] * refs[-1][0])
    self.ahead = None
    if not self.can_tracks:
      if not refs:
        reach = RADAR_REACH_M
      held = self.held_by_radard(cache)
      path = in_path(slots, RADAR_REACH_M, self.now_ns, (), self.how)
      wanted = list(dict.fromkeys(held[:1] + leads + held[1:] + [s for s in path if cache[s]["X_raw"] / 128.0 < reach]))
      leads = wanted[:LEAD_COUNT]
      self.ahead = next((s for s in wanted[LEAD_COUNT:] + path if s not in leads), None)
    if not leads and not refs:
      self.leads, self.unanswered = own[:1], 0
      return own
    self.leads, self.unanswered = leads, unanswered
    rest = [s for s in own if s not in leads and 0 < cache[s]["X_raw"] / 128.0 <= reach
            and (cache[s]["lat_updated_ns"] <= 0 or abs(cache[s]["Y_raw"] / 128.0) < LANE_HALF_M)]
    return (leads + rest)[:max(self.layout.LEAD_PRIORITY_COUNT, len(leads))]

  def task(self, now_ns: int):
    if not self.failed:
      try:
        return self.next(int(now_ns))
      except Exception:
        self.release()
    return self.own_task(now_ns)

  def periods(self, slot: int, rec, reach: float) -> tuple[int, int, int, int, int]:
    if slot in self.leads:
      return AHEAD if self.searching else LEAD
    if slot == self.ahead and not self.searching:
      return AHEAD
    if rec["X_raw"] == 0 and rec["Vx_raw"] == 0:
      if slot in self.logger.active_slots:
        return SEARCH_FREED if self.searching else FREED
      return SEARCH_EMPTY if self.searching else EMPTY
    half = BESIDE_HALF_M if self.logger._is_moving_target_locked(rec) else LANE_HALF_M
    if 0 < rec["X_raw"] / 128.0 <= reach and (rec["lat_updated_ns"] <= 0 or abs(rec["Y_raw"] / 128.0) < half):
      return NEAR
    return FAR

  def next(self, now_ns: int) -> tuple[int, int, int]:
    logger = self.logger
    self.now_ns = max(self.now_ns, now_ns)
    logger._read_seq += 1
    logger._init_queue.clear()        # the logger queues a new slot's unread fields; here they are simply due
    logger._init_queued.clear()
    self.choose(self.own_priority())
    lead = self.wanted()
    no_lead_reach = NO_LEAD_REACH_M if self.can_tracks else RADAR_REACH_M
    reach = no_lead_reach if lead is None else lead[0] + max(SECOND_TRACK_M, LOOSE[1] * lead[0])
    best = (-1.0, 0, KIN)
    for slot in range(self.layout.NUM_SLOTS):
      rec = logger.slot_cache[slot]
      periods = self.periods(slot, rec, reach)
      asked = self.asked[slot]
      if rec["kin_updated_ns"] != self.kin[slot][0]:
        if stepped(self.kin[slot], rec):
          asked[FLAGS] = 0                    # as if never asked: read next, after a lead's range and speed
        self.kin[slot] = (rec["kin_updated_ns"], rec["X_raw"], rec["Vx_raw"])
      lead_kin = slot in self.leads
      for field, period in enumerate(periods):
        if not period:
          continue
        if lead_kin and field == KIN and self.lead_first:
          continue                            # never twice running: the rest of the list gets every other read
        waited = now_ns - asked[field]
        if field != KIN and rec[STAMP[field]] == 0 and waited > UNANSWERED_NS:
          due = 1e6 - field                   # never read for the object now in the slot
        elif not asked[field]:
          due = 1e5
        else:
          due = waited / period
          if lead_kin and field == KIN and due >= 1.0:
            due += 1e9                        # the lead's range and speed come before everything
        if due > best[0]:
          best = (due, slot, field)
    _, slot, field = best
    self.lead_first = field == KIN and slot in self.leads
    self.asked[slot][field] = now_ns
    return (slot, *self.reads[field])

  def state(self) -> dict:
    age = -1 if not self.vision_ns else int((self.now_ns - self.vision_ns) // MS)
    return dict(vision=None if self.vision is None else [round(v, 2) for v in self.vision], vision_age_ms=age,
                lead_slots=list(self.leads), radard_slots=list(self.chosen), ahead_slot=self.ahead, unanswered=self.unanswered, order_failed=self.failed,
                searching=self.searching, radard_leads_failed=self.radard_leads_failed)
