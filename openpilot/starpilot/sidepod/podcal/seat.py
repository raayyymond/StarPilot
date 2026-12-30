"""The seat of each pod: a random number that stays while the pod stays where it is, kept in `<pod root>/podcalibd_seat.json`.  Anything a
later reader learns about a pod's own view of the car is keyed to it, so a new number voids that without anybody deleting anything.

This module only keeps the file; the daemon decides when a seat ends and when a new one begins.  Fail closed:
  * a seat is usable only when it is on disk as it is here;
  * a missing or damaged file is empty (new seats); a file that cannot be READ is neither: nothing is usable, nothing new is made, nothing is
    written, and it is read again later.  What ends a seat in the meantime is remembered and applied then;
  * no file error leaves this module.
Format: {"version": 1, "pods": [...], "crc"}, the entry used longest ago first, at most MAX_PODS.
"""
from dataclasses import astuple, dataclass, replace
import json
import os
import re
import secrets
import stat
import zlib

VERSION = 1
MAX_PODS = 8
MAX_BYTES = 8192
MAX_CAR = 128
_SERIAL = re.compile(r"[A-Za-z0-9_-]{1,64}")
_KEYS = ("serial", "seat", "side", "factoryCrc", "basis", "car", "redo")


@dataclass(frozen=True)
class Seat:
  serial: str
  seat: int                  # 0 = no seat (ended and not yet given again)
  side: str                  # "left" / "right" / "": only ever compared with the confirmed side
  factory_crc: int
  basis: int
  car: str
  redo: int                  # checksum of the last redo generation that applied to this pod; 0 = none


def redo_crc(generation):
  return zlib.crc32(str(generation).encode()) or 1


def new_number(before=0):
  while True:
    n = secrets.randbits(32)
    if n and n != before:
      return n


def _canon(obj):
  return json.dumps(obj, sort_keys=True, separators=(",", ":"))


def dumps(seats):
  body = {"version": VERSION, "pods": [dict(zip(_KEYS, astuple(s), strict=True)) for s in seats]}
  return _canon({**body, "crc": zlib.crc32(_canon(body).encode())}).encode()


def loads(raw):
  """-> [Seat] in file order, or None when the content is not a seat file (never half of one)"""
  try:
    if len(raw) > MAX_BYTES:
      return None
    doc = json.loads(raw.decode())
    if type(doc) is not dict or set(doc) != {"version", "pods", "crc"} or type(doc["version"]) is not int or doc["version"] != VERSION:
      return None
    if type(doc["pods"]) is not list or len(doc["pods"]) > MAX_PODS or doc["crc"] != zlib.crc32(_canon({k: doc[k] for k in ("version", "pods")}).encode()):
      return None
    out = []
    for d in doc["pods"]:
      if type(d) is not dict or set(d) != set(_KEYS):
        return None
      if type(d["serial"]) is not str or not _SERIAL.fullmatch(d["serial"]) or d["side"] not in ("left", "right", ""):
        return None
      numbers = [d[k] for k in ("seat", "factoryCrc", "basis", "redo")]
      if type(d["car"]) is not str or len(d["car"]) > MAX_CAR or not all(type(x) is int and 0 <= x < 2 ** 32 for x in numbers):
        return None
      out.append(Seat(*(d[k] for k in _KEYS)))
    return out if len({s.serial for s in out}) == len(out) else None
  except (ValueError, TypeError, KeyError, RecursionError):
    return None


class SeatFile:
  """path None: kept in memory only (writing always succeeds)"""

  def __init__(self, path=None):
    self.path = path
    self.seats = {}              # serial -> Seat, the one used longest ago first
    self.disk = []               # what the file holds, in its order
    self.loaded = False
    self.damaged = False         # the last read found content that is not a seat file
    self._waiting = []           # ends of seats that came while the file could not be read

  def load(self):
    """read the file once; -> True when its content is known (also: none, or damaged)"""
    if self.loaded:
      return True
    seats = []
    if self.path is not None:
      try:
        if not stat.S_ISREG(os.stat(self.path).st_mode):
          return False
        with open(self.path, "rb") as f:
          raw = f.read(MAX_BYTES + 1)
      except FileNotFoundError:
        raw = None
      except (OSError, ValueError):
        return False
      if raw is not None:
        seats = loads(raw)
        self.damaged = seats is None
        seats = seats or []
    self.seats = {s.serial: s for s in seats}
    self.disk, self.loaded = list(seats), True
    waiting, self._waiting = self._waiting, []
    for serial, redo in waiting:
      if serial is None:
        self.end_all(redo)
      else:
        self.end(serial, redo)
    return True

  def get(self, serial):
    return self.seats.get(serial) if self.loaded else None

  def usable(self, serial):
    """-> the Seat of `serial` when it is one and the file says the same, else None"""
    s = self.get(serial)
    return s if s is not None and s.seat and s in self.disk else None

  def end(self, serial, redo=None):
    """the seat of `serial` is over.  redo: the checksum of a redo generation, kept also for a pod that had no entry"""
    if not self.loaded:
      self._waiting.append((serial, redo))
      del self._waiting[:-4 * MAX_PODS]
      return
    old = self.seats.get(serial)
    if old is None:
      if redo is not None:
        self._add(Seat(serial, 0, "", 0, 0, "", redo))
    else:
      self.seats[serial] = replace(old, seat=0, redo=old.redo if redo is None else redo)

  def end_all(self, redo):
    """a redo of all pods: every entry of the file, also of pods that are not here"""
    if not self.loaded:
      self._waiting.append((None, redo))
      return
    for serial in list(self.seats):
      self.end(serial, redo)

  def put(self, seat):
    """a new seat; not while the file cannot be read"""
    if self.loaded:
      self.seats.pop(seat.serial, None)
      self._add(seat)

  def used(self, serial):
    """`serial` was used now: it is the last to be dropped"""
    if self.loaded and serial in self.seats:
      self.seats[serial] = self.seats.pop(serial)

  def _add(self, seat):
    self.seats[seat.serial] = seat
    while len(self.seats) > MAX_PODS:
      del self.seats[next(iter(self.seats))]

  def save(self):
    """write when something differs from the file; -> True when the file holds what is here.  Atomic: temporary file, fsync, rename"""
    if not self.load():
      return False
    seats = list(self.seats.values())
    if seats == self.disk:
      return True
    if self.path is not None:
      tmp = self.path + ".tmp"
      try:
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        try:
          data = dumps(seats)
          if os.write(fd, data) != len(data):
            return False
          os.fsync(fd)
        finally:
          os.close(fd)
        os.replace(tmp, self.path)
      except (OSError, ValueError):
        return False
    self.disk = seats
    return True
