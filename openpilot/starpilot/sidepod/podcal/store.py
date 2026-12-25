"""Persistent part of the calibration per pod serial (design 7.3): a versioned, CRC-checked JSON document that the daemon keeps in Params
(`SidePodCalibration`).  Corrupt, old, foreign-car or implausible data is never half-used: `loads` returns nothing and a reason, and the
pods start uncalibrated.  The side is NOT stored (it is decided and confirmed again at every link-up).  A record is void when the factory
record's CRC differs from the one it was learned with, or the assumptions about the pod do (`basis`); both are checked by the facade.
"""
from dataclasses import dataclass
import json
import math
import re
import zlib

import numpy as np

VERSION = 2                # 2: revision 4 (A1 mini-blocks, fresh-evidence counts); a version-1 record loads as "needs calibration"
MAX_PODS = 8
MAX_BYTES = 16384
_SERIAL = re.compile(r"[A-Za-z0-9_-]{1,64}")


@dataclass
class PodRecord:
  serial: str
  factory_crc: int
  g_ref_b: tuple             # unit gravity direction in B at the reference
  e_ref: tuple               # reference residual in W: comma gravity minus R g_ref (accelerometer offsets, error of R)
  r_wb: tuple                # 9 numbers, row-major: pod body -> comma device frame
  sigma: tuple               # roll, pitch, yaw (rad)
  n_a1: int
  n_a2: int
  basis: int = 0             # checksum of the assumptions about the pod (podcal/record.py); 0 = all built-in, then not written


def _canon(obj):
  return json.dumps(obj, sort_keys=True, separators=(",", ":"))


def dumps(records, car=""):
  """-> bytes.  At most 8 records are written (the first 8)."""
  pods = [dict(serial=r.serial, factoryCrc=int(r.factory_crc), gRefB=[float(x) for x in r.g_ref_b], eRef=[float(x) for x in r.e_ref], rWB=[float(x) for x in r.r_wb],
               sigma=[float(x) for x in r.sigma], nA1=int(r.n_a1), nA2=int(r.n_a2), **({"basis": int(r.basis)} if r.basis else {}))
          for r in list(records)[:MAX_PODS]]
  body = {"version": VERSION, "car": str(car), "pods": pods}
  return json.dumps({**body, "crc": zlib.crc32(_canon(body).encode())}).encode()


def _vec(v, n, lo, hi):
  if type(v) is not list or len(v) != n or not all(type(x) in (int, float) and not isinstance(x, bool) and math.isfinite(x) and lo <= x <= hi for x in v):
    raise ValueError("bad vector")
  return tuple(float(x) for x in v)


def _pod(d):
  if type(d) is not dict or set(d) - {"basis"} != {"serial", "factoryCrc", "gRefB", "eRef", "rWB", "sigma", "nA1", "nA2"}:
    raise ValueError("keys")
  basis = d.get("basis", 0)
  if type(basis) is not int or not 0 <= basis < 2 ** 32 or ("basis" in d and basis == 0):
    raise ValueError("basis")
  if type(d["serial"]) is not str or not _SERIAL.fullmatch(d["serial"]):
    raise ValueError("serial")
  if type(d["factoryCrc"]) is not int or not 0 <= d["factoryCrc"] < 2 ** 32:
    raise ValueError("crc")
  g = _vec(d["gRefB"], 3, -1.0, 1.0)
  r = np.array(_vec(d["rWB"], 9, -1.0001, 1.0001)).reshape(3, 3)
  if abs(np.linalg.norm(g) - 1.0) > 1e-3 or not np.allclose(r @ r.T, np.eye(3), atol=1e-3) or abs(np.linalg.det(r) - 1.0) > 1e-3:
    raise ValueError("not a rotation / unit vector")
  e = _vec(d["eRef"], 3, -2.0, 2.0)
  s = _vec(d["sigma"], 3, 0.0, 1.0)
  for k in ("nA1", "nA2"):
    if type(d[k]) is not int or not 0 <= d[k] <= 1000:
      raise ValueError(k)
  return PodRecord(d["serial"], d["factoryCrc"], g, e, tuple(r.ravel()), s, d["nA1"], d["nA2"], basis)


def loads(raw, car=""):
  """-> ({serial: PodRecord}, reason).  reason is "" when the data was used; the dict is empty otherwise."""
  try:
    if not isinstance(raw, (bytes, bytearray)) or not raw or len(raw) > MAX_BYTES:
      return {}, "empty or too large"
    doc = json.loads(bytes(raw).decode())
    if type(doc) is not dict or set(doc) != {"version", "car", "pods", "crc"}:
      return {}, "unexpected keys"
    if doc["version"] != VERSION:
      return {}, "version"
    body = {k: doc[k] for k in ("version", "car", "pods")}
    if type(doc["crc"]) is not int or doc["crc"] != zlib.crc32(_canon(body).encode()):
      return {}, "crc"
    if doc["car"] != str(car):
      return {}, "other car"
    if type(doc["pods"]) is not list or len(doc["pods"]) > MAX_PODS:
      return {}, "pods"
    out = {}
    for p in doc["pods"]:
      rec = _pod(p)
      if rec.serial in out:
        return {}, "duplicate serial"
      out[rec.serial] = rec
    return out, ""
  except (ValueError, UnicodeDecodeError, TypeError, KeyError, RecursionError) as e:
    return {}, f"corrupt: {type(e).__name__}"
