"""The scanner of the upload-isolation proof: a forbidden-token byte search over everything uploadable or returnable.

`scan_set(...)` builds {location: bytes} (files decompressed, athenad answers as JSON, recorded SDK calls); `find_tokens` is the byte search;
`usb_pod_entries` is the structured check for what is not text (a `usbState` entry with a pod id pair). The scanner self-test in test_world
plants one token per file type and requires `find_tokens` to report each.
"""
import bz2
import json
import os
from pathlib import Path

import zstandard as zstd

from openpilot.starpilot.sidepod.tests.isolation.tokens import FORBIDDEN, USB_PRODUCT, USB_VENDOR


def read_decompressed(path: Path) -> bytes:
  data = path.read_bytes()
  try:
    if path.suffix == ".zst":
      with zstd.ZstdDecompressor().stream_reader(data) as reader:
        return reader.read()
    if path.suffix == ".bz2":
      return bz2.decompress(data)
  except Exception:
    pass                                   # an undecodable file is scanned as it is
  return data


def files_under(root: str | Path) -> dict[str, bytes]:
  """Every file under root: its relative path (as text, because names leave the device too) and decompressed bytes."""
  out: dict[str, bytes] = {}
  root = Path(root)
  for base, dirs, names in os.walk(root):
    for d in dirs:
      out[f"{Path(base, d).relative_to(root)}/"] = b""          # directory names are listed by athenad
    for n in names:
      p = Path(base, n)
      out[str(p.relative_to(root))] = read_decompressed(p) if p.is_file() and not p.is_symlink() else b""
  return out


def scan_set(roots: dict[str, str | Path], blobs: dict[str, bytes] | None = None) -> dict[str, bytes]:
  """roots: {label: directory}; blobs: further labelled byte strings (athenad answers, SDK calls, terminal output)."""
  out: dict[str, bytes] = {}
  for label, root in roots.items():
    for rel, data in files_under(root).items():
      out[f"{label}/{rel}"] = rel.encode() + b"\0" + data           # the name is part of the data
  for label, data in (blobs or {}).items():
    out[label] = data
  return out


def find_tokens(items: dict[str, bytes], tokens=FORBIDDEN, extra: tuple[str, ...] = ()) -> list[tuple[str, str]]:
  """-> [(location, token)] for every forbidden token (and every `extra` literal, case-insensitive) found in any item."""
  all_tokens = [*tokens, *((t, False) for t in extra if t)]
  hits = []
  for loc, data in items.items():
    low = data.lower()
    for tok, cs in all_tokens:
      b = tok.encode()
      if (b in data) if cs else (b.lower() in low):
        hits.append((loc, tok))
  return hits


def usb_pod_entries(usb_states: list[list[dict]]) -> list[dict]:
  """Structured check: `usbState` entries (as dicts: vendorId / productId / product / manufacturer) that are the pod, by id pair or string."""
  bad = []
  for devices in usb_states:
    for d in devices:
      if (d["vendorId"], d["productId"]) == (USB_VENDOR, USB_PRODUCT) or "pppilot side pod" in (d["product"] + d["manufacturer"]).lower():
        bad.append(d)
  return bad


def to_blob(value) -> bytes:
  return json.dumps(value, sort_keys=True, default=lambda o: repr(o)).encode()
