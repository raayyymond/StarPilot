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


class UndecodableFile(Exception):
  """A .zst / .bz2 file that does not decode to its end (truncated, corrupt, empty): a token could hide in it, so the scan must fail, never skip."""


def read_decompressed(path: Path) -> bytes:
  data = path.read_bytes()
  if path.suffix not in (".zst", ".bz2") or path.name.startswith(".cloud-"):
    return data                                   # `.cloud-<id>.zst` is the stock cloud-provider marker (bootlog.cc), 5 bytes of plain text: scanned raw
  if not data:
    raise UndecodableFile(f"{path}: empty compressed file")
  out, rest = [], data
  try:
    while rest:                                    # concatenated frames / streams are legal
      if path.suffix == ".zst":
        d = zstd.ZstdDecompressor().decompressobj()
        out.append(d.decompress(rest))
      else:
        d = bz2.BZ2Decompressor()
        out.append(d.decompress(rest))
      if not d.eof:
        raise UndecodableFile(f"{path}: truncated (the stream does not end)")
      rest = d.unused_data
  except UndecodableFile:
    raise
  except Exception as e:  # noqa: BLE001
    raise UndecodableFile(f"{path}: {type(e).__name__}: {e}") from e
  return b"".join(out)


def tolerant_decode(path: Path) -> bytes:
  """What decodes of a possibly truncated .zst / .bz2 file (the pod's own log, which its writer may have been killed in the middle of); used to LOOK
  for a canary in the pod tree, never to clear a file for upload (that is `read_decompressed`, which fails on an undecodable file)."""
  data = path.read_bytes()
  out = []
  try:
    while data:
      d = zstd.ZstdDecompressor().decompressobj() if path.suffix == ".zst" else bz2.BZ2Decompressor()
      out.append(d.decompress(data))
      if not d.eof:
        break
      data = d.unused_data
  except Exception:  # noqa: BLE001
    pass
  return b"".join(out)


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
