"""A fake `openpilot/` tree for the pod supervisor's build guard (`isolation_guard`, hook `SIDEPOD_STOCK_ROOT`).

The PC test suites run the real supervisor beside whatever device binaries sit in the work tree (the aarch64 builds of 2026-12-06 are stale by design),
so they point the guard at a tree whose `loggerd` / `bootlog` are files that carry the marker strings (or at the cached host builds).
"""
from pathlib import Path

from openpilot.starpilot.sidepod import isolation_guard


def make_stock_root(tmp, stale=(), missing=(), link=None) -> str:
  """Each required binary carries its marker strings unless listed in `stale` (none) or `missing` (no file). A bootlog in `stale` carries all
  markers but the last (the 'half built' case). `link`: {rel: real path} symlinks (the cached host builds of hostbin) instead of fake files."""
  root = Path(tmp) / "openpilot"
  for rel, markers in isolation_guard.REQUIRED_MARKERS.items():
    p = root / rel
    p.parent.mkdir(parents=True, exist_ok=True)
    if rel in missing:
      continue
    if link and rel in link:
      p.symlink_to(link[rel])
      continue
    body = [b"\x7fELF", b"x" * 64, b"/data/openpilot/old string"]
    if rel not in stale:
      body += [m.encode() for m in markers]
    elif rel.endswith("bootlog"):
      body += [m.encode() for m in markers[:-1]]
    p.write_bytes(b"\0".join(body))
  return str(root)
