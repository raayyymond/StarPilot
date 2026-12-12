"""The vendored pod link core must be byte-identical to the version it was vendored from (MANIFEST.sha256)."""
import hashlib

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import LINK_DIR


def _entries():
  out = []
  for ln in (LINK_DIR / "MANIFEST.sha256").read_text().splitlines():
    if ln.strip():
      digest, name = ln.split(None, 1)
      out.append((digest, name.strip().lstrip("*")))
  return out


def test_manifest_matches_the_vendored_files():
  entries = _entries()
  assert len(entries) >= 70
  bad = [name for digest, name in entries if hashlib.sha256((LINK_DIR / name).read_bytes()).hexdigest() != digest]
  assert not bad, f"vendored files differ from MANIFEST.sha256 (edit the core and re-vendor, never the copy): {bad}"


def test_no_unlisted_file_in_the_vendored_tree():
  listed = {name for _, name in _entries()} | {"MANIFEST.sha256"}
  present = {str(p.relative_to(LINK_DIR)) for p in LINK_DIR.rglob("*") if p.is_file()}
  assert present == listed, f"extra: {sorted(present - listed)} missing: {sorted(listed - present)}"
