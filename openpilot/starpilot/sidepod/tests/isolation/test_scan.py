"""The scanner itself (review 2, item 5e): a file it cannot fully decode FAILS the scan; it is never treated as empty."""
import bz2

import pytest
import zstandard as zstd

from openpilot.starpilot.sidepod.tests.isolation import scan

TOKEN = b"podlinkd hidden at the end"


def test_complete_files_decode_and_are_scanned(tmp_path):
  (tmp_path / "a.zst").write_bytes(zstd.ZstdCompressor().compress(b"x" * 1000 + TOKEN))
  (tmp_path / "b.bz2").write_bytes(bz2.compress(b"y" * 1000 + TOKEN))
  (tmp_path / "c.txt").write_bytes(TOKEN)
  items = scan.scan_set({"r": tmp_path})
  assert len([1 for loc, tok in scan.find_tokens(items) if tok == "podlinkd"]) == 3


@pytest.mark.parametrize("name,blob", [
  ("t.zst", zstd.ZstdCompressor().compress(b"z" * 100000 + TOKEN)[:-30]),            # truncated frame: the token is in the part that is missing
  ("t.bz2", bz2.compress(b"z" * 100000 + TOKEN)[:-30]),
  ("g.zst", b"not a zstd file at all"), ("g.bz2", b"not a bz2 file at all"),
  ("e.zst", b""), ("e.bz2", b""),
  ("h.zst", zstd.ZstdCompressor().compress(b"ok") + b"\x28\xb5\x2f\xfd\x00"),          # a valid frame followed by the start of another
])
def test_a_file_that_does_not_decode_to_its_end_fails_the_scan(tmp_path, name, blob):
  (tmp_path / name).write_bytes(blob)
  with pytest.raises(scan.UndecodableFile):
    scan.scan_set({"r": tmp_path})
