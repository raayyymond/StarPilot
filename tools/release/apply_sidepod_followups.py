#!/usr/bin/env python3
"""Call-site follow-ups of the R8 content gate in files that the `sidepod-zone` branch also changes: `podtrackd.py` (PODTRACKD_CORE, PODTRACKD_PER_FRAME,
PODTRACKD_COMP) and `track/native/__init__.py` (PODTRACK_LIB) read their development switches through `release.dev_env` / `dev_environ`.

ORDER: run this AFTER `sidepod-zone` has merged into `sidepod` (a text patch conflicts in the import hunks); then delete `PENDING` and the xfail marker in
tests/isolation/test_release_content.py.  It edits by anchored text replacement, so it does not depend on line numbers; running it twice changes nothing.

    python3 tools/release/apply_sidepod_followups.py [REPO_ROOT]
"""
import sys
from pathlib import Path

S = "openpilot/starpilot/sidepod/"
IMPORT_DEV = "from openpilot.starpilot.sidepod.release import dev_env, dev_environ\n"
EDITS = {
  S + "podtrackd.py": [
    ("anchor", "from openpilot.starpilot.sidepod.limits import (", IMPORT_DEV),
    ("replace", 'which = which or os.environ.get("PODTRACKD_CORE", "auto")', 'which = which or dev_env("PODTRACKD_CORE", "auto")'),
    ("replace", '  v = env.get("PODTRACKD_PER_FRAME")\n',
     '  v = (dev_environ() if env is os.environ else env).get("PODTRACKD_PER_FRAME")      # a release ignores the process environment\n'),
    ("replace", 'compensate=os.environ.get(COMP_ENV, "1") != "0")', 'compensate=dev_env(COMP_ENV, "1") != "0")'),
    ("replace", "per_frame_enabled(os.environ)", "per_frame_enabled(dev_environ())"),
  ],
  S + "track/native/__init__.py": [
    ("after", "import ctypes as C\n", "\nfrom openpilot.starpilot.sidepod.release import dev_env\n"),
    ("replace", "  if os.environ.get('PODTRACK_LIB'):\n    cands.append(Path(os.environ['PODTRACK_LIB']))", "  if dev_env('PODTRACK_LIB'):\n    cands.append(Path(dev_env('PODTRACK_LIB')))"),
  ],
}


def apply(root):
  """All or nothing: every anchor of every file is checked and every new text computed before any file is written."""
  out = {}
  for rel, edits in EDITS.items():
    path = Path(root) / rel
    text = path.read_text()
    for kind, a, b in edits:
      if b.strip() in text:
        continue
      if a not in text:
        raise SystemExit(f"{rel}: anchor not found: {a!r} (nothing was written)")
      text = text.replace(a, b + a, 1) if kind == "anchor" else text.replace(a, a + b, 1) if kind == "after" else text.replace(a, b, 1)
    out[path] = text
  for path, text in out.items():
    path.write_text(text)


if __name__ == "__main__":
  apply(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parents[2])
